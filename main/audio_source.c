/**
 * @file audio_source.c
 * @brief WROOM 侧双主控音源管理：UART1 协议、MUX、功放和 Home 键。
 *
 * 音源规则（与已验证的 WROOM 硬件测试固件一致）：
 *   - 上电默认 WROOM；MUX 先进入“选 A + 禁用”安全态；
 *   - S3 发 REQ:S3,<seq> 时，按 PREPARE -> READY -> START -> ACTIVE ->
 *     OWNER:S3 的顺序把输出通路交给 S3；
 *   - Home 键（GPIO32）当前只实现“从 S3 收回音源”；
 *   - 任何一步失败时优先恢复 WROOM 通路（MUX 选 A），保证原版蓝牙仍可用。
 *
 * 所有等待都由状态机 + deadline 完成，没有 sleep 等待 UART 回复。
 */
#include "audio_source.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "amp.h"
#include "audio_events.h"
#include "board_config.h"
#include "bt_app_av.h"
#include "bt_app_core.h"
#include "mux.h"
#include "s3_link.h"

static const char *TAG = "audiosrc";

/* =====================================================================
 * 状态定义
 * ===================================================================== */
typedef enum {
    OWNER_UNKNOWN = 0,
    OWNER_WROOM,
    OWNER_S3,
} owner_t;

typedef enum {
    ST_IDLE = 0,
    ST_W2W_WAIT_STOPPED,    /* 切 WROOM：已发 STOP，等 STOPPED */
    ST_W2W_WAIT_ACK,        /* 切 WROOM：已发 OWNER:WROOM，等 ACK */
    ST_W2S_WAIT_READY,      /* 切 S3：已发 PREPARE，等 READY */
    ST_W2S_WAIT_ACTIVE,     /* 切 S3：已发 START，等 ACTIVE */
    ST_W2S_WAIT_ACK,        /* 切 S3：已发 OWNER:S3，等 ACK */
    ST_FAIL_WAIT_STOPPED,   /* 失败清理：已发 STOP，等 STOPPED（有上限） */
} sw_state_t;

typedef enum {
    REPLY_NONE = 0,
    REPLY_STOPPED,
    REPLY_READY,
    REPLY_ACTIVE,
    REPLY_ACK_WROOM,
    REPLY_ACK_S3,
} reply_t;

/* =====================================================================
 * 全局状态
 * ===================================================================== */
static QueueHandle_t     s_evt_queue = NULL;
static SemaphoreHandle_t s_amp_lock = NULL;

static sw_state_t s_state = ST_IDLE;
static owner_t    s_owner = OWNER_UNKNOWN;
static bool       s_s3_active = false;
static bool       s_start_sent = false;

static reply_t    s_waiting = REPLY_NONE;
static char       s_seq[32] = {0};
static char       s_s3_seq[32] = {0};
static bool       s_boot_owner_wait = false;

static uint32_t   s_deadline_ms = 0;
static uint32_t   s_retry_at_ms = 0;
static int        s_retry_left = 0;

static uint32_t   s_wroom_seq = 0;
static uint32_t   s_last_status_ms = 0;

/* WROOM 侧对功放的意图。S3 占用期间只记录，不落到硬件。 */
static bool       s_wroom_amp_power = true;
static bool       s_wroom_amp_mute = false;
static bool       s_wroom_amp_allowed = false;

/* A2DP 接管状态：只有 WROOM 主动暂停、且用户没有改变播放状态时，归还时才恢复。 */
static bool       s_bt_paused_by_ai = false;
static bool       s_bt_resume_allowed = false;
static uint32_t   s_bt_pause_at_ms = 0;

/* S3 在 OWNER:S3 ACK 还没收完时就已进入 Idle，RELEASE 先到，等 ACK 完成后归还。 */
static bool       s_release_pending = false;

/* =====================================================================
 * 功放互斥与门控
 * ---------------------------------------------------------------------
 * 原版 A2DP/串口屏/健康会并发操作功放；音频源任务也会在切换时操作。
 * 所有实际 amp_set_* 都在 s_amp_lock 下执行，避免状态竞争。
 * ===================================================================== */
static void amp_lock(void)
{
    if (s_amp_lock != NULL) {
        xSemaphoreTake(s_amp_lock, portMAX_DELAY);
    }
}

static void amp_unlock(void)
{
    if (s_amp_lock != NULL) {
        xSemaphoreGive(s_amp_lock);
    }
}

static void apply_wroom_amp_locked(void)
{
    if (!s_wroom_amp_allowed) {
        return;
    }
    /* 始终调用 set_power：即使已经上电，也要取消 A2DP 暂停时可能挂起的
     * 延时关断定时器；amp_set_power() 对相同状态会直接返回。 */
    amp_set_power(s_wroom_amp_power);
    amp_set_mute(s_wroom_amp_mute);
}

static void manager_amp_mute(bool mute)
{
    amp_lock();
    s_wroom_amp_allowed = false;
    amp_set_mute(mute);
    amp_unlock();
}

static void manager_force_amp(bool power, bool mute)
{
    amp_lock();
    s_wroom_amp_allowed = false;
    /* 同上：S3 接管时必须取消 WROOM 侧可能还挂着的延时关断定时器。 */
    amp_set_power(power);
    amp_set_mute(mute);
    amp_unlock();
}

static void manager_set_wroom_amp_allowed(bool allowed)
{
    amp_lock();
    s_wroom_amp_allowed = allowed;
    if (allowed) {
        apply_wroom_amp_locked();
    }
    amp_unlock();
}

/* ----------------------- 原版模块使用的功放接口 ----------------------- */
void audio_source_wroom_amp_set_power(bool on)
{
    if (s_amp_lock == NULL) {
        s_wroom_amp_power = on;
        return;
    }
    amp_lock();
    s_wroom_amp_power = on;
    if (s_wroom_amp_allowed) {
        amp_set_power(on);
    }
    amp_unlock();
}

void audio_source_wroom_amp_set_mute(bool mute)
{
    if (s_amp_lock == NULL) {
        s_wroom_amp_mute = mute;
        return;
    }
    amp_lock();
    s_wroom_amp_mute = mute;
    if (s_wroom_amp_allowed) {
        amp_set_mute(mute);
    }
    amp_unlock();
}

void audio_source_wroom_amp_power_off_delayed(uint32_t delay_ms)
{
    if (s_amp_lock == NULL) {
        s_wroom_amp_power = false;
        return;
    }
    amp_lock();
    s_wroom_amp_power = false;
    if (s_wroom_amp_allowed) {
        amp_power_off_delayed(delay_ms);
    }
    amp_unlock();
}

/* =====================================================================
 * 小工具
 * ===================================================================== */
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static const char *owner_name(owner_t owner)
{
    switch (owner) {
    case OWNER_WROOM: return "WROOM";
    case OWNER_S3:    return "S3";
    default:          return "未知";
    }
}

static const char *state_name(sw_state_t st)
{
    switch (st) {
    case ST_IDLE:              return "IDLE";
    case ST_W2W_WAIT_STOPPED:  return "切WROOM-等STOPPED";
    case ST_W2W_WAIT_ACK:      return "切WROOM-等ACK";
    case ST_W2S_WAIT_READY:    return "切S3-等READY";
    case ST_W2S_WAIT_ACTIVE:   return "切S3-等ACTIVE";
    case ST_W2S_WAIT_ACK:      return "切S3-等ACK";
    case ST_FAIL_WAIT_STOPPED: return "失败清理-等STOPPED";
    default:                   return "?";
    }
}

static const char *reply_name(reply_t r)
{
    switch (r) {
    case REPLY_STOPPED:   return "STOPPED";
    case REPLY_READY:     return "READY";
    case REPLY_ACTIVE:    return "ACTIVE";
    case REPLY_ACK_WROOM: return "ACK_OWNER:WROOM";
    case REPLY_ACK_S3:    return "ACK_OWNER:S3";
    default:              return "无";
    }
}

/* WROOM 自己发起的握手用 "W<数字>" 作序号，和 S3 的数字序号区分开。 */
static void make_wroom_seq(char *out, size_t out_size)
{
    s_wroom_seq++;
    snprintf(out, out_size, "W%" PRIu32, s_wroom_seq);
}

/* PREPARE/START/STOP/OWNER:* 必须原样带回 S3 REQ 的序号。 */
static void make_session_seq(char *out, size_t out_size)
{
    if (s_s3_seq[0] != '\0') {
        snprintf(out, out_size, "%s", s_s3_seq);
    } else {
        make_wroom_seq(out, out_size);
    }
}

static void begin_wait_ex(reply_t reply, const char *seq, uint32_t timeout_ms, int retries)
{
    s_waiting = reply;

    size_t n = strnlen(seq, sizeof(s_seq) - 1);
    memmove(s_seq, seq, n);
    s_seq[n] = '\0';

    s_deadline_ms = now_ms() + timeout_ms;
    s_retry_at_ms = now_ms() + PROTO_RETRY_INTERVAL_MS;
    s_retry_left = retries;
}

static void begin_wait(reply_t reply, const char *seq, uint32_t timeout_ms)
{
    begin_wait_ex(reply, seq, timeout_ms, PROTO_MAX_RETRIES);
}

static void reset_wait(void)
{
    s_waiting = REPLY_NONE;
    s_retry_left = 0;
}

static void log_bus(const char *why)
{
    s3_link_stats_t st = {0};
    s3_link_get_stats(&st);

    ESP_LOGI(TAG,
             "[%s] 音源=%s MUX=%s/%s 功放=%s%s S3输出=%s | UART(tx=%" PRIu32 " rx=%" PRIu32 " err=%" PRIu32 ")",
             why,
             owner_name(s_owner),
             mux_selected_name(),
             mux_oe_name(),
             amp_is_muted() ? "静音" : "非静音",
             amp_is_powered() ? "(已供电)" : "(已关断)",
             s_s3_active ? "ACTIVE" : "IDLE/未确认",
             st.tx_lines, st.rx_lines, st.errors);
}

/* =====================================================================
 * 失败处理 / 恢复
 * ===================================================================== */
static void enter_wroom_setup(void);

static void recover_to_wroom(const char *why)
{
    ESP_LOGW(TAG, "%s：恢复 WROOM 音源通路", why);
    s_s3_active = false;
    s_start_sent = false;
    s_release_pending = false;
    reset_wait();
    enter_wroom_setup();
}

static void fail_switch(const char *why)
{
    ESP_LOGE(TAG, "切换失败: %s（发生在 %s）", why, state_name(s_state));

    manager_amp_mute(true);
    mux_enable(false);
    reset_wait();

    if (s_s3_active || s_start_sent) {
        make_session_seq(s_seq, sizeof(s_seq));
        ESP_LOGW(TAG, "S3 可能仍在输出，发送 STOP:%s 做清理", s_seq);
        s3_link_send("STOP:S3,%s", s_seq);
        s_deadline_ms = now_ms() + PROTO_FAIL_STOP_WAIT_MS;
        s_state = ST_FAIL_WAIT_STOPPED;
        return;
    }

    recover_to_wroom("S3 握手失败");
}

/* =====================================================================
 * 切换期间的蓝牙 A2DP 主动暂停/恢复
 * ---------------------------------------------------------------------
 * 进入 S3 前：如果 A2DP 正在播放，WROOM 主动发 AVRCP PAUSE，并记录“这次是
 * WROOM 暂停的”。只有这一种暂停，回到 WROOM 时才发 AVRCP PLAY。
 *
 * 如果 A2DP 原本就是暂停/未播放，不记录、不恢复。
 * 如果 AI 期间手机重新播放、断开连接，或用户通过串口屏/手表逻辑改变了蓝牙
 * 播放状态，会收到 BT_USER_CONTROL 事件并清除恢复意图，避免覆盖用户。
 * ===================================================================== */
static void pause_bt_for_ai(void)
{
    if (s_bt_paused_by_ai) {
        return;
    }
    if (s_owner == OWNER_S3) {
        /* 已在 S3 会话中（例如 S3 重新发 REQ），不能重复暂停用户已恢复的播放 */
        return;
    }
    if (!bt_con_flag || !bt_a2d_is_playing()) {
        return;
    }
    if (!bt_avrcp_pause_remote()) {
        ESP_LOGW(TAG, "蓝牙正在播放，但 AVRCP PAUSE 发送失败；不记录自动恢复");
        return;
    }

    s_bt_paused_by_ai = true;
    s_bt_resume_allowed = true;
    s_bt_pause_at_ms = now_ms();
    ESP_LOGI(TAG, "蓝牙正在播放：已主动发送 AVRCP PAUSE，归还时按用户状态决定是否恢复");
}

static void resume_bt_after_ai(void)
{
    if (!s_bt_paused_by_ai) {
        s_bt_resume_allowed = false;
        return;
    }

    const bool allowed = s_bt_resume_allowed;
    s_bt_paused_by_ai = false;
    s_bt_resume_allowed = false;
    s_bt_pause_at_ms = 0;

    if (!allowed) {
        ESP_LOGI(TAG, "AI 期间蓝牙播放被用户/外部改变，不自动恢复播放");
        return;
    }
    if (!bt_con_flag) {
        ESP_LOGW(TAG, "AI 归还时蓝牙未连接，不自动恢复播放");
        return;
    }
    if (bt_a2d_is_playing()) {
        ESP_LOGI(TAG, "AI 归还时蓝牙已在播放（手机已恢复），无需再发 PLAY");
        return;
    }
    if (!bt_avrcp_play_remote()) {
        ESP_LOGE(TAG, "AI 归还时 AVRCP PLAY 发送失败，蓝牙保持暂停");
        return;
    }
    ESP_LOGI(TAG, "已发送 AVRCP PLAY，恢复 AI 接管前的蓝牙播放");
}

/* =====================================================================
 * 切换到 WROOM
 * ===================================================================== */
static void enter_wroom_setup(void)
{
    /* 顺序：先静音 -> 禁用 MUX -> 选 A -> 使能 MUX -> 再按 WROOM 的意图恢复功放 */
    manager_amp_mute(true);
    mux_enable(false);
    mux_select_wroom();
    mux_enable(true);
    vTaskDelay(pdMS_TO_TICKS(20));

    s_owner = OWNER_WROOM;
    s_s3_active = false;
    s_start_sent = false;
    s_release_pending = false;
    manager_set_wroom_amp_allowed(true);

    /* 归还 WROOM 音源后：只恢复“本机为 AI 主动暂停、且用户没改过”的蓝牙播放 */
    resume_bt_after_ai();

    make_session_seq(s_seq, sizeof(s_seq));
    ESP_LOGI(TAG, "发送 OWNER:WROOM,%s 并等待确认", s_seq);
    s3_link_send("OWNER:WROOM,%s", s_seq);
    if (s_boot_owner_wait) {
        begin_wait_ex(REPLY_ACK_WROOM, s_seq,
                      PROTO_BOOT_OWNER_TIMEOUT_MS, PROTO_BOOT_MAX_RETRIES);
        s_boot_owner_wait = false;
    } else {
        begin_wait(REPLY_ACK_WROOM, s_seq, PROTO_OWNER_TIMEOUT_MS);
    }
    s_state = ST_W2W_WAIT_ACK;
    log_bus("已切到 WROOM，等 S3 确认");
}

static void finish_wroom(bool ack_ok)
{
    s_owner = OWNER_WROOM;
    s_s3_active = false;
    s_start_sent = false;
    reset_wait();
    s_state = ST_IDLE;

    if (ack_ok) {
        ESP_LOGI(TAG, "切换结果: 成功 -> 当前音源 = WROOM（MUX A 通道）");
    } else {
        ESP_LOGW(TAG, "ACK_OWNER:WROOM 未确认；WROOM 输出通路已恢复，S3 下次请求仍可切换");
    }
    log_bus("WROOM 就绪");
}

static void start_switch_to_wroom(const char *why)
{
    ESP_LOGI(TAG, "========== 音源切换请求 -> WROOM（%s，当前=%s） ==========", why, owner_name(s_owner));

    s_boot_owner_wait = false;
    manager_amp_mute(true);
    mux_enable(false);

    if (s_s3_active) {
        make_session_seq(s_seq, sizeof(s_seq));
        ESP_LOGI(TAG, "S3 正在输出，发送 STOP:S3,%s", s_seq);
        s3_link_send("STOP:S3,%s", s_seq);
        begin_wait(REPLY_STOPPED, s_seq, PROTO_STOP_TIMEOUT_MS);
        s_state = ST_W2W_WAIT_STOPPED;
        return;
    }

    enter_wroom_setup();
}

/* =====================================================================
 * 切换到 S3
 * ===================================================================== */
static void start_switch_to_s3(const char *req_seq)
{
    s_boot_owner_wait = false;
    s_release_pending = false;
    ESP_LOGI(TAG, "========== 音源切换请求 -> S3（S3 REQ 序号 %s，当前=%s） ==========",
             req_seq, owner_name(s_owner));

    /* 切断 WROOM 音频前，如果蓝牙正在播放，先由 WROOM 主动暂停手机 A2DP。 */
    pause_bt_for_ai();

    /* 先静音、禁用 MUX；A2DP 的 I2S 保持运行，由 MUX 隔离，切回即可恢复。 */
    manager_amp_mute(true);
    mux_enable(false);
    mux_select_s3();

    /* 确保 S3 播放时功放已上电（A2DP 空闲时原版可能把 SHDN 关掉）。 */
    manager_force_amp(true, true);

    snprintf(s_seq, sizeof(s_seq), "%s", req_seq);
    snprintf(s_s3_seq, sizeof(s_s3_seq), "%s", req_seq);
    s_start_sent = false;

    ESP_LOGI(TAG, "发送 PREPARE:S3,%s 并等待 READY", s_seq);
    s3_link_send("PREPARE:S3,%s", s_seq);
    begin_wait(REPLY_READY, s_seq, PROTO_READY_TIMEOUT_MS);
    s_state = ST_W2S_WAIT_READY;
}

static void finish_s3(void)
{
    s_owner = OWNER_S3;
    s_s3_active = true;
    s_start_sent = false;
    reset_wait();
    s_state = ST_IDLE;

    ESP_LOGI(TAG, "切换结果: 成功 -> 当前音源 = S3（MUX B 通道）");
    log_bus("S3 就绪");

    if (s_release_pending) {
        s_release_pending = false;
        ESP_LOGI(TAG, "S3 在 OWNER:S3 ACK 完成前已空闲；立即归还 WROOM");
        start_switch_to_wroom("S3 空闲释放");
    }
}

/* =====================================================================
 * 应答处理
 * ===================================================================== */
static reply_t reply_from_event(audio_evt_type_t type)
{
    switch (type) {
    case AUDIO_EVT_STOPPED:   return REPLY_STOPPED;
    case AUDIO_EVT_READY:     return REPLY_READY;
    case AUDIO_EVT_ACTIVE:    return REPLY_ACTIVE;
    case AUDIO_EVT_ACK_WROOM: return REPLY_ACK_WROOM;
    case AUDIO_EVT_ACK_S3:    return REPLY_ACK_S3;
    default:                  return REPLY_NONE;
    }
}

static void handle_reply(audio_evt_type_t type, const char *seq)
{
    /* 失败清理阶段：只要收到 STOPPED 就结束；超时在处理 tick 中兜底。 */
    if (s_state == ST_FAIL_WAIT_STOPPED) {
        if (type == AUDIO_EVT_STOPPED) {
            ESP_LOGI(TAG, "S3 已停止（STOPPED:%s），恢复 WROOM", seq);
            recover_to_wroom("S3 清理完成");
        } else {
            ESP_LOGW(TAG, "清理阶段收到无关事件 %d，忽略", (int)type);
        }
        return;
    }

    reply_t reply = reply_from_event(type);
    if (reply == REPLY_NONE) {
        return;
    }

    if (s_state == ST_IDLE || s_waiting != reply) {
        ESP_LOGW(TAG, "收到 %s:%s 但当前不期待（状态 %s，期待 %s），忽略",
                 reply_name(reply), seq, state_name(s_state), reply_name(s_waiting));
        return;
    }

    if (strcmp(seq, s_seq) != 0) {
        ESP_LOGW(TAG, "收到 %s:%s 序号不匹配（期待 %s），忽略",
                 reply_name(reply), seq, s_seq);
        return;
    }

    switch (s_state) {
    case ST_W2W_WAIT_STOPPED:
        ESP_LOGI(TAG, "S3 已停止输出（STOPPED）");
        s_s3_active = false;
        s_start_sent = false;
        enter_wroom_setup();
        break;

    case ST_W2W_WAIT_ACK:
        ESP_LOGI(TAG, "S3 已确认当前音源为 WROOM（ACK_OWNER:WROOM）");
        finish_wroom(true);
        break;

    case ST_W2S_WAIT_READY:
        ESP_LOGI(TAG, "S3 已准备（READY），发送 START:%s", s_seq);
        s3_link_send("START:S3,%s", s_seq);
        s_start_sent = true;
        begin_wait(REPLY_ACTIVE, s_seq, PROTO_ACTIVE_TIMEOUT_MS);
        s_state = ST_W2S_WAIT_ACTIVE;
        break;

    case ST_W2S_WAIT_ACTIVE:
        ESP_LOGI(TAG, "S3 已开始输出（ACTIVE）-> 使能 MUX + 解除功放静音");
        s_s3_active = true;
        mux_enable(true);
        vTaskDelay(pdMS_TO_TICKS(10));
        manager_force_amp(true, false);
        ESP_LOGI(TAG, "发送 OWNER:S3,%s 并等待确认", s_seq);
        s3_link_send("OWNER:S3,%s", s_seq);
        begin_wait(REPLY_ACK_S3, s_seq, PROTO_OWNER_TIMEOUT_MS);
        s_state = ST_W2S_WAIT_ACK;
        break;

    case ST_W2S_WAIT_ACK:
        ESP_LOGI(TAG, "S3 已确认当前音源为 S3（ACK_OWNER:S3）");
        finish_s3();
        break;

    default:
        break;
    }
}

/* =====================================================================
 * Home 键 / REQ
 * ===================================================================== */
static void handle_home_key(void)
{
    if (s_state != ST_IDLE) {
        ESP_LOGW(TAG, "Home 键被忽略：正在切换（%s）", state_name(s_state));
        return;
    }

    if (s_owner == OWNER_S3) {
        ESP_LOGI(TAG, "Home 键（GPIO%d）：请求从 S3 收回音源", (int)HOME_KEY_GPIO);
        start_switch_to_wroom("Home 键");
        return;
    }

    if (s_owner == OWNER_WROOM) {
        ESP_LOGI(TAG, "Home 键（GPIO%d）：当前已是 WROOM，其它 Home 功能后续开发",
                 (int)HOME_KEY_GPIO);
        return;
    }

    ESP_LOGI(TAG, "Home 键（GPIO%d）：当前音源未知，尝试切回 WROOM", (int)HOME_KEY_GPIO);
    start_switch_to_wroom("Home 键");
}

static void handle_req_s3(const char *seq)
{
    /* 上电等 ACK_OWNER:WROOM 期间收到 REQ:S3：立即放弃本次 WROOM 握手。
     * S3 的 REQ 超时较短，不能等 ACK 窗口结束再处理。 */
    if (s_state == ST_W2W_WAIT_ACK) {
        ESP_LOGW(TAG,
                 "收到 REQ:S3,%s：WROOM 正在等 ACK_OWNER:WROOM，放弃本次握手并立即改切 S3",
                 seq);
        s_boot_owner_wait = false;
        start_switch_to_s3(seq);
        return;
    }

    if (s_state != ST_IDLE) {
        ESP_LOGW(TAG, "收到 REQ:S3,%s 但正在切换（%s），忽略；S3 会自己超时",
                 seq, state_name(s_state));
        return;
    }

    if (s_owner == OWNER_S3) {
        ESP_LOGI(TAG, "收到 REQ:S3,%s：当前已是 S3，重新握手", seq);
    } else {
        ESP_LOGI(TAG, "收到 REQ:S3,%s：S3 请求成为音源", seq);
    }
    start_switch_to_s3(seq);
}

/* S3 进入 AI Idle 后主动释放音频；WROOM 收到后按 Home 键同样的时序归还。 */
static void handle_release_s3(const char *seq)
{
    if (s_s3_seq[0] != '\0' && strcmp(seq, s_s3_seq) != 0) {
        ESP_LOGW(TAG, "RELEASE:S3,%s 序号不匹配（当前 S3 会话 %s），忽略",
                 seq, s_s3_seq);
        return;
    }

    /* S3 收到 OWNER:S3 后可能马上进入 Idle；RELEASE 可能比 WROOM 处理
     * ACK_OWNER:S3 更早到。先记下来，等当前切 S3 收尾后再归还。 */
    if (s_state == ST_W2S_WAIT_ACK) {
        s_release_pending = true;
        ESP_LOGI(TAG, "收到 RELEASE:S3,%s：S3 已空闲，等 OWNER:S3 ACK 完成后归还",
                 seq);
        return;
    }

    if (s_owner != OWNER_S3) {
        ESP_LOGW(TAG, "收到 RELEASE:S3,%s 但当前音源不是 S3（%s），忽略",
                 seq, owner_name(s_owner));
        return;
    }
    if (s_state != ST_IDLE) {
        ESP_LOGW(TAG, "收到 RELEASE:S3,%s 但正在切换（%s），忽略",
                 seq, state_name(s_state));
        return;
    }

    ESP_LOGI(TAG, "收到 RELEASE:S3,%s：S3 已空闲，开始归还 WROOM", seq);
    start_switch_to_wroom("S3 空闲释放");
}

static void handle_bt_user_control(const audio_evt_t *evt)
{
    if (!s_bt_paused_by_ai) {
        return;
    }

    /* 忽略 AI 开始暂停之前产生的陈旧蓝牙事件。 */
    if (evt->ts_ms != 0 && (int32_t)(evt->ts_ms - s_bt_pause_at_ms) < 0) {
        ESP_LOGD(TAG, "忽略 AI 暂停前的旧蓝牙事件 ts=%lu pause=%lu",
                 (unsigned long)evt->ts_ms, (unsigned long)s_bt_pause_at_ms);
        return;
    }

    if (s_bt_resume_allowed) {
        ESP_LOGI(TAG, "AI 期间检测到蓝牙播放被用户/外部改变，取消自动恢复播放");
    }
    s_bt_paused_by_ai = false;
    s_bt_resume_allowed = false;
    s_bt_pause_at_ms = 0;
}

/* =====================================================================
 * 超时 / 重发 / 周期状态
 * ===================================================================== */
static void resend_current_command(void)
{
    switch (s_state) {
    case ST_W2W_WAIT_STOPPED:
        s3_link_send("STOP:S3,%s", s_seq);
        break;
    case ST_W2W_WAIT_ACK:
        s3_link_send("OWNER:WROOM,%s", s_seq);
        break;
    case ST_W2S_WAIT_READY:
        s3_link_send("PREPARE:S3,%s", s_seq);
        break;
    case ST_W2S_WAIT_ACTIVE:
        s3_link_send("START:S3,%s", s_seq);
        break;
    case ST_W2S_WAIT_ACK:
        s3_link_send("OWNER:S3,%s", s_seq);
        break;
    default:
        break;
    }
}

static void on_tick(void)
{
    uint32_t now = now_ms();

    if (s_state == ST_FAIL_WAIT_STOPPED) {
        if ((int32_t)(now - s_deadline_ms) >= 0) {
            recover_to_wroom("清理阶段等 STOPPED 超时（MUX 已禁用）");
        }
        return;
    }

    if (s_state == ST_IDLE) {
        if ((int32_t)(now - s_last_status_ms) >= (int32_t)AUDIO_STATUS_LOG_PERIOD_MS) {
            s_last_status_ms = now;
            log_bus("周期状态");
        }
        return;
    }

    if ((int32_t)(now - s_deadline_ms) >= 0) {
        switch (s_state) {
        case ST_W2W_WAIT_ACK:
            ESP_LOGW(TAG, "等待 ACK_OWNER:WROOM 超时（S3 可能未启动）；WROOM 通路保持可用");
            finish_wroom(false);
            break;
        case ST_W2W_WAIT_STOPPED:
            ESP_LOGW(TAG, "等待 STOPPED 超时；强制切回 WROOM（MUX A）并重新声明音源");
            s_s3_active = false;
            s_start_sent = false;
            enter_wroom_setup();
            break;
        default:
            fail_switch("等待 S3 应答超时");
            break;
        }
        return;
    }

    if (s_retry_left > 0 && (int32_t)(now - s_retry_at_ms) >= 0) {
        s_retry_left--;
        s_retry_at_ms = now + PROTO_RETRY_INTERVAL_MS;
        ESP_LOGW(TAG, "还没等到 %s（%s），重发命令（剩余重试 %d）",
                 reply_name(s_waiting), state_name(s_state), s_retry_left);
        resend_current_command();
    }
}

/* =====================================================================
 * 事件循环
 * ===================================================================== */
static void handle_event(const audio_evt_t *evt)
{
    switch ((audio_evt_type_t)evt->type) {
    case AUDIO_EVT_HOME_KEY:
        handle_home_key();
        break;
    case AUDIO_EVT_REQ_S3:
        handle_req_s3(evt->seq);
        break;
    case AUDIO_EVT_RELEASE_S3:
        handle_release_s3(evt->seq);
        break;
    case AUDIO_EVT_BT_USER_CONTROL:
        handle_bt_user_control(evt);
        break;
    case AUDIO_EVT_READY:
    case AUDIO_EVT_ACTIVE:
    case AUDIO_EVT_STOPPED:
    case AUDIO_EVT_ACK_WROOM:
    case AUDIO_EVT_ACK_S3:
        handle_reply((audio_evt_type_t)evt->type, evt->seq);
        break;
    default:
        ESP_LOGW(TAG, "未知事件 %d", evt->type);
        break;
    }
}

void audio_source_on_bt_user_control(void)
{
    if (s_evt_queue == NULL) {
        return;
    }
    audio_evt_t evt = {0};
    evt.type = AUDIO_EVT_BT_USER_CONTROL;
    evt.ts_ms = now_ms();
    if (xQueueSend(s_evt_queue, &evt, 0) != pdTRUE) {
        ESP_LOGW(TAG, "BT 控制事件队列满，本次状态变化被丢弃");
    }
}

static void app_task(void *arg)
{
    (void)arg;

    /* 给 S3 一点启动时间；期间 S3 提前发来的 REQ 会留在队列里。 */
    vTaskDelay(pdMS_TO_TICKS(100));
    s_last_status_ms = now_ms();

    /* 先清掉启动阶段已排队的 REQ，避免与上电 OWNER:WROOM 交叉。 */
    audio_evt_t evt;
    while (xQueueReceive(s_evt_queue, &evt, 0) == pdTRUE) {
        handle_event(&evt);
    }

    if (s_state == ST_IDLE) {
        ESP_LOGI(TAG, "上电默认音源 = WROOM（先建立 A 通道，再等 S3 确认）");
        s_boot_owner_wait = true;
        enter_wroom_setup();
    }

    for (;;) {
        uint32_t wait_ms = 50;

        if (s_state != ST_IDLE) {
            int32_t remaining = (int32_t)(s_deadline_ms - now_ms());
            if (remaining <= 0) {
                wait_ms = 0;
            } else if (remaining < 50) {
                wait_ms = (uint32_t)remaining;
            }
        }

        TickType_t ticks = pdMS_TO_TICKS(wait_ms);
        if (wait_ms > 0 && ticks == 0) {
            ticks = 1;
        }

        if (xQueueReceive(s_evt_queue, &evt, ticks) == pdTRUE) {
            handle_event(&evt);
        }
        on_tick();
    }
}

/* =====================================================================
 * Home 键任务（GPIO32，低有效，内部上拉，30 ms 消抖）
 * ===================================================================== */
static void home_key_task(void *arg)
{
    (void)arg;

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << HOME_KEY_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = HOME_KEY_PULL_UP ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = HOME_KEY_PULL_UP ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    int stable = gpio_get_level(HOME_KEY_GPIO);
    int last_raw = stable;
    TickType_t change_tick = xTaskGetTickCount();

    ESP_LOGI(TAG, "Home 键 GPIO%d 就绪：低有效、内部上拉=%d、消抖 %d ms（当前电平=%d）",
             (int)HOME_KEY_GPIO, HOME_KEY_PULL_UP, HOME_KEY_DEBOUNCE_MS, stable);

    for (;;) {
        int raw = gpio_get_level(HOME_KEY_GPIO);

        if (raw != last_raw) {
            last_raw = raw;
            change_tick = xTaskGetTickCount();
        } else if (raw != stable &&
                   (xTaskGetTickCount() - change_tick) >= pdMS_TO_TICKS(HOME_KEY_DEBOUNCE_MS)) {
            stable = raw;

            if (stable == HOME_KEY_ACTIVE_LEVEL) {
                ESP_LOGI(TAG, "Home 键 GPIO%d 检测到按下（低电平）", (int)HOME_KEY_GPIO);
                audio_evt_t evt = {0};
                evt.type = AUDIO_EVT_HOME_KEY;
                if (xQueueSend(s_evt_queue, &evt, 0) != pdTRUE) {
                    ESP_LOGE(TAG, "Home 键事件队列满，本次按下被丢弃");
                }
            } else {
                ESP_LOGI(TAG, "Home 键 GPIO%d 已松开", (int)HOME_KEY_GPIO);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(HOME_KEY_POLL_MS));
    }
}

/* =====================================================================
 * 入口
 * ===================================================================== */
void audio_source_init(void)
{
    s_amp_lock = xSemaphoreCreateMutex();
    if (s_amp_lock == NULL) {
        ESP_LOGE(TAG, "创建功放互斥锁失败");
        abort();
    }

    /* 初始 WROOM 功放意图取自 amp_init() 后的实际状态。 */
    s_wroom_amp_power = amp_is_powered();
    s_wroom_amp_mute = amp_is_muted();
    s_wroom_amp_allowed = false;

    s_evt_queue = xQueueCreate(16, sizeof(audio_evt_t));
    if (s_evt_queue == NULL) {
        ESP_LOGE(TAG, "创建音源事件队列失败");
        abort();
    }

    s3_link_init(s_evt_queue);

    BaseType_t ok = xTaskCreate(home_key_task, "home_key", 3072, NULL, 3, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建 Home 键任务失败");
        abort();
    }

    ok = xTaskCreate(app_task, "audio_src", 4096, NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建音源状态机任务失败");
        abort();
    }

    ESP_LOGI(TAG, "WROOM 音源管理初始化完成：UART1 TX=GPIO%d RX=GPIO%d，MUX_CON=GPIO%d，Home=GPIO%d",
             (int)S3_LINK_TX_GPIO, (int)S3_LINK_RX_GPIO,
             (int)MUX_CON_GPIO, (int)HOME_KEY_GPIO);
}
