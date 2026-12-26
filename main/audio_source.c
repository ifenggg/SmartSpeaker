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
#include <stdatomic.h>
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
#include "health.h"
#include "sleep_policy.h"
#include "ble_client.h"
#include "audio_vol.h"
#include "led_strip.h"
#include "ui.h"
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
static uint32_t   s_req_at_ms;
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
/* 切 A 路等待期间，手动操作可能仍在队列中。只跨任务发布计数，
 * 播放决策与会话状态仍由音源任务独占。 */
static atomic_uint s_user_changes;
static unsigned s_resume_generation;
static bool s_play_requested;
static uint32_t s_skip_at;
static bool s_skip_feedback;
static bool s_skip_keep_paused;

/* S3 正常每轮仅发一条。缓存不淘汰，满时拒绝新序号，避免旧帧再次执行。 */
static struct {
    audio_evt_t event;
    const char *error;
    int volume_pct;  /* -1 表示非音量命令，0 是有效静音值 */
} s_history[8];
static size_t s_history_count;

static void reset_controls(void)
{
    s_play_requested = false;
    s_history_count = 0;
    s_skip_feedback = false;
}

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

/* 提示音由音源任务逐块输出。连接边沿只保留最新状态，避免快速重连时播旧消息。 */
typedef enum { PROMPT_NONE, PROMPT_CONNECTED, PROMPT_DISCONNECTED, PROMPT_MISSING, PROMPT_AI_READY } prompt_t;
static atomic_int s_connection_prompt;
static atomic_bool s_missing_prompt;
static prompt_t s_prompt;
static bool s_ready_pending;
static char s_ready_id[11];  /* 独立于音源及 CTRL 会话 */
static uint32_t s_prompt_position;

#define PROMPT_DATA(name) \
    extern const uint8_t name##_start[] asm("_binary_" #name "_pcm_start"); \
    extern const uint8_t name##_end[] asm("_binary_" #name "_pcm_end")
PROMPT_DATA(bt_connected);
PROMPT_DATA(bt_disconnected);
PROMPT_DATA(bt_missing);

void audio_source_bt_connection(bool connected)
{
    if (connected) atomic_store(&s_missing_prompt, false);
    atomic_store(&s_connection_prompt, connected ? PROMPT_CONNECTED : PROMPT_DISCONNECTED);
}

void audio_source_bt_missing(void)
{
    atomic_store(&s_missing_prompt, true);
}

static void finish_prompt(void)
{
    if (!s_prompt) return;
    bt_prompt_end();
    s_prompt = PROMPT_NONE;
    manager_set_wroom_amp_allowed(true);
}

static void pump_prompt(void)
{
    if (s_owner != OWNER_WROOM || (s_state != ST_IDLE && s_state != ST_W2W_WAIT_ACK)) return;
    if ((s_prompt == PROMPT_CONNECTED || s_prompt == PROMPT_DISCONNECTED) &&
        atomic_load(&s_connection_prompt)) finish_prompt();
    if (!s_prompt) {
        s_prompt = atomic_exchange(&s_connection_prompt, PROMPT_NONE);
        if (!s_prompt && atomic_exchange(&s_missing_prompt, false) && !bt_con_flag)
            s_prompt = PROMPT_MISSING;
        if (!s_prompt && s_ready_pending) {
            s_ready_pending = false;
            s_prompt = PROMPT_AI_READY;
        }
        if (!s_prompt) return;
        s_prompt_position = 0;
        ESP_LOGI(TAG, "开始提示音：%s", s_prompt == PROMPT_CONNECTED ? "蓝牙已连接" :
                 s_prompt == PROMPT_DISCONNECTED ? "蓝牙已断开" :
                 s_prompt == PROMPT_AI_READY ? "小智就绪" : "蓝牙未连接");
        /* 暂存期间的蓝牙功放请求，结束后按最新意图恢复。 */
        manager_force_amp(true, false);
    }

    const uint8_t *start, *end;
    switch (s_prompt) {
    case PROMPT_AI_READY: start = end = NULL; break;
    case PROMPT_CONNECTED: start = bt_connected_start; end = bt_connected_end; break;
    case PROMPT_DISCONNECTED: start = bt_disconnected_start; end = bt_disconnected_end; break;
    default: start = bt_missing_start; end = bt_missing_end; break;
    }
    size_t bytes = start ? (size_t)(end - start) : AI_READY_SAMPLES * 2;
    if (!bt_prompt_write(start, bytes, &s_prompt_position)) {
        ESP_LOGW(TAG, "提示音 I2S 写入失败");
        finish_prompt();
    } else if ((s_prompt_position >> 16) >= bytes / 2 + 1600) {
        /* 末尾 100 ms 零样本排空 DMA，避免重复播放尾音。 */
        finish_prompt();
    }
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
 * WROOM 暂停的”。归还时与明确的语音 PLAY 合并。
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
    s_resume_generation = atomic_load(&s_user_changes);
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
    bool requested = s_play_requested;
    bool allowed = requested || (s_bt_paused_by_ai && s_bt_resume_allowed);
    reset_controls();
    s_bt_paused_by_ai = false;
    s_bt_resume_allowed = false;
    s_bt_pause_at_ms = 0;
    if (!allowed) return;
    if (!bt_media_ready()) {
        ESP_LOGW(TAG, "归还时媒体连接已断，取消 PLAY");
        return;
    }
    if (s_resume_generation != atomic_load(&s_user_changes)) {
        ESP_LOGI(TAG, "切回期间发生手动操作或连接变化，取消 PLAY");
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
    ESP_LOGI(TAG, "%s已发送一次 AVRCP PLAY", requested ? "语音播放：" : "自动恢复：");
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

    /* 归还 WROOM 音源后：合并语音 PLAY 与原自动恢复意图 */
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
    if (s_play_requested) ESP_LOGW(TAG, "新会话取消上一轮延迟 PLAY");
    finish_prompt();  /* S3 优先，不等待整段提示音 */
    reset_controls();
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

    ESP_LOGI(TAG, "发送 PREPARE:S3,%s，距 REQ %" PRIu32 " ms", s_seq, now_ms() - s_req_at_ms);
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

static bool sync_gain(bool force);
static void manual_wake(void);
static bool stale_request(const audio_evt_t *evt);

static void handle_req_s3(const audio_evt_t *evt)
{
    const char *seq = evt->seq;
    uint32_t age = now_ms() - evt->ts_ms;
    if (stale_request(evt)) return;
    if (age >= 2500) {
        ESP_LOGW(TAG, "忽略过期 REQ:%s，排队 %" PRIu32 " ms", seq, age);
        return;
    }
    if (!strcmp(seq, s_s3_seq)) {
        if (s_state == ST_W2S_WAIT_READY) {
            /* 不调用 begin_wait，保持原 deadline 和定时重试预算。 */
            ESP_LOGI(TAG, "重复 REQ:%s，仅补发 PREPARE", seq);
            s3_link_send("PREPARE:S3,%s", s_seq);
            return;
        }
        if (s_state == ST_W2S_WAIT_ACTIVE || s_state == ST_W2S_WAIT_ACK ||
            (s_state == ST_IDLE && s_owner == OWNER_S3 &&
             evt->ts_ms - s_req_at_ms < S3_REQ_DUPLICATE_MS)) {
            ESP_LOGI(TAG, "忽略重复 REQ:%s，保持 %s", seq, state_name(s_state));
            return;
        }
    }
    if (s_state == ST_IDLE || s_state == ST_W2W_WAIT_ACK) {
        s_req_at_ms = evt->ts_ms;
        ESP_LOGI(TAG, "REQ:%s 排队 %" PRIu32 " ms", seq, age);
    }
    if (s_state == ST_IDLE || s_state == ST_W2W_WAIT_ACK) {
        manual_wake();
        sync_gain(true);
    }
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

static void cancel_playback(const char *reason)
{
    if (s_play_requested || s_bt_resume_allowed) {
        ESP_LOGI(TAG, "取消%s PLAY：%s", s_play_requested ? "语音" : "自动恢复", reason);
    }
    s_bt_paused_by_ai = false;
    s_bt_resume_allowed = false;
    s_play_requested = false;
    s_bt_pause_at_ms = 0;
    s_skip_feedback = false;
}

static void handle_bt_user_control(const audio_evt_t *evt)
{
    if (evt->type == AUDIO_EVT_BT_DISCONNECTED) {
        cancel_playback("蓝牙断开或 AVRCP 不可用");
        return;
    }
    if (evt->type == AUDIO_EVT_BT_USER_CONTROL) {
        cancel_playback("用户或健康联动干预");
        return;
    }
    if (s_bt_paused_by_ai && (int32_t)(evt->ts_ms - s_bt_pause_at_ms) < 0) return;

    /* 切歌时同一播放器可能重复报告 STARTED/PLAYING，不能按来源仅过滤一次。 */
    if (s_skip_feedback && evt->ts_ms - s_skip_at < 800) {
        if (evt->type != AUDIO_EVT_BT_PAUSED && s_skip_keep_paused && bt_media_ready()) {
            s_skip_keep_paused = false;
            if (!bt_avrcp_pause_remote()) ESP_LOGW(TAG, "切歌后恢复暂停失败");
        }
        return;
    }
    if (evt->type == AUDIO_EVT_BT_PAUSED) {
        /* 自发 PAUSE 可迟到或同时产生 PAUSED/STOPPED。未经历重新播放时，
         * 连续暂停通知不是新的用户操作。显式屏幕操作已在上面单独处理。 */
        if (s_bt_paused_by_ai || !s_play_requested) return;
        cancel_playback("手机报告暂停");
        return;
    }
    cancel_playback("手机已开始播放，无需重复发送");
}

static int adjust_percent(int value, const char *cmd, int percent)
{
    if (strstr(cmd, "_SET")) return percent;
    value += strstr(cmd, "_UP") ? 10 : -10;
    return value < 0 ? 0 : value > 100 ? 100 : value;
}

/* 返回 NULL 表示已执行或登记成功。此处绝不切换音源。 */
static const char *execute_control(const audio_evt_t *e, int *volume_pct)
{
    const char *cmd = e->ctrl.name;
    bool volume = !strcmp(cmd, "VOL_SET") || !strcmp(cmd, "VOL_UP") || !strcmp(cmd, "VOL_DOWN");
    bool bright = !strcmp(cmd, "BRIGHT_SET") || !strcmp(cmd, "BRIGHT_UP") || !strcmp(cmd, "BRIGHT_DOWN");
    bool light = !strcmp(cmd, "LIGHT_ON") || !strcmp(cmd, "LIGHT_OFF");
    bool skip = !strcmp(cmd, "NEXT") || !strcmp(cmd, "PREV");
    bool play = !strcmp(cmd, "PLAY");
    if (!volume && !bright && !light && !skip && !play && strcmp(cmd, "PAUSE")) return "UNKNOWN_CMD";
    if (e->ctrl.bad_arg || ((strstr(cmd, "_SET") != NULL) != (e->ctrl.args[0] != 0))) return "BAD_ARG";

    if (volume) {
        int pct = adjust_percent((audio_vol_get() * 100 + AUDIO_VOL_MAX / 2) / AUDIO_VOL_MAX,
                                 cmd, e->ctrl.percent);
        if (pct == 0) bt_sli();
        else audio_vol_set((pct * AUDIO_VOL_MAX + 50) / 100);
        uint8_t applied = audio_vol_get();
        *volume_pct = (applied * 100 + AUDIO_VOL_MAX / 2) / AUDIO_VOL_MAX;
        audio_source_wroom_amp_set_mute(applied == 0);
        ESP_LOGI(TAG, "语音音量 %s 实际 %u/127 (%d%%)", cmd, (unsigned)applied, *volume_pct);
        ui_push_bt_volume();
        return NULL;
    }
    if (bright) {
        int pct = adjust_percent(leds_get_brightness(), cmd, e->ctrl.percent);
        return leds_set_brightness(pct) ? NULL : "FAILED";
    }
    if (light) {
        bool on = !strcmp(cmd, "LIGHT_ON");
        bool ok = on ? leds_on() : leds_off();
        ui_push_led_switch();
        if (on) ui_push_led_state();
        return ok ? NULL : "FAILED";
    }
    if (!bt_media_ready()) {
        if (play && !bt_con_flag) audio_source_bt_missing();
        cancel_playback("蓝牙断开或 AVRCP 不可用");
        return "NO_BT";
    }
    if (skip) {
        bool paused = !bt_a2d_is_playing() && !s_play_requested && !s_bt_resume_allowed;
        uint32_t sent_at = now_ms();
        if (!bt_avrcp_skip_remote(!strcmp(cmd, "NEXT"))) return "FAILED";
        s_skip_keep_paused = paused;
        s_skip_at = sent_at;
        s_skip_feedback = true;
        return NULL;
    }
    if (play) {
        s_resume_generation = atomic_load(&s_user_changes);
        s_play_requested = true;
        s_skip_keep_paused = false;
        ESP_LOGI(TAG, "已登记切回 A 路后播放");
        return NULL;
    }
    cancel_playback("语音暂停");
    if (bt_a2d_is_playing() && !bt_avrcp_pause_remote()) return "FAILED";
    return NULL;
}

static void handle_control(const audio_evt_t *e)
{
    int volume_pct = -1;
    const char *err = "NOT_OWNER";
    if (s_state == ST_IDLE && s_owner == OWNER_S3) {
        for (size_t i = 0; i < s_history_count; ++i) {
            const audio_evt_t *old = &s_history[i].event;
            if (old->ctrl.id != e->ctrl.id) continue;
            bool same = !strcmp(old->ctrl.name, e->ctrl.name) &&
                        !strcmp(old->ctrl.args, e->ctrl.args) &&
                        old->ctrl.bad_arg == e->ctrl.bad_arg;
            volume_pct = s_history[i].volume_pct;
            err = same ? s_history[i].error : "BAD_ARG";
            goto reply;
        }
        err = "BUSY";
        if (s_history_count < sizeof(s_history) / sizeof(s_history[0])) {
            /* 不执行已超过 S3 等待窗口的积压命令。 */
            if (now_ms() - e->ts_ms < 1800) err = execute_control(e, &volume_pct);
            s_history[s_history_count].volume_pct = volume_pct;
            s_history[s_history_count].event = *e;
            s_history[s_history_count++].error = err;
        }
    }
reply:
    if (err) s3_link_send("CTRL_ERR:%s,%" PRIu32 ",%s", e->ctrl.name, e->ctrl.id, err);
    else if (S3_CTRL_VOLUME_ACK && volume_pct >= 0)
        s3_link_send("CTRL_ACK:%s,%" PRIu32 ",%d", e->ctrl.name, e->ctrl.id, volume_pct);
    else s3_link_send("CTRL_ACK:%s,%" PRIu32, e->ctrl.name, e->ctrl.id);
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
            if (s_play_requested) cancel_playback("STOPPED 超时");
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
        handle_req_s3(evt);
        break;
    case AUDIO_EVT_RELEASE_S3:
        handle_release_s3(evt->seq);
        break;
    case AUDIO_EVT_AI_READY:
        if (strcmp(s_ready_id, evt->seq) != 0) {
            /* 链路层已校验为最多 10 位的十进制数。 */
            strlcpy(s_ready_id, evt->seq, sizeof(s_ready_id));
            s_ready_pending = true;
        }
        s3_link_send("EVENT_ACK:AI_READY,%s", evt->seq);
        break;
    case AUDIO_EVT_CTRL:
        handle_control(evt);
        break;
    case AUDIO_EVT_BT_PAUSED:
    case AUDIO_EVT_BT_PLAYING:
    case AUDIO_EVT_BT_STARTED:
    case AUDIO_EVT_BT_DISCONNECTED:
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

static void post_bt_event(audio_evt_type_t type)
{
    if (s_evt_queue == NULL) {
        return;
    }
    audio_evt_t evt = {0};
    evt.type = type;
    evt.ts_ms = now_ms();
    if (xQueueSend(s_evt_queue, &evt, 0) != pdTRUE) {
        ESP_LOGW(TAG, "BT 控制事件队列满，本次状态变化被丢弃");
    }
}

void audio_source_on_bt_disconnected(void)
{
    atomic_fetch_add(&s_user_changes, 1);
    post_bt_event(AUDIO_EVT_BT_DISCONNECTED);
}

void audio_source_on_bt_user_control(void)
{
    atomic_fetch_add(&s_user_changes, 1);
    post_bt_event(AUDIO_EVT_BT_USER_CONTROL);
}

void audio_source_on_bt_started(void)
{
    post_bt_event(AUDIO_EVT_BT_STARTED);
}

void audio_source_on_bt_playback(bool playing)
{
    post_bt_event(playing ? AUDIO_EVT_BT_PLAYING : AUDIO_EVT_BT_PAUSED);
}

// BLE 回调只合并事件。快照、音源切换、渐变及恢复由 audio_src 串行执行。
static portMUX_TYPE s_watch_lock = portMUX_INITIALIZER_UNLOCKED;
static watch_batch_t s_batch;
static uint32_t s_event_at[3];
static uint16_t s_event_seq[3];
static atomic_int s_sleep;
static atomic_bool s_wake;
static atomic_uint s_dim = 1000;
static unsigned s_from = 1000, s_target = 1000;
static uint32_t s_ramp_at, s_cutoff;
static bool s_cut, s_have_cutoff;
static char s_cancelled[32], s_stop_seq[32];
static uint32_t s_stop_sent;

static void send_sleep_stop(void)
{
    s_stop_sent = now_ms();
    s3_link_send("SLEEP:S3,%s", s_stop_seq);
    s3_link_send("OWNER:WROOM,%s", s_stop_seq);
}

static struct {
    bool valid, playing, power, mute, light;
    uint8_t volume, mode, brightness;
    uint32_t rgb[3];
} s_saved;

bool audio_source_watch_event(int event, uint16_t seq)
{
    if (!s_evt_queue || event < 0 || event > WATCH_RESTORE) return false;
    uint32_t at = now_ms();
    portENTER_CRITICAL(&s_watch_lock);
    if (event <= 2 && !(s_batch.states & (1u << event))) {
        s_event_at[event] = at;
        s_event_seq[event] = seq;
    }
    watch_add(&s_batch, event);
    portEXIT_CRITICAL(&s_watch_lock);
    return true;
}

uint8_t health_get_sleep_flag(void) { return atomic_load(&s_sleep); }
uint16_t health_get_dim_permille(void) { return atomic_load(&s_dim); }

void health_on_output_enabled(void)
{
    if (health_get_sleep_flag() == HEALTH_SLEEP_ASLEEP)
        atomic_store(&s_wake, true);
}

void health_on_a2dp_connected(void) { health_on_output_enabled(); }
void health_on_user_play(void) { health_on_output_enabled(); }

static bool sync_gain(bool force)
{
    static uint32_t last_gain = UINT32_MAX, last_tx;
    uint32_t gain = audio_vol_get_gain_q15();
    uint32_t now = now_ms();
    if (!force && gain == last_gain && now - last_tx < 500) return true;
    if (!s3_link_send("GAIN:%lu", (unsigned long)gain)) return false;
    last_gain = gain;
    last_tx = now;
    return true;
}

static void apply_dim(unsigned dim)
{
    if (dim == s_dim) return;
    s_dim = dim;
    audio_vol_set_dim_permille(dim);
    leds_set_dim_permille(dim);
}

static void save_before_sleep(void)
{
    if (s_saved.valid) return;
    s_saved.playing = bt_a2d_is_playing() || s_play_requested ||
        (s_bt_paused_by_ai && s_bt_resume_allowed &&
         s_resume_generation == atomic_load(&s_user_changes));
    s_saved.power = amp_is_powered();
    s_saved.mute = amp_is_muted();
    s_saved.volume = audio_vol_get();
    s_saved.light = leds_is_on();
    s_saved.brightness = leds_get_brightness();
    s_saved.mode = leds_get_mode();
    leds_get_rgb(&s_saved.rgb[0], &s_saved.rgb[1], &s_saved.rgb[2]);
    s_saved.valid = true;
}

static void reclaim_output(void)
{
    cancel_playback("手表睡眠联动");
    manager_force_amp(false, true);
    mux_enable(false);
    if (s_prompt) {
        bt_prompt_end();
        s_prompt = PROMPT_NONE;
    }
    atomic_store(&s_connection_prompt, PROMPT_NONE);
    atomic_store(&s_missing_prompt, false);
    s_ready_pending = false;
    s_cutoff = now_ms();
    s_have_cutoff = true;
    strlcpy(s_cancelled, s_s3_seq, sizeof(s_cancelled));
    reset_wait();
    reset_controls();
    s_s3_active = s_start_sent = s_release_pending = s_boot_owner_wait = false;
    s_owner = OWNER_WROOM;
    s_state = ST_IDLE;
    mux_select_wroom();
    make_wroom_seq(s_stop_seq, sizeof(s_stop_seq));
    send_sleep_stop();
    s_cut = true;
}

static void release_output(void)
{
    atomic_store(&s_sleep, HEALTH_SLEEP_AWAKE);
    s_target = s_from = 1000;
    apply_dim(1000);
    if (s_cut) {
        s_cut = false;
        mux_enable(true);
        manager_set_wroom_amp_allowed(true);
    }
}

static void manual_wake(void)
{
    if (!s_cut) return;
    release_output();
    s_saved.valid = false;
    ESP_LOGI(TAG, "新输出请求解除睡眠锁定 SLEEP=0 snapshot=0");
}

static bool restore_output(void)
{
    if (!s_saved.valid) return true;
    // 恢复的是音乐意图，不恢复已打断的小智语句。
    if (!s_cut && (s_owner != OWNER_WROOM || s_state != ST_IDLE || s_prompt))
        reclaim_output();
    bool ok = leds_off();
    for (unsigned i = 0; i < 3; ++i) leds_set_color(i, s_saved.rgb[i]);
    leds_set_mode(s_saved.mode);
    ok &= leds_set_brightness(s_saved.brightness);
    audio_vol_set(s_saved.volume);
    // 手机绝对音量由 AVRCP 独占，恢复本机设置时保留手机最新值。
    audio_source_wroom_amp_set_mute(s_saved.mute);
    audio_source_wroom_amp_set_power(s_saved.power);
    release_output();
    if (s_saved.light) ok &= leds_on();
    ok &= amp_is_powered() == s_saved.power && amp_is_muted() == s_saved.mute;
    ok &= sync_gain(true);
    if (s_saved.playing && !bt_a2d_is_playing())
        ok &= bt_media_ready() && bt_avrcp_play_remote();
    if (!s_saved.playing && bt_a2d_is_playing()) ok &= bt_avrcp_pause_remote();
    ui_push_bt_volume();
    ui_push_led_switch();
    ui_push_led_state();
    if (ok) s_saved.valid = false;
    return ok;
}

static void poll_watch(void)
{
    static uint32_t last, last_step;
    uint32_t now = now_ms();
    if (atomic_exchange(&s_wake, false)) manual_wake();
    if (s_stop_seq[0] && now - s_stop_sent >= 1000) send_sleep_stop();
    if (!s_cut && s_dim != s_target && now - last_step >= 100) {
        last_step = now;
        apply_dim(watch_ramp(s_from, s_target, now - s_ramp_at,
                  s_target == 1000 ? HEALTH_DIM_UP_MS : HEALTH_DIM_DOWN_MS));
        if (s_target == 1000 && s_dim == 1000) s_saved.valid = false;
    }
    if (now - last < HEALTH_TICK_MS) return;
    last = now;
    portENTER_CRITICAL(&s_watch_lock);
    watch_batch_t batch = s_batch;
    int event = watch_priority(batch);
    unsigned seq = event == WATCH_NONE ? 0 : s_event_seq[event];
    uint32_t at = event == WATCH_NONE ? now : s_event_at[event];
    s_batch = (watch_batch_t){0};
    portEXIT_CRITICAL(&s_watch_lock);

    if (batch.restores) {
        bool had_snapshot = s_saved.valid;
        bool ok = restore_output();
        ESP_LOGI(TAG, "RESTORE %s snapshot=%d->%d SLEEP=%d local=%u AVRCP=%u",
                 ok ? "ACK" : "ERR", had_snapshot, s_saved.valid, (int)s_sleep,
                 (unsigned)audio_vol_get(), (unsigned)audio_vol_get_remote());
        const char *result = ok ? "$ACK,RESTORE\r\n" : "$ERR,RESTORE\r\n";
        for (unsigned i = 0; i < batch.restores; ++i) {
            if (ble_client_send((uint8_t *)result, strlen(result)) != 0)
                ESP_LOGW(TAG, "RESTORE 回执发送失败");
        }
    }
    if (event == WATCH_NONE) return;
    ESP_LOGI(TAG, "仲裁 SLEEP=%d seq=%u mask=0x%x snapshot=%d",
             event, seq, batch.states, s_saved.valid);
    if (event == HEALTH_SLEEP_ASLEEP) {
        save_before_sleep();
        reclaim_output();
        bt_sleep();
        if (!leds_off()) ESP_LOGE(TAG, "灯带关断失败");
        s_target = s_from = 1000;
        apply_dim(1000);
        s_sleep = HEALTH_SLEEP_ASLEEP;
        ESP_LOGI(TAG, "SLEEP=2 seq=%u 已请求暂停及收回S3 amp=%d led=%d snapshot=%d",
                 seq, amp_is_powered(), leds_is_on(), s_saved.valid);
        ui_push_led_switch();
        return;
    }
    if (s_cut || event == s_sleep) {
        ESP_LOGI(TAG, "SLEEP=%d seq=%u 保持当前状态=%d locked=%d snapshot=%d",
                 event, seq, (int)s_sleep, s_cut, s_saved.valid);
        return;
    }
    if (event == HEALTH_SLEEP_DROWSY) save_before_sleep();
    s_sleep = event;
    s_from = s_dim;
    s_target = event == HEALTH_SLEEP_DROWSY ? HEALTH_DIM_FLOOR_PERMILLE : 1000;
    s_ramp_at = at;
    ESP_LOGI(TAG, "SLEEP=%d seq=%u 音量/灯带渐变 %u->%u‰ snapshot=%d",
             event, seq, s_from, s_target, s_saved.valid);
    if (event == HEALTH_SLEEP_AWAKE && s_dim == 1000) s_saved.valid = false;
}

static bool stale_request(const audio_evt_t *evt)
{
    if (s_stop_seq[0]) return true; // 等待 S3 确认旧会话已停止
    if (s_have_cutoff && now_ms() - s_cutoff > 5000) s_have_cutoff = false;
    return s_have_cutoff && ((int32_t)(evt->ts_ms - s_cutoff) <= 0 ||
                             !strcmp(s_cancelled, evt->seq));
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
        uint32_t wait_ms = s_prompt ? 0 : 50;

        if (s_state != ST_IDLE) {
            int32_t remaining = (int32_t)(s_deadline_ms - now_ms());
            if (remaining <= 0) {
                wait_ms = 0;
            } else if (remaining < (int32_t)wait_ms) {
                wait_ms = (uint32_t)remaining;
            }
        }

        TickType_t ticks = pdMS_TO_TICKS(wait_ms);
        if (wait_ms > 0 && ticks == 0) {
            ticks = 1;
        }

        bool received = xQueueReceive(s_evt_queue, &evt, ticks) == pdTRUE;
        poll_watch();
        sync_gain(false);
        if (received && evt.type == AUDIO_EVT_STOPPED && s_stop_seq[0] &&
            !strcmp(evt.seq, s_stop_seq)) {
            s_stop_seq[0] = 0;
        } else if (received && (!s_cut || evt.type == AUDIO_EVT_REQ_S3)) {
            handle_event(&evt);
        }
        s3_link_flush_busy();
        if (!s_cut) {
            on_tick();
            pump_prompt();
        }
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

    ok = xTaskCreate(app_task, "audio_src", 6144, NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建音源状态机任务失败");
        abort();
    }

    ESP_LOGI(TAG, "WROOM 音源管理初始化完成：UART1 TX=GPIO%d RX=GPIO%d，MUX_CON=GPIO%d，Home=GPIO%d",
             (int)S3_LINK_TX_GPIO, (int)S3_LINK_RX_GPIO,
             (int)MUX_CON_GPIO, (int)HOME_KEY_GPIO);
}
