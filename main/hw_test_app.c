/**
 * @file hw_test_app.c
 * @brief 新版 PCB 硬件测试固件：按键、音源仲裁、MUX、功放、UART 协议状态机。
 *
 * 只做需求里的 5 件事：
 *   1. 电池 ADC（adc.c）；
 *   2. WROOM <-> S3 UART1 协议（s3_link.c）；
 *   3. SN74LVC157A 通道选择（mux.c）；
 *   4. WROOM 自己的 I2S 测试语音（wroom_voice.c）；
 *   5. 与 S3 配合完成共享 PCM5102/PAM8403/扬声器的真实切换。
 *
 * 仲裁规则（WROOM 是唯一决策者）：
 *   - GPIO32 按下 -> 切到 WROOM（若当前已是 WROOM，则重播并重新确认）；
 *   - 收到 REQ:S3 -> 切到 S3（若当前已是 S3，则重新走一遍握手，S3 自己重播）；
 *   - 任何一步超时/失败 -> 功放静音 + MUX 禁用 + 音源未知，等下一次按键重试。
 *
 * 所有等待都由状态机 + deadline 完成，没有任何一处 sleep 等待 UART 回复，
 * 因此按键、串口日志、电池采样都不会被切换流程长时间阻塞。
 */
#include "hw_test_app.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_chip_info.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "adc.h"
#include "amp.h"
#include "hw_test_config.h"
#include "hw_test_events.h"
#include "mux.h"
#include "s3_link.h"
#include "wroom_voice.h"

static const char *TAG = "hwtest";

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
 * 全局状态（只在 app_task 里修改）
 * ===================================================================== */
static QueueHandle_t s_evt_queue = NULL;

static sw_state_t s_state = ST_IDLE;
static owner_t    s_owner = OWNER_UNKNOWN;
static bool       s_s3_active = false;     /* S3 已 ACTIVE 且尚未 STOPPED */
static bool       s_start_sent = false;    /* 本轮是否已经给 S3 发过 START */

static reply_t    s_waiting = REPLY_NONE;
static char       s_seq[32] = {0};
static char       s_s3_seq[32] = {0};   /* 最近一次 REQ:S3 的序号（STOP/OWNER:WROOM 必须原样复用） */
static uint32_t   s_deadline_ms = 0;
static uint32_t   s_retry_at_ms = 0;
static int        s_retry_left = 0;

static uint32_t   s_wroom_seq = 0;
static uint32_t   s_last_status_ms = 0;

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
    case REPLY_STOPPED:  return "STOPPED";
    case REPLY_READY:    return "READY";
    case REPLY_ACTIVE:   return "ACTIVE";
    case REPLY_ACK_WROOM:return "ACK_OWNER:WROOM";
    case REPLY_ACK_S3:   return "ACK_OWNER:S3";
    default:             return "无";
    }
}

/* WROOM 自己发起的握手用 "W<数字>" 作序号，和 S3 的数字序号区分开，
 * 但同样满足协议"只允许字母/数字/_-，长度 < 32"的约束。 */
static void make_wroom_seq(char *out, size_t out_size)
{
    s_wroom_seq++;
    snprintf(out, out_size, "W%" PRIu32, s_wroom_seq);
}

/* 协议 2.1 要求：WROOM 必须在 PREPARE/START/STOP/OWNER:* 中原样带回 REQ 的序号。
 * 所以只要收到过 REQ:S3，STOP / OWNER:WROOM 都复用那个序号（S3 会用序号过滤过期命令）；
 * 只有上电后从未收到 REQ（例如开机默认切 WROOM）时才自造一个 W 序号。 */
static void make_session_seq(char *out, size_t out_size)
{
    if (s_s3_seq[0] != '\0') {
        snprintf(out, out_size, "%s", s_s3_seq);
    } else {
        make_wroom_seq(out, out_size);
    }
}

static void begin_wait(reply_t reply, const char *seq, uint32_t timeout_ms)
{
    s_waiting = reply;

    /* 注意：seq 有可能就是 s_seq 本身（OWNER/START 沿用的是同一个序号），
     * 所以这里用 memmove 而不是 snprintf(dst, ..., "%s", dst)，避免源/目的重叠。 */
    size_t n = strnlen(seq, sizeof(s_seq) - 1);
    memmove(s_seq, seq, n);
    s_seq[n] = '\0';

    s_deadline_ms = now_ms() + timeout_ms;
    s_retry_at_ms = now_ms() + PROTO_RETRY_INTERVAL_MS;
    s_retry_left = PROTO_MAX_RETRIES;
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
 * 失败处理
 * ===================================================================== */
static void finalize_fail(const char *why)
{
    /* 需求：任何切换失败或 UART 超时，必须保持功放静音 + MUX 禁用 */
    amp_set_mute(true);
    mux_enable(false);
    wroom_voice_stop();

    s_waiting = REPLY_NONE;
    s_state = ST_IDLE;
    s_s3_active = false;
    s_start_sent = false;
    s_owner = OWNER_UNKNOWN;

    ESP_LOGW(TAG, "切换结果: 失败（%s）-> 功放静音、MUX 禁用、音源未知；按 GPIO%d 可重试",
             why, (int)SRC_BUTTON_GPIO);
    log_bus("失败后状态");
}

static void fail_switch(const char *why)
{
    ESP_LOGE(TAG, "切换失败: %s（发生在 %s）", why, state_name(s_state));

    /* 先做到绝对安全，再决定是否要通知 S3 停止 */
    amp_set_mute(true);
    mux_enable(false);
    wroom_voice_stop();
    s_waiting = REPLY_NONE;

    if (s_s3_active || s_start_sent) {
        make_session_seq(s_seq, sizeof(s_seq));
        ESP_LOGW(TAG, "S3 可能仍在输出，发送 STOP:%s 做清理", s_seq);
        s3_link_send("STOP:S3,%s", s_seq);
        s_deadline_ms = now_ms() + PROTO_FAIL_STOP_WAIT_MS;
        s_state = ST_FAIL_WAIT_STOPPED;
        return;
    }

    finalize_fail(why);
}

/* =====================================================================
 * 切换到 WROOM
 * ===================================================================== */
static void enter_wroom_setup(void)
{
    /* 步骤 3~6：CON 切到 WROOM -> 启动 I2S（先只给时钟/静音）-> 使能 MUX */
    mux_select_wroom();

    if (!wroom_voice_arm()) {
        fail_switch("WROOM I2S 通道使能失败");
        return;
    }

    mux_enable(true);
    vTaskDelay(pdMS_TO_TICKS(20));      /* 让 PCM5102 先看到稳定 BCLK/LRCK */

    /* 步骤 7：确认 MUX 已按 WROOM 选通后才解除功放静音 */
    amp_set_mute(false);

    /* 步骤 8：通知 S3 当前音源是 WROOM，并等它确认（序号复用本次 S3 会话） */
    make_session_seq(s_seq, sizeof(s_seq));
    ESP_LOGI(TAG, "发送 OWNER:WROOM,%s 并等待确认", s_seq);
    s3_link_send("OWNER:WROOM,%s", s_seq);
    begin_wait(REPLY_ACK_WROOM, s_seq, PROTO_OWNER_TIMEOUT_MS);
    s_state = ST_W2W_WAIT_ACK;
    log_bus("已切到 WROOM，等 S3 确认");
}

static void finish_wroom(void)
{
    s_owner = OWNER_WROOM;
    s_s3_active = false;
    s_start_sent = false;
    s_waiting = REPLY_NONE;
    s_state = ST_IDLE;

    ESP_LOGI(TAG, "切换结果: 成功 -> 当前音源 = WROOM（MUX A 通道）");
    log_bus("WROOM 就绪");

    /* 步骤 9：播放 WROOM 专属测试语音 */
    if (!wroom_voice_play()) {
        fail_switch("启动 WROOM 测试语音失败");
    }
}

static void start_switch_to_wroom(const char *why)
{
    ESP_LOGI(TAG, "========== 音源切换请求 -> WROOM（%s，当前=%s） ==========", why, owner_name(s_owner));

    /* 步骤 1~2：先静音、再禁用 MUX（顺序不能反） */
    amp_set_mute(true);
    mux_enable(false);

    /* 步骤 3：如果 S3 正在输出，先 STOP 并等 STOPPED（序号必须复用 REQ 的序号） */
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
    ESP_LOGI(TAG, "========== 音源切换请求 -> S3（S3 REQ 序号 %s，当前=%s） ==========",
             req_seq, owner_name(s_owner));

    /* 步骤 1~2：先静音、再禁用 MUX */
    amp_set_mute(true);
    mux_enable(false);

    /* 步骤 3：停止 WROOM I2S 输出（会关闭 BCLK/WS，引脚保持低电平） */
    wroom_voice_stop();

    /* 步骤 4：CON 切到 S3（此时 MUX 仍禁用，输出高阻） */
    mux_select_s3();

    /* 步骤 5：PREPARE -> READY */
    snprintf(s_seq, sizeof(s_seq), "%s", req_seq);
    snprintf(s_s3_seq, sizeof(s_s3_seq), "%s", req_seq);   /* 记住本次会话序号，STOP/OWNER:WROOM 复用 */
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
    s_waiting = REPLY_NONE;
    s_state = ST_IDLE;

    ESP_LOGI(TAG, "切换结果: 成功 -> 当前音源 = S3（MUX B 通道）");
    log_bus("S3 就绪");
}

/* =====================================================================
 * 应答处理
 * ===================================================================== */
static reply_t reply_from_event(hw_evt_type_t type)
{
    switch (type) {
    case HW_EVT_STOPPED:   return REPLY_STOPPED;
    case HW_EVT_READY:     return REPLY_READY;
    case HW_EVT_ACTIVE:    return REPLY_ACTIVE;
    case HW_EVT_ACK_WROOM: return REPLY_ACK_WROOM;
    case HW_EVT_ACK_S3:    return REPLY_ACK_S3;
    default:               return REPLY_NONE;
    }
}

static void handle_reply(hw_evt_type_t type, const char *seq)
{
    /* 失败清理阶段：只要收到 STOPPED 就结束（序号不强校验） */
    if (s_state == ST_FAIL_WAIT_STOPPED) {
        if (type == HW_EVT_STOPPED) {
            ESP_LOGI(TAG, "S3 已停止（STOPPED:%s），清理完成", seq);
            finalize_fail("切换失败，S3 已停止");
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
        s_waiting = REPLY_NONE;
        enter_wroom_setup();
        break;

    case ST_W2W_WAIT_ACK:
        ESP_LOGI(TAG, "S3 已确认当前音源为 WROOM（ACK_OWNER:WROOM）");
        finish_wroom();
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
        amp_set_mute(false);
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
 * 按键 / REQ
 * ===================================================================== */
static void handle_button(void)
{
    if (s_state != ST_IDLE) {
        ESP_LOGW(TAG, "GPIO%d 按键被忽略：正在切换（%s）", (int)SRC_BUTTON_GPIO, state_name(s_state));
        return;
    }

    if (s_owner == OWNER_WROOM) {
        ESP_LOGI(TAG, "GPIO%d 按下：当前已是 WROOM，重播测试语音并重新同步双方状态",
                 (int)SRC_BUTTON_GPIO);
    } else {
        ESP_LOGI(TAG, "GPIO%d 按下：请求切换到 WROOM", (int)SRC_BUTTON_GPIO);
    }
    start_switch_to_wroom("WROOM 按键");
}

static void handle_req_s3(const char *seq)
{
    if (s_state != ST_IDLE) {
        ESP_LOGW(TAG, "收到 REQ:S3,%s 但正在切换（%s），忽略；S3 会在 1.5 s 后自己超时",
                 seq, state_name(s_state));
        return;
    }

    if (s_owner == OWNER_S3) {
        ESP_LOGI(TAG, "收到 REQ:S3,%s：当前已是 S3，重新握手并让 S3 重播", seq);
    } else {
        ESP_LOGI(TAG, "收到 REQ:S3,%s：S3 请求成为音源", seq);
    }
    start_switch_to_s3(seq);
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
            finalize_fail("失败清理等 STOPPED 超时（MUX 已禁用，不会出声）");
        }
        return;
    }

    if (s_state == ST_IDLE) {
        if ((int32_t)(now - s_last_status_ms) >= (int32_t)HW_STATUS_LOG_PERIOD_MS) {
            s_last_status_ms = now;
            log_bus("周期状态");
        }
        return;
    }

    if ((int32_t)(now - s_deadline_ms) >= 0) {
        fail_switch("等待 S3 应答超时");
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
static void handle_event(const hw_evt_t *evt)
{
    switch ((hw_evt_type_t)evt->type) {
    case HW_EVT_BUTTON_WROOM:
        handle_button();
        break;
    case HW_EVT_REQ_S3:
        handle_req_s3(evt->seq);
        break;
    case HW_EVT_READY:
    case HW_EVT_ACTIVE:
    case HW_EVT_STOPPED:
    case HW_EVT_ACK_WROOM:
    case HW_EVT_ACK_S3:
        handle_reply((hw_evt_type_t)evt->type, evt->seq);
        break;
    default:
        ESP_LOGW(TAG, "未知事件 %d", evt->type);
        break;
    }
}

static void app_task(void *arg)
{
    (void)arg;

    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "上电默认音源 = WROOM（按需求不自动播放，等 GPIO%d 按键）", (int)SRC_BUTTON_GPIO);
    s_last_status_ms = now_ms();
    start_switch_to_wroom("上电初始化");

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

        hw_evt_t evt;
        if (xQueueReceive(s_evt_queue, &evt, ticks) == pdTRUE) {
            handle_event(&evt);
        }
        on_tick();
    }
}

/* =====================================================================
 * 按键任务（GPIO32，低有效，内部上拉，30 ms 消抖）
 * ===================================================================== */
static void button_task(void *arg)
{
    (void)arg;

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << SRC_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = SRC_BUTTON_PULL_UP ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = SRC_BUTTON_PULL_UP ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    int stable = gpio_get_level(SRC_BUTTON_GPIO);
    int last_raw = stable;
    TickType_t change_tick = xTaskGetTickCount();

    ESP_LOGI(TAG, "按键 GPIO%d 就绪：低有效、内部上拉=%d、消抖 %d ms（当前电平=%d）",
             (int)SRC_BUTTON_GPIO, SRC_BUTTON_PULL_UP, SRC_BUTTON_DEBOUNCE_MS, stable);

    for (;;) {
        int raw = gpio_get_level(SRC_BUTTON_GPIO);

        if (raw != last_raw) {
            last_raw = raw;
            change_tick = xTaskGetTickCount();
        } else if (raw != stable &&
                   (xTaskGetTickCount() - change_tick) >= pdMS_TO_TICKS(SRC_BUTTON_DEBOUNCE_MS)) {
            stable = raw;

            if (stable == SRC_BUTTON_ACTIVE_LEVEL) {
                ESP_LOGI(TAG, "GPIO%d 检测到按下（低电平）", (int)SRC_BUTTON_GPIO);
                hw_evt_t evt = {0};
                evt.type = HW_EVT_BUTTON_WROOM;
                if (xQueueSend(s_evt_queue, &evt, 0) != pdTRUE) {
                    ESP_LOGE(TAG, "按键事件队列满，本次按下被丢弃");
                }
            } else {
                ESP_LOGI(TAG, "GPIO%d 已松开", (int)SRC_BUTTON_GPIO);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(SRC_BUTTON_POLL_MS));
    }
}

/* =====================================================================
 * 入口
 * ===================================================================== */
void hw_test_app_main(void)
{
    esp_chip_info_t chip = {0};
    esp_chip_info(&chip);

    ESP_LOGW(TAG, "==========================================================");
    ESP_LOGW(TAG, " ESP32-WROOM-32E 新版 PCB 硬件测试固件（CONFIG_WROOM_HW_TEST=y）");
    ESP_LOGW(TAG, " 只验证：电池 ADC / UART1 双主控 / SN74LVC157A / WROOM I2S / 共享音频链路");
    ESP_LOGW(TAG, " 原版蓝牙音箱功能不在本模式下初始化，烧回原版固件即可恢复");
    ESP_LOGW(TAG, "==========================================================");
    ESP_LOGI(TAG, "芯片: %s rev%d.%d, %d 核, IDF %s",
             chip.model == CHIP_ESP32 ? "ESP32" : "其它",
             chip.revision / 100, chip.revision % 100,
             chip.cores, esp_get_idf_version());

    ESP_LOGI(TAG, "引脚: MUX_CON=GPIO%d MUX_OE_N=GPIO%d | UART1 TX=GPIO%d RX=GPIO%d | "
                  "I2S BCK=%d WS=%d DOUT=%d | 按键=GPIO%d | BAT_ADC=GPIO%d",
             (int)MUX_CON_GPIO, (int)MUX_OE_N_GPIO,
             (int)S3_LINK_TX_GPIO, (int)S3_LINK_RX_GPIO,
             (int)VOICE_I2S_BCK_GPIO, (int)VOICE_I2S_WS_GPIO, (int)VOICE_I2S_DOUT_GPIO,
             (int)SRC_BUTTON_GPIO, (int)BAT_ADC_GPIO);

    /* 1. MUX 最先初始化：上电即处于"选 WROOM + 禁用"，保证总线安全 */
    mux_init();

    /* 2. 功放：供电但保持静音，等状态机确认 MUX/I2S 后再解除 */
    amp_init_quiet();

    /* 3. 电池 ADC（独立任务，1 s 一次） */
    battery_adc_init();

    /* 4. WROOM I2S 通道（先不使能） */
    wroom_voice_init();

    /* 5. 事件队列 + UART1 协议链路 */
    s_evt_queue = xQueueCreate(16, sizeof(hw_evt_t));
    if (s_evt_queue == NULL) {
        ESP_LOGE(TAG, "创建事件队列失败");
        abort();
    }
    s3_link_init(s_evt_queue);

    /* 6. 按键任务 */
    BaseType_t ok = xTaskCreate(button_task, "hw_button", 3072, NULL, 3, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建按键任务失败");
        abort();
    }

    /* 7. 状态机任务 */
    ok = xTaskCreate(app_task, "hw_test", 4096, NULL, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建测试状态机任务失败");
        abort();
    }
}
