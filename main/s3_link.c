/**
 * @file s3_link.c
 * @brief UART1 协议链路实现。
 *
 * 设计：
 *   - 接收任务用 20 ms 超时轮询 uart_read_bytes，按 '\n' 断行，兼容 CRLF；
 *   - 每行解析成 audio_evt_t 投递到主事件队列（不在这里做任何阻塞等待）；
 *   - 发送用互斥锁保护 uart_write_bytes，一行只有几十字节，写进 2 KB 发送环形缓冲
 *     即返回，不会阻塞调用者；
 *   - '#' 开头的行视为注释（方便用串口助手手工注入测试），不产生事件。
 */
#include "s3_link.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/semphr.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "board_config.h"

static const char *TAG = "s3link";

static QueueHandle_t     s_evt_queue = NULL;
static SemaphoreHandle_t s_tx_lock = NULL;
static s3_link_stats_t   s_stats;

/* -------------------------------------------------------------------------
 * 工具
 * ---------------------------------------------------------------------- */
static const char *evt_name(audio_evt_type_t type)
{
    switch (type) {
    case AUDIO_EVT_AI_READY:   return "AI_READY";
    case AUDIO_EVT_REQ_S3:     return "REQ_S3";
    case AUDIO_EVT_RELEASE_S3: return "RELEASE_S3";
    case AUDIO_EVT_READY:      return "READY";
    case AUDIO_EVT_ACTIVE:     return "ACTIVE";
    case AUDIO_EVT_STOPPED:    return "STOPPED";
    case AUDIO_EVT_ACK_WROOM:  return "ACK_WROOM";
    case AUDIO_EVT_ACK_S3:     return "ACK_S3";
    default:                return "?";
    }
}

static bool parse_seq_token(const char *text, char *out, size_t out_size)
{
    if (text == NULL || *text == '\0') {
        return false;
    }
    size_t len = strlen(text);
    if (len == 0 || len >= out_size || len >= 32) {
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)text[i];
        if (!isalnum(c) && c != '_' && c != '-') {
            return false;
        }
    }
    memcpy(out, text, len + 1);
    return true;
}

/* 仅 RX 任务访问。主队列满时暂存最新 REQ，下一次轮询按队尾顺序补投。 */
static audio_evt_t s_pending_req;

static void retry_pending_req(void)
{
    if (s_pending_req.type != AUDIO_EVT_REQ_S3) return;
    uint32_t age = (uint32_t)(esp_timer_get_time() / 1000) - s_pending_req.ts_ms;
    if (age >= 2500) {
        ESP_LOGW(TAG, "积压 REQ 已过期: %s", s_pending_req.seq);
    } else if (xQueueSend(s_evt_queue, &s_pending_req, 0) != pdTRUE) {
        return;
    }
    s_pending_req.type = AUDIO_EVT_NONE;
}

static void post_event(audio_evt_type_t type, const char *seq)
{
    audio_evt_t evt = {0};
    evt.type = (uint8_t)type;
    evt.ts_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (seq != NULL) {
        snprintf(evt.seq, sizeof(evt.seq), "%s", seq);
    }

    if (type == AUDIO_EVT_REQ_S3) s_pending_req.type = AUDIO_EVT_NONE;
    if (xQueueSend(s_evt_queue, &evt, 0) != pdTRUE) {
        if (type == AUDIO_EVT_REQ_S3) {
            s_pending_req = evt;
            ESP_LOGW(TAG, "队列满，暂存 REQ:%s", seq);
            return;
        }
        s_stats.errors++;
        ESP_LOGE(TAG, "事件队列满，丢弃 %s seq=%s", evt_name(type), evt.seq);
        return;
    }
}

static size_t trim_line(char *line)
{
    size_t len = strlen(line);
    while (len > 0 && isspace((unsigned char)line[len - 1])) {
        line[--len] = '\0';
    }
    size_t start = 0;
    while (line[start] != '\0' && isspace((unsigned char)line[start])) {
        start++;
    }
    if (start > 0) {
        memmove(line, line + start, strlen(line + start) + 1);
    }
    return strlen(line);
}

/* -------------------------------------------------------------------------
 * 解析一行
 * ---------------------------------------------------------------------- */
static bool decimal(const char *p, size_t len, uint32_t *out)
{
    uint32_t n = 0;
    if (!len || len > 10) return false;
    for (size_t i = 0; i < len; ++i) {
        unsigned digit = (unsigned)(p[i] - '0');
        if (digit > 9 || n > (UINT32_MAX - digit) / 10) return false;
        n = n * 10 + digit;
    }
    *out = n;
    return true;
}

/* 主队列饱和时仍由音源任务发送 BUSY，RX 不等待发送锁。 */
static QueueHandle_t s_busy;

void s3_link_flush_busy(void)
{
    audio_evt_t e;
    if (xQueueReceive(s_busy, &e, 0) == pdTRUE) {
        s3_link_send("CTRL_ERR:%s,%" PRIu32 ",BUSY", e.ctrl.name, e.ctrl.id);
    }
}

static void post_control(const char *name)
{
    audio_evt_t e = {.type = AUDIO_EVT_CTRL, .ts_ms = (uint32_t)(esp_timer_get_time() / 1000)};
    size_t n = strspn(name, "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_");
    if (!n || n >= sizeof(e.ctrl.name) || name[n] != ',') goto invalid;
    memcpy(e.ctrl.name, name, n);
    const char *seq = name + n + 1;
    const char *args = seq + strcspn(seq, ",");
    if (!decimal(seq, args - seq, &e.ctrl.id) || !e.ctrl.id) goto invalid;

    if (*args) {
        uint32_t pct;
        if (!decimal(args + 1, strlen(args + 1), &pct) || pct > 100) {
            e.ctrl.bad_arg = true;
        } else {
            strcpy(e.ctrl.args, args);
            e.ctrl.percent = pct;
        }
    }
    /* 为 STOPPED、ACK 和手动操作预留位置。 */
    if (uxQueueSpacesAvailable(s_evt_queue) <= 3 || xQueueSend(s_evt_queue, &e, 0) != pdTRUE) {
        s_stats.errors++;
        if (xQueueSend(s_busy, &e, 0) != pdTRUE) {
            ESP_LOGE(TAG, "CTRL 拒绝队列满，序号=%" PRIu32, e.ctrl.id);
        }
    }
    return;
invalid:
    s_stats.errors++;
    ESP_LOGW(TAG, "CTRL 命令名或序号非法，已丢弃");
}

static void handle_line(char *line)
{
    s_stats.rx_lines++;

    static const char ready[] = "EVENT:AI_READY,";
    if (strncmp(line, ready, sizeof(ready) - 1) == 0) {
        const char *id = line + sizeof(ready) - 1;
        uint32_t value;
        if (*id != '0' && decimal(id, strlen(id), &value) && value) {
            post_event(AUDIO_EVT_AI_READY, id);
        } else {
            s_stats.errors++;
            ESP_LOGW(TAG, "AI_READY 启动序号非法");
        }
        return;
    }
    if (strncmp(line, "CTRL:", 5) == 0) {
        post_control(line + 5);
        return;
    }
    size_t len = trim_line(line);
    if (len == 0) {
        return;
    }
    if (line[0] == '#') {
        ESP_LOGI(TAG, "RX 注释行（忽略）: %s", line);
        return;
    }

    char seq[32];

    if (strncmp(line, "REQ:S3,", 7) == 0) {
        if (parse_seq_token(line + 7, seq, sizeof(seq))) {
            post_event(AUDIO_EVT_REQ_S3, seq);
        } else {
            s_stats.errors++;
            ESP_LOGE(TAG, "REQ 序号非法: %s", line);
        }
    } else if (strncmp(line, "RELEASE:S3,", 11) == 0) {
        if (parse_seq_token(line + 11, seq, sizeof(seq))) {
            post_event(AUDIO_EVT_RELEASE_S3, seq);
        } else {
            s_stats.errors++;
            ESP_LOGE(TAG, "RELEASE 序号非法: %s", line);
        }
    } else if (strncmp(line, "READY:S3,", 9) == 0) {
        if (parse_seq_token(line + 9, seq, sizeof(seq))) {
            post_event(AUDIO_EVT_READY, seq);
        } else {
            s_stats.errors++;
            ESP_LOGE(TAG, "READY 序号非法: %s", line);
        }
    } else if (strncmp(line, "ACTIVE:S3,", 10) == 0) {
        if (parse_seq_token(line + 10, seq, sizeof(seq))) {
            post_event(AUDIO_EVT_ACTIVE, seq);
        } else {
            s_stats.errors++;
            ESP_LOGE(TAG, "ACTIVE 序号非法: %s", line);
        }
    } else if (strncmp(line, "STOPPED:S3,", 11) == 0) {
        if (parse_seq_token(line + 11, seq, sizeof(seq))) {
            post_event(AUDIO_EVT_STOPPED, seq);
        } else {
            s_stats.errors++;
            ESP_LOGE(TAG, "STOPPED 序号非法: %s", line);
        }
    } else if (strncmp(line, "ACK_OWNER:WROOM,", 16) == 0) {
        if (parse_seq_token(line + 16, seq, sizeof(seq))) {
            post_event(AUDIO_EVT_ACK_WROOM, seq);
        } else {
            s_stats.errors++;
            ESP_LOGE(TAG, "ACK_OWNER:WROOM 序号非法: %s", line);
        }
    } else if (strncmp(line, "ACK_OWNER:S3,", 13) == 0) {
        if (parse_seq_token(line + 13, seq, sizeof(seq))) {
            post_event(AUDIO_EVT_ACK_S3, seq);
        } else {
            s_stats.errors++;
            ESP_LOGE(TAG, "ACK_OWNER:S3 序号非法: %s", line);
        }
    } else if (strncmp(line, "ACK_OWNER:", 10) == 0) {
        s_stats.errors++;
        ESP_LOGE(TAG, "ACK_OWNER 音源字段非法（只接受 WROOM / S3）: %s", line);
    } else {
        s_stats.errors++;
        ESP_LOGW(TAG, "未知协议行（已忽略）: %s", line);
    }
}

/* -------------------------------------------------------------------------
 * 接收任务
 * ---------------------------------------------------------------------- */
static void rx_task(void *arg)
{
    (void)arg;

    uint8_t buf[64];
    char line[S3_LINK_LINE_MAX];
    size_t len = 0;
    bool overflow = false;

    ESP_LOGI(TAG, "UART%d 接收任务启动（TX=GPIO%d RX=GPIO%d %d 8N1）",
             (int)S3_LINK_UART, (int)S3_LINK_TX_GPIO, (int)S3_LINK_RX_GPIO, S3_LINK_BAUD);

    for (;;) {
        int n = uart_read_bytes(S3_LINK_UART, buf, sizeof(buf), pdMS_TO_TICKS(20));
        retry_pending_req();
        if (n <= 0) {
            continue;
        }

        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];

            if (c == '\n') {
                if (overflow) {
                    s_stats.errors++;
                    ESP_LOGE(TAG, "协议行含非法字节或超过 %d 字节，已丢弃", S3_LINK_LINE_MAX - 1);
                } else if (len > 0) {
                    if (line[len - 1] == '\r') --len;
                    line[len] = '\0';
                    if (len) {
                        ESP_LOGI(TAG, "RX <- S3: %s", line);
                        handle_line(line);
                    }
                }
                len = 0;
                overflow = false;
            } else if ((c != '\r' && ((unsigned char)c < 32 || (unsigned char)c > 126)) ||
                       (len && line[len - 1] == '\r')) {
                overflow = true;
            } else if (len < sizeof(line) - 1) {
                line[len++] = c;
            } else {
                overflow = true;
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * 对外接口
 * ---------------------------------------------------------------------- */
void s3_link_init(QueueHandle_t evt_queue)
{
    s_evt_queue = evt_queue;
    s_busy = xQueueCreate(2, sizeof(audio_evt_t));
    configASSERT(s_busy != NULL);
    s_tx_lock = xSemaphoreCreateMutex();
    configASSERT(s_tx_lock != NULL);

    const uart_config_t cfg = {
        .baud_rate = S3_LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(S3_LINK_UART, S3_LINK_RX_BUF, S3_LINK_TX_BUF, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(S3_LINK_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(S3_LINK_UART,
                                 S3_LINK_TX_GPIO, S3_LINK_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    BaseType_t ok = xTaskCreate(rx_task, "s3_rx", 4096, NULL, 6, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建 UART 接收任务失败");
        abort();
    }

    ESP_LOGI(TAG, "UART1 协议链路就绪: TX=GPIO%d -> S3 GPIO10, RX=GPIO%d <- S3 GPIO9, %d 8N1",
             (int)S3_LINK_TX_GPIO, (int)S3_LINK_RX_GPIO, S3_LINK_BAUD);
}

bool s3_link_send(const char *fmt, ...)
{
    char body[S3_LINK_LINE_MAX];
    char frame[S3_LINK_LINE_MAX + 1];

    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(body, sizeof(body), fmt, ap);
    va_end(ap);

    if (n <= 0 || n >= (int)sizeof(body)) {
        s_stats.errors++;
        ESP_LOGE(TAG, "发送内容过长或格式错误 (n=%d)", n);
        return false;
    }

    memcpy(frame, body, (size_t)n);
    frame[n] = '\n';
    size_t frame_len = (size_t)n + 1;

    if (xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        s_stats.errors++;
        ESP_LOGE(TAG, "发送锁超时: %s", body);
        return false;
    }

    int written = uart_write_bytes(S3_LINK_UART, frame, frame_len);
    xSemaphoreGive(s_tx_lock);

    if (written != (int)frame_len) {
        s_stats.errors++;
        ESP_LOGE(TAG, "UART 写入不完整: %d/%u", written, (unsigned)frame_len);
        return false;
    }

    s_stats.tx_lines++;
    if (strncmp(body, "GAIN:", 5)) ESP_LOGI(TAG, "TX -> S3: %s", body);
    return true;
}

void s3_link_get_stats(s3_link_stats_t *out)
{
    if (out != NULL) {
        *out = s_stats;
    }
}
