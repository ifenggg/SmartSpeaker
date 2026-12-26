/* 手表 BLE 数据接收、缓存、持久化与页面刷新。 */
#include "health.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "uart.h"           /* uart_send_text */
#include "ui.h"             /* ui_get_page */
#include "power.h"          /* 整机休眠：手表 BLE 数据回传算活动 */
#include "ble_client.h"     /* ble_client_get_state / ble_client_send / ble_client_set_rx_cb */
#include "sleep_policy.h"
#include "audio_source.h"

static const char *TAG = "HEALTH";

/* =====================================================================
 * 整机休眠口径：手表回传怎么算"活动"（对应 power.h 的活动源②）
 * ---------------------------------------------------------------------
 *   1 = 完整手表帧都算（含 SLEEP，排除 PING 回显）—— **当前采用**；
 *   0 = 只有真正的传感器数据帧（$DATA，带 T=/HR=/STEP= 等字段）才算。
 *
 * 为什么留这个开关：按 health.h 的协议说明，只要 BLE 连接着，手表**随时**会推 SLEEP。
 * 若实测发现"手表每 1 分钟推一次 SLEEP，整机永远不休眠"，把这里改成 0 即可
 * （SLEEP 帧仍照常驱动音量/灯带减弱逻辑，只是不再给整机休眠倒计时续命）。
 * ===================================================================== */
#define HEALTH_ACTIVITY_ANY_NOTIFY   1

/* ============================ 数据帧常量 ============================ */
#define HEALTH_FRAME_HEAD   "$DATA,"        /* 传感器数据帧头 */
#define HEALTH_FRAME_REQ    "$GET,DATA\r\n" /* 请求一次传感器数据 */
#define HEALTH_FRAME_END    "$END\r\n"      /* 停止传感器上报 */

#define HEALTH_LINE_MAX     192             /* 单帧最大长度 */

/* ============================ 数值存储 ============================ */
/* 上屏值：0 表示无效（协议约定 0 为无效值） */
static struct {
    bool has_data;      /* 是否至少收到过一帧传感器数据（决定"什么都不发"还是发 "-"） */
    int  hr;            /* 心率 30~200 次/分 */
    int  spo2;          /* 血氧 1~100 % */
    int  step;          /* 步数 1~65535 步 */
    int  st_deci;       /* 睡眠时长，单位 0.1 小时（保留 1 位小数） */
} s_store;

/* ============================ 内部状态 ============================ */
static char   s_line[HEALTH_LINE_MAX];      /* 行重组缓冲 */
static size_t s_line_len;

static bool   s_new_frame;          /* 有新帧待刷新屏幕 */
static bool   s_nvs_dirty;          /* 有变更待落盘 */
static uint32_t s_nvs_last_ms;      /* 上次落盘时刻（0=还没写过，允许立即写） */
static bool   s_stop_pending;       /* $END 没发出去（链路不在），连上后补发 */

static uint8_t s_ble_state_prev = 0xFF;

static void health_task(void *arg);

/** 把一个浮点睡眠时长（小时）转成 0.1 小时整数，超范围视为无效 */
static int st_to_deci(float hours)
{
    if (!isfinite(hours) || hours <= 0.0f || hours > 24.0f) {
        return 0;
    }
    int deci = (int)(hours * 10.0f + 0.5f);
    return (deci > 0 && deci <= 240) ? deci : 0;
}

/** 数值范围判定（协议：0 一律视为无效） */
static int clamp_range(int v, int lo, int hi)
{
    if (v < lo || v > hi) {
        return 0;       /* 超范围按无效处理 */
    }
    return v;
}

/* ============================ NVS ============================ */
// 旧缓存可能包含模拟数据，保留旧命名空间但不将其当作实测值显示。
#define HEALTH_NVS_NS   "health_real"

static void health_nvs_load(void)
{
    nvs_handle_t h;

    if (nvs_open(HEALTH_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "NVS 中还没有健康数据（首次上电）");
        return;
    }

    uint8_t has = 0;
    int32_t v = 0;

    if (nvs_get_u8(h, "has", &has) == ESP_OK && has) {
        if (nvs_get_i32(h, "hr",   &v) == ESP_OK) s_store.hr = v;
        if (nvs_get_i32(h, "spo2", &v) == ESP_OK) s_store.spo2 = v;
        if (nvs_get_i32(h, "step", &v) == ESP_OK) s_store.step = v;
        if (nvs_get_i32(h, "st",   &v) == ESP_OK) s_store.st_deci = v;
        s_store.has_data = true;
        ESP_LOGI(TAG, "NVS 载入: 心率=%d 血氧=%d 步数=%d 睡眠=%.1f 小时",
                 s_store.hr, s_store.spo2, s_store.step, s_store.st_deci / 10.0f);
    } else {
        ESP_LOGI(TAG, "NVS 标记为空（尚未收到过数据）");
    }
    nvs_close(h);
}

static void health_nvs_flush_if_due(void)
{
    if (!s_nvs_dirty) {
        return;
    }

    uint32_t now = (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount());
    if (s_nvs_last_ms != 0 && (now - s_nvs_last_ms) < HEALTH_NVS_MIN_INTERVAL_MS) {
        return;     /* 节流：两次落盘间隔不小于 HEALTH_NVS_MIN_INTERVAL_MS */
    }

    nvs_handle_t h;
    esp_err_t err = nvs_open(HEALTH_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS 打开失败: %s", esp_err_to_name(err));
        return;
    }

    bool ok = true;
    ok = ok && (nvs_set_u8 (h, "has",  s_store.has_data ? 1 : 0) == ESP_OK);
    ok = ok && (nvs_set_i32(h, "hr",   s_store.hr)      == ESP_OK);
    ok = ok && (nvs_set_i32(h, "spo2", s_store.spo2)    == ESP_OK);
    ok = ok && (nvs_set_i32(h, "step", s_store.step)    == ESP_OK);
    ok = ok && (nvs_set_i32(h, "st",   s_store.st_deci) == ESP_OK);
    if (ok) {
        ok = (nvs_commit(h) == ESP_OK);
    }
    nvs_close(h);

    if (ok) {
        s_nvs_dirty = false;
        s_nvs_last_ms = now;
        ESP_LOGI(TAG, "NVS 已保存: 心率=%d 血氧=%d 步数=%d 睡眠=%.1f 小时",
                 s_store.hr, s_store.spo2, s_store.step, s_store.st_deci / 10.0f);
    } else {
        ESP_LOGW(TAG, "NVS 写入失败，下次节拍重试");
    }
}

static watch_history_t s_history; // 仅由 BLE 接收回调访问

static void sleep_reply(const char *args, bool ok)
{
    char reply[32];
    int n = snprintf(reply, sizeof(reply), "$%s,SLEEP,%s\r\n", ok ? "ACK" : "ERR", args);
    if (n < 0 || n >= (int)sizeof(reply)) return;
    int rc = ble_client_send((uint8_t *)reply, (uint16_t)n);
    if (rc) ESP_LOGW(TAG, "SLEEP 回执发送失败 args=%s rc=%d", args, rc);
}

static void health_handle_line(char *line)
{
    int cmd = watch_command(line);
    if (cmd != WATCH_NONE) {
        audio_source_watch_event(cmd, 0);
        return;
    }
    if (!strncmp(line, "$SLEEP,", 7)) {
        uint16_t seq;
        const char *args = line + 7;
        if (!watch_numbered(line, &cmd, &seq)) {
            // 只回显可辨认的数值字段，避免回显任意串口文本。
            const char *comma = strchr(args, ',');
            if (comma && comma > args && comma[1] && comma - args <= 2 &&
                strlen(comma + 1) <= 5 && strspn(args, "0123456789") == (size_t)(comma - args) &&
                strspn(comma + 1, "0123456789") == strlen(comma + 1))
                sleep_reply(args, false);
            ESP_LOGW(TAG, "非法 SLEEP 帧 %.24s", line);
            return;
        }
        bool duplicate = watch_seen(&s_history, cmd, seq);
        bool ok = duplicate || audio_source_watch_event(cmd, seq);
        if (ok && !duplicate) watch_remember(&s_history, cmd, seq);
        sleep_reply(args, ok);
        ESP_LOGI(TAG, "SLEEP=%d seq=%u duplicate=%d %s", cmd, (unsigned)seq,
                 duplicate, ok ? "ACK" : "ERR");
        return;
    }
    if (strncmp(line, HEALTH_FRAME_HEAD, sizeof(HEALTH_FRAME_HEAD) - 1)) return;

    bool seen = false;
    char *save = NULL;
    for (char *tok = strtok_r(line + sizeof(HEALTH_FRAME_HEAD) - 1, ",", &save);
         tok; tok = strtok_r(NULL, ",", &save)) {
        char *val = strchr(tok, '=');
        if (!val) continue;
        *val++ = 0;
        int *field;
        int value;
        if (!strcmp(tok, "HR")) {
            field = &s_store.hr;
            value = clamp_range(atoi(val), 30, 200);
        } else if (!strcmp(tok, "SPO2")) {
            field = &s_store.spo2;
            value = clamp_range(atoi(val), 1, 100);
        } else if (!strcmp(tok, "STEP")) {
            field = &s_store.step;
            value = clamp_range(atoi(val), 0, 65535);
        } else if (!strcmp(tok, "ST")) {
            field = &s_store.st_deci;
            value = st_to_deci(strtof(val, NULL));
        } else {
            continue; // 即使旧 DATA 带 SLEEP 字段也不执行
        }
        seen = true;
        if (*field != value) {
            *field = value;
            s_nvs_dirty = true;
        }
    }
    if (!seen) return;
    if (!s_store.has_data) s_nvs_dirty = true;
    s_store.has_data = true;
    s_new_frame = true;
    if (!HEALTH_ACTIVITY_ANY_NOTIFY) power_note_activity(POWER_SRC_WATCH);
}

void health_on_ble_frame(uint8_t *data, uint16_t len)
{
    static bool discard;
    static uint32_t rx_session;
    uint32_t session = ble_client_notify_session();
    if (rx_session != session) {
        // 不跨连接拼半帧。指令去重记录独立保留。
        s_line_len = 0;
        discard = false;
        watch_reconnect(&s_history);
        rx_session = session;
    }
    for (uint16_t i = 0; i < len; i++) {
        char c = (char)data[i];

        if (discard) {
            if (c == '\n') discard = false;
            continue;
        }
        if (c == '\r') {
            continue;               /* 帧尾的 \r 丢弃，用 \n 收尾 */
        }
        if (c == '\n') {
            if (s_line_len > 0) {
                s_line[s_line_len] = '\0';
                if (!ble_client_consume_ping(s_line)) {
                    if (HEALTH_ACTIVITY_ANY_NOTIFY) power_note_activity(POWER_SRC_WATCH);
                    health_handle_line(s_line);
                }
                s_line_len = 0;
            }
            continue;
        }
        if (c && s_line_len < sizeof(s_line) - 1) {
            s_line[s_line_len++] = c;
        } else {
            s_line_len = 0;
            discard = true; // 丢弃至换行，避免把残片误判为睡眠指令
            ESP_LOGW(TAG, "帧过长，已丢弃");
        }
    }
}

/* ============================ 上屏 ============================ */
/** 无效值占位符 */
#define HEALTH_PLACEHOLDER  "-"

void health_ui_push(void)
{
    char v_st[16], v_spo2[16], v_hr[16], v_step[16];

    if (ui_get_page() != UI_PAGE_HEALTH) {
        return;                     /* 只在 health 页推送（控件是页面私有的） */
    }
    if (!s_store.has_data) {
        ESP_LOGD(TAG, "尚未收到过任何数据帧 → 四个控件都不发送");
        return;
    }

    s_new_frame = false;            /* 本次推送已覆盖最新数据 */

    /* t0 ← 睡眠时长（0.1 小时 → "7.5"） */
    if (s_store.st_deci > 0) {
        snprintf(v_st, sizeof(v_st), "%d.%d", s_store.st_deci / 10, s_store.st_deci % 10);
    } else {
        snprintf(v_st, sizeof(v_st), HEALTH_PLACEHOLDER);
    }
    uart_send_text("t0.txt", v_st);

    /* t1 ← 血氧 */
    if (s_store.spo2 > 0) {
        snprintf(v_spo2, sizeof(v_spo2), "%d", s_store.spo2);
    } else {
        snprintf(v_spo2, sizeof(v_spo2), HEALTH_PLACEHOLDER);
    }
    uart_send_text("t1.txt", v_spo2);

    /* t2 ← 心率 */
    if (s_store.hr > 0) {
        snprintf(v_hr, sizeof(v_hr), "%d", s_store.hr);
    } else {
        snprintf(v_hr, sizeof(v_hr), HEALTH_PLACEHOLDER);
    }
    uart_send_text("t2.txt", v_hr);

    /* t3 ← 步数 */
    if (s_store.step > 0) {
        snprintf(v_step, sizeof(v_step), "%d", s_store.step);
    } else {
        snprintf(v_step, sizeof(v_step), HEALTH_PLACEHOLDER);
    }
    uart_send_text("t3.txt", v_step);

    ESP_LOGI(TAG, "health 页已刷新: t0(睡眠)=%s t1(血氧)=%s t2(心率)=%s t3(步数)=%s",
             v_st, v_spo2, v_hr, v_step);
}

/* ============================ 请求 / 停止 ============================ */
void health_request_from_watch(void)
{
    if (ble_client_get_state() != BLE_CLIENT_STATE_CONNECTED) {
        ESP_LOGW(TAG, "手表未连接，跳过数据请求（进页只显示已存数据）");
        return;
    }

    int r = ble_client_send((uint8_t *)HEALTH_FRAME_REQ, (uint16_t)strlen(HEALTH_FRAME_REQ));
    ESP_LOGI(TAG, "向手表请求传感器数据: \"$GET,DATA\" → ret=%d", r);

    if (r == 0) {
        s_stop_pending = false;     /* 新一轮请求开始，之前欠的停止帧作废 */
    }
}

void health_stop_stream(void)
{
    if (ble_client_get_state() != BLE_CLIENT_STATE_CONNECTED) {
        s_stop_pending = true;      /* 链路不在：等连上补发 */
        ESP_LOGW(TAG, "手表未连接，$END 待链路恢复后补发");
        return;
    }

    int r = ble_client_send((uint8_t *)HEALTH_FRAME_END, (uint16_t)strlen(HEALTH_FRAME_END));
    ESP_LOGI(TAG, "通知手表停止传感器上报: \"$END\" → ret=%d", r);

    s_stop_pending = (r != 0);
}

static void health_link_tick(void)
{
    uint8_t st = ble_client_get_state();

    if (st == BLE_CLIENT_STATE_CONNECTED && s_ble_state_prev != BLE_CLIENT_STATE_CONNECTED) {
        ESP_LOGI(TAG, "手表链路已连接（当前页面: %s）", ui_page_name(ui_get_page()));
        if (ui_get_page() == UI_PAGE_HEALTH) {
            health_request_from_watch();    /* 停在 health 页：重新请求 */
        } else if (s_stop_pending) {
            health_stop_stream();           /* 补发欠下的停止帧 */
        }
    } else if (st != BLE_CLIENT_STATE_CONNECTED && s_ble_state_prev == BLE_CLIENT_STATE_CONNECTED) {
        ESP_LOGW(TAG, "手表链路已断开");
    }
    s_ble_state_prev = st;
}

/* ============================ 节拍任务 ============================ */
static void health_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(HEALTH_TICK_MS));

        health_link_tick();             /* 链路状态（补发 $END / 重新请求） */
        health_nvs_flush_if_due();      /* NVS 落盘（节流） */

        if (s_new_frame && ui_get_page() == UI_PAGE_HEALTH) {
            s_new_frame = false;        /* 停在 health 页：收到新帧立即刷新 */
            health_ui_push();
        }
    }
}

/* ============================ 初始化 ============================ */
void health_init(void)
{
    health_nvs_load();

    /* 注册 BLE 接收回调（手表数据从这里进来） */
    ble_client_set_rx_cb(health_on_ble_frame);

    s_ble_state_prev = ble_client_get_state();

    xTaskCreate(health_task, "health_task", 1024 * 4, NULL, 5, NULL);
    //          入口函数   函数名称       栈深      参数  优先级 句柄

    ESP_LOGI(TAG, "健康数据模块就绪（NVS %s，减弱系数 1000‰）",
             s_store.has_data ? "已载入" : "为空");
}
