/**
 * @file adc.c
 * @brief 3S 电池电压采样：ADC1_CH0(GPIO36) -> 校准 mV -> 分压还原 -> 电压/估算百分比。
 *
 * 方法（ESP-IDF v5.5.2 的 ADC oneshot + calibration API）：
 *   1. adc_oneshot_new_unit / adc_oneshot_config_channel：12 dB 衰减；
 *   2. adc_cali_create_scheme_line_fitting：ESP32 只支持 line fitting，
 *      没有 curve fitting（那是 S2/S3/C3 才有的方案）；eFuse 未烧录时退回近似换算并告警；
 *   3. 每次测量连续读 32 个原始值，排序取中值（抗单次毛刺），再进 8 点滑动平均；
 *   4. adc_cali_raw_to_voltage 得到 ADC 引脚电压（分压节点），
 *      battery_mv = node_mv × (150k+33k)/33k；
 *   5. 百分比只是 9.0 V~12.6 V 的线性估算，日志里明确写"未按电池曲线标定"。
 *
 * 注意：GPIO36 是 ESP32 的只输入引脚（SENSOR_VP），没有内部上下拉，接 ADC 没问题。
 */
#include "adc.h"

#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_log.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "board_config.h"
#include "ui.h"

static const char *TAG = "battery";

static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t         s_cali = NULL;
static bool                      s_calibrated = false;

static SemaphoreHandle_t         s_lock = NULL;
static battery_sample_t          s_latest;
static bool                      s_have_latest = false;

static float s_filter_buf[BAT_ADC_FILTER_WINDOW];
static int   s_filter_count = 0;
static int   s_filter_pos = 0;

/* -------------------------------------------------------------------------
 * 校准
 * ---------------------------------------------------------------------- */
static bool battery_calibration_init(void)
{
#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cfg = {
        .unit_id = BAT_ADC_UNIT,
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
#if CONFIG_IDF_TARGET_ESP32
        /* 仅 ESP32 有此字段：eFuse 里没有 VREF/两点校准值时，驱动用这个默认基准。
         * 1100 mV 是 ESP32 数据手册的典型 Vref；若校准失败仍会走下面的近似换算。 */
        .default_vref = 1100,
#endif
    };
    esp_err_t err = adc_cali_create_scheme_line_fitting(&cfg, &s_cali);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ADC 校准方案: line fitting");
        return true;
    }
    ESP_LOGW(TAG, "line fitting 校准不可用 (0x%x)，改用 3.1 V 满量程近似换算", err);
#else
    ESP_LOGW(TAG, "当前芯片不支持 line fitting 校准，改用近似换算");
#endif
    s_cali = NULL;
    return false;
}

static int raw_to_mv(int raw)
{
    if (s_calibrated && s_cali != NULL) {
        int mv = 0;
        if (adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) {
            return mv;
        }
    }
    /* 近似：12 dB 衰减满量程约 3100 mV / 4095 LSB。
     * 该值只用于"校准不可用"时的兜底，误差可能 ±100 mV 以上。 */
    return (int)((int64_t)raw * 3100 / 4095);
}

/* -------------------------------------------------------------------------
 * 采样
 * ---------------------------------------------------------------------- */
static int cmp_int(const void *a, const void *b)
{
    int va = *(const int *)a;
    int vb = *(const int *)b;
    return (va > vb) - (va < vb);
}

static esp_err_t read_raw_block(int *raw_min, int *raw_max, int *raw_median)
{
    int buf[BAT_ADC_MEDIAN_SAMPLES];

    for (int i = 0; i < BAT_ADC_MEDIAN_SAMPLES; i++) {
        esp_err_t err = adc_oneshot_read(s_adc, BAT_ADC_CHANNEL, &buf[i]);
        if (err != ESP_OK) {
            return err;
        }
    }

    int mn = buf[0];
    int mx = buf[0];
    for (int i = 1; i < BAT_ADC_MEDIAN_SAMPLES; i++) {
        if (buf[i] < mn) mn = buf[i];
        if (buf[i] > mx) mx = buf[i];
    }

    qsort(buf, BAT_ADC_MEDIAN_SAMPLES, sizeof(buf[0]), cmp_int);
    /* 偶数个样本取中间两个的平均，避免固定偏向一侧 */
    int median = (buf[BAT_ADC_MEDIAN_SAMPLES / 2 - 1] + buf[BAT_ADC_MEDIAN_SAMPLES / 2] + 1) / 2;

    *raw_min = mn;
    *raw_max = mx;
    *raw_median = median;
    return ESP_OK;
}

static float filter_push(float value)
{
    s_filter_buf[s_filter_pos] = value;
    s_filter_pos = (s_filter_pos + 1) % BAT_ADC_FILTER_WINDOW;
    if (s_filter_count < BAT_ADC_FILTER_WINDOW) {
        s_filter_count++;
    }

    float sum = 0.0f;
    for (int i = 0; i < s_filter_count; i++) {
        sum += s_filter_buf[i];
    }
    return sum / (float)s_filter_count;
}

static uint8_t estimate_percent(int battery_mv)
{
    if (battery_mv <= BAT_3S_EMPTY_MV) {
        return 0;
    }
    if (battery_mv >= BAT_3S_FULL_MV) {
        return 100;
    }
    return (uint8_t)(((battery_mv - BAT_3S_EMPTY_MV) * 100) / (BAT_3S_FULL_MV - BAT_3S_EMPTY_MV));
}

static bool battery_measure_once(bool report, bool first)
{
    int raw_min = 0, raw_max = 0, raw_median = 0;
    esp_err_t err = read_raw_block(&raw_min, &raw_max, &raw_median);
    if (err != ESP_OK) {
        if (report) {
            ESP_LOGE(TAG, "ADC 读取失败: %s", esp_err_to_name(err));
        }
        return false;
    }

    int filtered_raw = (int)(filter_push((float)raw_median) + 0.5f);
    int node_mv = raw_to_mv(filtered_raw);
    int battery_mv = (int)((float)node_mv * BAT_DIV_RATIO + 0.5f);
    uint8_t percent = estimate_percent(battery_mv);

    battery_sample_t sample = {
        .raw_min = raw_min,
        .raw_max = raw_max,
        .raw_median = raw_median,
        .filtered_raw = filtered_raw,
        .node_mv = node_mv,
        .battery_mv = battery_mv,
        .percent_est = percent,
        .calibrated = s_calibrated,
    };

    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_latest = sample;
        s_have_latest = true;
        xSemaphoreGive(s_lock);
    }

    ui_set_battery(percent);
    if (!report && !first) {
        return true;
    }
    ESP_LOGI(TAG, "电池=%dmV (%.3fV) 估算=%u%% GPIO%d=%dmV raw=%d %s",
             battery_mv, battery_mv / 1000.0f, (unsigned)percent,
             (int)BAT_ADC_GPIO, node_mv, filtered_raw, s_calibrated ? "线性校准" : "近似换算");

    if (node_mv > 2900) {
        ESP_LOGW(TAG, "分压节点 %d mV 接近 12 dB 衰减量程上限(约 3.1 V)，满电附近可能削顶", node_mv);
    }
    if (battery_mv <= BAT_3S_CRITICAL_MV) {
        ESP_LOGW(TAG, "电池严重低电: %d mV（3S 约 %.2f V/节），请立即充电", battery_mv, battery_mv / 3000.0f);
    } else if (battery_mv <= BAT_3S_LOW_WARN_MV) {
        ESP_LOGW(TAG, "电池低电: %d mV（3S 约 %.2f V/节）", battery_mv, battery_mv / 3000.0f);
    }
    return true;
}

static void battery_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(BAT_ADC_FIRST_DELAY_MS));

    const TickType_t interval = pdMS_TO_TICKS(60000);
    TickType_t last_log = xTaskGetTickCount() - interval;
    bool have_sample = false;
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        bool due = (TickType_t)(now - last_log) >= interval;
        bool ok = battery_measure_once(due, !have_sample);
        if (due || (ok && !have_sample)) {
            last_log = now;
        }
        have_sample |= ok;
        vTaskDelay(pdMS_TO_TICKS(BAT_ADC_PERIOD_MS));
    }
}

/* -------------------------------------------------------------------------
 * 对外接口
 * ---------------------------------------------------------------------- */
void battery_adc_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock != NULL);

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = BAT_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, BAT_ADC_CHANNEL, &chan_cfg));

    s_calibrated = battery_calibration_init();

    /* 理论值：满电 12.6 V -> 节点 2.272 V；分压比 183/33 = 5.5455 */
    ESP_LOGI(TAG, "3S 电池采样初始化: GPIO%d / ADC1_CH0 / 12dB / 分压 %.0fk:%.0fk (比值 %.4f)",
             (int)BAT_ADC_GPIO, BAT_DIV_UPPER_OHM / 1000.0f, BAT_DIV_LOWER_OHM / 1000.0f,
             (double)BAT_DIV_RATIO);
    ESP_LOGI(TAG, "理论换算: 12.6 V 电池 -> 节点 %.0f mV；9.0 V 电池 -> 节点 %.0f mV",
             12600.0f / BAT_DIV_RATIO, 9000.0f / BAT_DIV_RATIO);

    BaseType_t ok = xTaskCreate(battery_task, "battery", 3584, NULL, 2, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建 battery 任务失败");
    }
}

bool battery_adc_get_latest(battery_sample_t *out)
{
    if (out == NULL || s_lock == NULL) {
        return false;
    }
    bool have = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (s_have_latest) {
            *out = s_latest;
            have = true;
        }
        xSemaphoreGive(s_lock);
    }
    return have;
}
