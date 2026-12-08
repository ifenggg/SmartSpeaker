/**
 * @file mux.c
 * @brief SN74LVC157A 控制实现。
 *
 * 安全原则（需求第 4 节）：
 *   1. 任何切换都先 mux_enable(false)，让 PCM5102 的 BCK/LRCK/DIN 进入高阻，
 *      绝不允许两颗 MCU 的 I2S 同时接到 PCM5102；
 *   2. 改 MUX_CON 后，只有确认新音源真的在输出（WROOM 已 arm / S3 已 ACTIVE），
 *      调用者才会 mux_enable(true)；
 *   3. 每次状态变化都打日志（GPIO18/19 的实际电平 + 语义）。
 */
#include "mux.h"

#include "driver/gpio.h"
#include "esp_log.h"

#include "hw_test_config.h"

static const char *TAG = "mux";

static bool s_enabled = false;
static bool s_s3_selected = false;

const char *mux_selected_name(void)
{
    return s_s3_selected ? "S3" : "WROOM";
}

const char *mux_oe_name(void)
{
    return s_enabled ? "ENABLED" : "DISABLED";
}

bool mux_is_enabled(void)
{
    return s_enabled;
}

bool mux_is_s3_selected(void)
{
    return s_s3_selected;
}

void mux_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << MUX_CON_GPIO) | (1ULL << MUX_OE_N_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    /* 关键：先把输出寄存器写成安全值（CON=0 选 WROOM，OE=1 禁用），
     * 再切到输出模式。否则 gpio_config() 生效的那一瞬间可能是 0/0，
     * 即"选中 WROOM 且使能"，而此时 WROOM I2S 还没启动。 */
    gpio_set_level(MUX_CON_GPIO, MUX_CON_WROOM);
    gpio_set_level(MUX_OE_N_GPIO, MUX_OE_DISABLE);
    ESP_ERROR_CHECK(gpio_config(&io));

    s_enabled = false;
    s_s3_selected = false;

    ESP_LOGI(TAG, "SN74LVC157A 初始化: CON=GPIO%d=%d(选 WROOM) OE_N=GPIO%d=%d(禁用) -> 输出高阻",
             (int)MUX_CON_GPIO, MUX_CON_WROOM, (int)MUX_OE_N_GPIO, MUX_OE_DISABLE);
}

void mux_select_wroom(void)
{
    if (!s_s3_selected) {
        return;
    }
    /* 只在 MUX 禁用时切换 CON，避免切换瞬间把 S3 的时钟/数据打到 PCM5102 上 */
    if (s_enabled) {
        ESP_LOGW(TAG, "在 MUX 使能状态下要求切换 CON，先强制禁用");
        mux_enable(false);
    }
    gpio_set_level(MUX_CON_GPIO, MUX_CON_WROOM);
    s_s3_selected = false;
    ESP_LOGI(TAG, "MUX_CON=0 -> 选 WROOM（GPIO18=%d）", MUX_CON_WROOM);
}

void mux_select_s3(void)
{
    if (s_s3_selected) {
        return;
    }
    if (s_enabled) {
        ESP_LOGW(TAG, "在 MUX 使能状态下要求切换 CON，先强制禁用");
        mux_enable(false);
    }
    gpio_set_level(MUX_CON_GPIO, MUX_CON_S3);
    s_s3_selected = true;
    ESP_LOGI(TAG, "MUX_CON=1 -> 选 S3（GPIO18=%d）", MUX_CON_S3);
}

void mux_enable(bool enable)
{
    if (enable == s_enabled) {
        return;
    }
    s_enabled = enable;
    gpio_set_level(MUX_OE_N_GPIO, enable ? MUX_OE_ENABLE : MUX_OE_DISABLE);
    ESP_LOGI(TAG, "MUX_OE_N=%d -> %s（当前选 %s，GPIO19=%d）",
             enable ? MUX_OE_ENABLE : MUX_OE_DISABLE,
             enable ? "使能输出" : "禁用/高阻",
             mux_selected_name(),
             enable ? MUX_OE_ENABLE : MUX_OE_DISABLE);
}
