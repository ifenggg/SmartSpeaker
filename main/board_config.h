/**
 * @file board_config.h
 * @brief 新版双主控 PCB（WROOM 侧）的生产配置。
 *
 * 引脚统一来自 main/board_pins.h：
 *   ORIG   = 2026-12-06 新版 PCB 设计值（默认）
 *   REWORK = 画反板临时救险值（只换 IO，不换逻辑）
 *
 * 说明：
 *   - 新版 PCB 没有 SD 卡，原 SD 引脚已用于 MUX；SD 命令在 ui.c 中禁用。
 *   - 整机休眠本轮暂不启用（power.c 保留，不调用 power_init()）。
 *   - GPIO32 为 Home 键，目前只实现“从 S3 收回音源”这一个功能，
 *     其它 Home 功能后续再补。
 */
#pragma once

#include "sdkconfig.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"

/* =====================================================================
 * 1. Home 键（WROOM 侧，低有效，内部上拉）
 * ---------------------------------------------------------------------
 * 按键一端接 GPIO32、另一端接 GND，无外部上拉/电容。
 * 本轮只用于“S3 占用时切回 WROOM”，Home 键的其它功能后续开发。
 * ===================================================================== */
#define HOME_KEY_GPIO               BOARD_KEY_GPIO
#define HOME_KEY_ACTIVE_LEVEL       0
#define HOME_KEY_PULL_UP            1
#define HOME_KEY_DEBOUNCE_MS        30
#define HOME_KEY_POLL_MS            10

/* =====================================================================
 * 2. SN74LVC157A I2S 选择器
 * ---------------------------------------------------------------------
 *   MUX_CON  = 0 -> A 通道 = WROOM I2S
 *   MUX_CON  = 1 -> B 通道 = S3 I2S
 *   MUX_OE_N = 0 -> 输出使能
 *   MUX_OE_N = 1 -> 输出高阻
 * WROOM 是唯一控制者；任何切换都先禁用 MUX，再改 CON。
 * ===================================================================== */
#define MUX_CON_GPIO                BOARD_MUX_CON_GPIO
#define MUX_OE_N_GPIO               BOARD_MUX_OE_N_GPIO

#define MUX_CON_WROOM               0
#define MUX_CON_S3                  1
#define MUX_OE_ENABLE               0
#define MUX_OE_DISABLE              1

/* =====================================================================
 * 3. WROOM <-> S3 UART1 文本协议
 * ---------------------------------------------------------------------
 *   115200 8N1，'\n' 结尾；UART0 是日志/下载口，UART2 是串口屏。
 *   协议命令字与 AI_xiaozhi_esp32-s3 的 S3AudioLink 保持一致。
 * ===================================================================== */
#define S3_LINK_UART                UART_NUM_1
#define S3_LINK_TX_GPIO             BOARD_UART1_TX_GPIO
#define S3_LINK_RX_GPIO             BOARD_UART1_RX_GPIO
#define S3_LINK_BAUD                115200
#define S3_LINK_RX_BUF              2048
#define S3_LINK_TX_BUF              2048
#define S3_LINK_LINE_MAX            160

/* 第三阶段 S3 读取实际音量。旧固件可在编译时定义为 0。 */
#ifndef S3_CTRL_VOLUME_ACK
#define S3_CTRL_VOLUME_ACK          1
#endif
/* 覆盖 S3 的 450/1250 ms 补发，按首次 REQ 到达时刻计算，不滑动续期。 */
#define S3_REQ_DUPLICATE_MS         1500

/* 协议超时（ms）。S3 是请求方，WROOM 负责在超时内完成切换。 */
#define PROTO_STOP_TIMEOUT_MS       1000
#define PROTO_READY_TIMEOUT_MS      1000
#define PROTO_ACTIVE_TIMEOUT_MS     2000
#define PROTO_OWNER_TIMEOUT_MS      1500
#define PROTO_RETRY_INTERVAL_MS     400
#define PROTO_MAX_RETRIES           2
#define PROTO_FAIL_STOP_WAIT_MS     600

/* 上电首次 OWNER:WROOM 的 ACK 等待窗口：S3 刚上电时 UART 可能还没完全就绪。 */
#define PROTO_BOOT_OWNER_TIMEOUT_MS 5000
#define PROTO_BOOT_MAX_RETRIES      10

/* =====================================================================
 * 4. 电池 ADC（驱动先保留，串口屏电量显示后续再接）
 * ---------------------------------------------------------------------
 * 3S 18650：标称 11.1 V，满电 12.6 V，空电按 9.0 V 估算。
 * 分压：上臂 150k、下臂 33k；BAT_ADC = GPIO36 / ADC1_CH0。
 * ===================================================================== */
#define BAT_ADC_UNIT                ADC_UNIT_1
#define BAT_ADC_CHANNEL             ADC_CHANNEL_0
#define BAT_ADC_GPIO                BOARD_BAT_ADC_GPIO
#define BAT_ADC_ATTEN               ADC_ATTEN_DB_12
#define BAT_ADC_BITWIDTH            ADC_BITWIDTH_DEFAULT

#define BAT_DIV_UPPER_OHM           150000
#define BAT_DIV_LOWER_OHM           33000
#define BAT_DIV_SERIES_OHM          1000
#define BAT_DIV_RATIO               ((float)(BAT_DIV_UPPER_OHM + BAT_DIV_LOWER_OHM) / (float)BAT_DIV_LOWER_OHM)

#define BAT_3S_EMPTY_MV             9000
#define BAT_3S_FULL_MV              12600
#define BAT_3S_LOW_WARN_MV          10500
#define BAT_3S_CRITICAL_MV          9600

#define BAT_ADC_MEDIAN_SAMPLES      32
#define BAT_ADC_FILTER_WINDOW       8
#define BAT_ADC_PERIOD_MS           1000
#define BAT_ADC_FIRST_DELAY_MS      500

/* =====================================================================
 * 5. 周期状态日志
 * ===================================================================== */
#define AUDIO_STATUS_LOG_PERIOD_MS  10000
