/**
 * @file hw_test_config.h
 * @brief 新版 PCB（WROOM + S3 双主控）硬件测试固件的集中配置。
 *
 * 本文件只被 CONFIG_WROOM_HW_TEST=y 的测试模式使用（见 main/main.c 的预编译分支），
 * 原版蓝牙音箱固件不引用这里的任何宏，因此修改本文件不会影响原版功能。
 *
 * 依据：
 *   1. 用户给的《ESP32-WROOM-32E 新版 PCB 硬件测试固件》需求（2026-12-06）；
 *   2. 现有工程 main/amp.h（SHDN=GPIO2、MUTE=GPIO15）与 main/Kconfig.projbuild
 *      （I2S LRCK=27 / BCK=26 / DATA=25）—— 两者与新表一致，直接复用；
 *   3. S3 侧已完成固件 AI_xiaozhi_esp32-s3/main/app_config.h 与
 *      AI_xiaozhi_esp32-s3/docs/wroom_protocol.md（只读参考，未修改）。
 *
 * 未核对项（新版 PCB 没有可读的原理图）：
 *   - GPIO32 按键：用户 2026-12-06 确认"IO 直连按键、按键接地、无任何电容电阻"，
 *     因此是**低有效**，且必须依赖 ESP32 内部上拉（本工程已使能）。
 *   - 旧工程 main/sd.c 把 18/19 当 SD 卡 SPI；用户确认新板没有 SD 卡。
 *
 * 板型（2026-12-08 新增）：
 *   本文件不再写死 UART1 / MUX / 按键 / 电池 ADC 的 GPIO，而是统一取自
 *   main/board_pins.h：
 *     ORIG   = 2026-12-06 新版 PCB 设计值（改板重做后使用）
 *     REWORK = 当前画反板的临时救险值（只换 IO，其它逻辑不变）
 *   切换：idf.py menuconfig -> Smart Speaker board revision。
 */
#pragma once

#include "sdkconfig.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2s_types.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"

/* =====================================================================
 * 1. 音源选择按键（WROOM 自己的按键）
 * ---------------------------------------------------------------------
 * 用户确认：GPIO32 —— 按键一端接 GPIO32，另一端接 GND，无外部上拉/电容。
 * 结论：低有效；必须开内部上拉，否则松开时电平浮空。
 * ===================================================================== */
#define SRC_BUTTON_GPIO             BOARD_KEY_GPIO   /* ORIG/REWORK 均为 GPIO32 */
#define SRC_BUTTON_ACTIVE_LEVEL     0       /* 按下 = 低 */
#define SRC_BUTTON_PULL_UP          1       /* 无外部上拉，必须用内部上拉 */
#define SRC_BUTTON_DEBOUNCE_MS      30
#define SRC_BUTTON_POLL_MS          10

/* =====================================================================
 * 2. SN74LVC157A 四选一（这里只用三路 I2S）
 * ---------------------------------------------------------------------
 * WROOM 是 MUX 的唯一控制者；S3 绝不碰这两根线。
 *   MUX_CON   LOW  = A 输入 = WROOM I2S
 *   MUX_CON   HIGH = B 输入 = S3 I2S
 *   MUX_OE_N  LOW  = 使能输出
 *   MUX_OE_N  HIGH = 输出高阻（禁用）
 * 切换顺序永远是：先禁用 MUX → 再改 CON → 再确认信号源 → 最后使能。
 * ===================================================================== */
#define MUX_CON_GPIO                BOARD_MUX_CON_GPIO
#define MUX_OE_N_GPIO               BOARD_MUX_OE_N_GPIO

#define MUX_CON_WROOM               0       /* A 通道 */
#define MUX_CON_S3                  1       /* B 通道 */
#define MUX_OE_ENABLE               0       /* 低电平使能（LVC157 的 /OE 低有效） */
#define MUX_OE_DISABLE              1

/* =====================================================================
 * 3. WROOM <-> S3 UART1 文本协议
 * ---------------------------------------------------------------------
 * ORIG   : WROOM GPIO13 (TX) -> S3 GPIO10；WROOM GPIO21 (RX) <- S3 GPIO9
 * REWORK : WROOM GPIO13 (TX) -> S3 GPIO10；WROOM GPIO4  (RX) <- S3 GPIO9
 * 115200 8N1，'\n' 结尾；UART0 仍是 WROOM 的日志口，UART2 是串口屏，
 * 互不占用（REWORK 板功放用飞线，不再占用 RX0/TX0）。
 * ===================================================================== */
#define S3_LINK_UART                UART_NUM_1
#define S3_LINK_TX_GPIO             BOARD_UART1_TX_GPIO
#define S3_LINK_RX_GPIO             BOARD_UART1_RX_GPIO
#define S3_LINK_BAUD                115200
#define S3_LINK_RX_BUF              2048
#define S3_LINK_TX_BUF              2048
#define S3_LINK_LINE_MAX            160     /* 单行最大长度（含 '\0' 前） */

/* 协议超时（ms）。任何超时都按"切换失败"处理：功放静音 + MUX 禁用。 */
#define PROTO_STOP_TIMEOUT_MS       1000    /* 等 STOPPED */
#define PROTO_READY_TIMEOUT_MS      1000    /* 等 READY（S3 分配 I2S 很快） */
#define PROTO_ACTIVE_TIMEOUT_MS     2000    /* 等 ACTIVE（S3 要开时钟并写首块 PCM） */
#define PROTO_OWNER_TIMEOUT_MS      1500    /* 等 ACK_OWNER */
#define PROTO_RETRY_INTERVAL_MS     400     /* 同一条命令的重发间隔 */
#define PROTO_MAX_RETRIES           2       /* 最多额外重发次数（S3 会按状态过滤重复命令） */
#define PROTO_FAIL_STOP_WAIT_MS     600     /* 失败清理时等 STOPPED 的宽限时间 */

/* =====================================================================
 * 4. 电池 ADC
 * ---------------------------------------------------------------------
 * 3S 18650：标称 11.1 V，满电 12.6 V，空电按 9.0 V 估算。
 * 分压：上臂 150kΩ、下臂 33kΩ、串 1kΩ、并 100nF。
 *   满电节点电压 = 12.6 * 33 / (150 + 33) = 2.272 V
 *   ESP32 GPIO36 = ADC1_CH0，12 dB 衰减量程约 0~3.1 V，留有余量。
 *
 * 注意：150k/33k 的等效源阻抗约 27kΩ（并联后）+ 1kΩ 串联，比 ESP32 ADC
 * 推荐的源阻抗偏高；100nF 电容能显著改善，但仍建议实测后用万用表对比，
 * 必要时修改 BAT_DIV_UPPER_OHM / BAT_DIV_LOWER_OHM 或加软件系数。
 * ===================================================================== */
#define BAT_ADC_UNIT                ADC_UNIT_1
#define BAT_ADC_CHANNEL             ADC_CHANNEL_0   /* ADC1_CH0 = GPIO36 */
#define BAT_ADC_GPIO                BOARD_BAT_ADC_GPIO   /* ORIG/REWORK 均为 GPIO36，仅输入 */
#define BAT_ADC_ATTEN               ADC_ATTEN_DB_12
#define BAT_ADC_BITWIDTH            ADC_BITWIDTH_DEFAULT   /* 12 bit */

#define BAT_DIV_UPPER_OHM           150000
#define BAT_DIV_LOWER_OHM           33000
#define BAT_DIV_SERIES_OHM          1000        /* 仅记录，理想 ADC 不漏电流，不参与换算 */
#define BAT_DIV_RATIO               ((float)(BAT_DIV_UPPER_OHM + BAT_DIV_LOWER_OHM) / (float)BAT_DIV_LOWER_OHM)

#define BAT_3S_EMPTY_MV             9000        /* 3 × 3.0 V */
#define BAT_3S_FULL_MV              12600       /* 3 × 4.2 V */
#define BAT_3S_LOW_WARN_MV          10500       /* 3 × 3.5 V：打印低电提醒 */
#define BAT_3S_CRITICAL_MV          9600        /* 3 × 3.2 V：打印严重低电提醒 */

#define BAT_ADC_MEDIAN_SAMPLES      32          /* 每次测量取 32 个原始值求中值 */
#define BAT_ADC_FILTER_WINDOW       8           /* 中值再进 8 点滑动平均 */
#define BAT_ADC_PERIOD_MS           1000        /* 测量周期 */
#define BAT_ADC_FIRST_DELAY_MS      500         /* 上电后首次测量延时 */

/* =====================================================================
 * 5. WROOM 自己的 I2S 输出（接 SN74LVC157A 的 A 通道）
 * ---------------------------------------------------------------------
 * 引脚沿用原工程 main/Kconfig.projbuild 的 A2DP I2S 配置（默认 26/27/25），
 * 这样"改引脚只改一处"。若以后关掉 CONFIG_BT_CLASSIC_ENABLED 导致这些
 * Kconfig 项消失，下面的 #else 分支会退回到同一组默认值。
 * ===================================================================== */
#ifdef CONFIG_EXAMPLE_I2S_BCK_PIN
#define VOICE_I2S_BCK_GPIO          ((gpio_num_t)CONFIG_EXAMPLE_I2S_BCK_PIN)
#define VOICE_I2S_WS_GPIO           ((gpio_num_t)CONFIG_EXAMPLE_I2S_LRCK_PIN)
#define VOICE_I2S_DOUT_GPIO         ((gpio_num_t)CONFIG_EXAMPLE_I2S_DATA_PIN)
#else
#define VOICE_I2S_BCK_GPIO          GPIO_NUM_26
#define VOICE_I2S_WS_GPIO           GPIO_NUM_27
#define VOICE_I2S_DOUT_GPIO         GPIO_NUM_25
#endif

#define VOICE_I2S_PORT              I2S_NUM_0
#define VOICE_SAMPLE_RATE_HZ        44100
#define VOICE_CHANNELS              2
#define VOICE_BITS_PER_SAMPLE       16
#define VOICE_FRAME_BYTES           (VOICE_CHANNELS * (VOICE_BITS_PER_SAMPLE / 8))
#define VOICE_CHUNK_BYTES           2048        /* 每次 i2s_channel_write 的块大小（512 帧≈11.6ms） */
#define VOICE_WRITE_TIMEOUT_MS      100

/* 测试语音资源：由 tools/wav_to_pcm.py 从 docs/wroom_test.wav 生成。
 * 格式固定 44.1 kHz / 16-bit / 双声道 / 原始 PCM（无 WAV 头）。 */
#define VOICE_PCM_ASSET_PATH        "assets/wroom_test.pcm"

/* =====================================================================
 * 6. 周期状态日志
 * ===================================================================== */
#define HW_STATUS_LOG_PERIOD_MS     10000       /* 空闲时每 10 s 打一行总线/音源状态 */
