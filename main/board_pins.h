/**
 * @file board_pins.h
 * @brief WROOM 板型引脚表：ORIG（设计值）/ REWORK（画反板临时救险值）。
 *
 * 本文件只做引脚映射，不含任何业务逻辑。切换板型只改一个 Kconfig：
 *   idf.py menuconfig -> "Smart Speaker board revision" -> Board pin map
 *     ( ) ORIG   —— 2026-12-06 新版 PCB 设计引脚；改板重做后使用
 *     (X) REWORK —— 当前这块 WROOM 半边引脚画反的板子；只换 IO，逻辑不变
 *
 * 背景（2026-12-08）：
 *   新板 WROOM 其中半边引脚被画反，原 UART1/MUX/LCD 的走线落到了别的 GPIO；
 *   为继续联调，逐脚实测后得到 REWORK 映射。功放 SHDN/MUTE 不动（GPIO2/GPIO15），
 *   用飞线接到功放模块，以保住 UART0 的日志与下载口。
 *
 * 未列出的 I2S（BCLK=GPIO26 / LRCK=GPIO27 / DATA=GPIO25）两块板相同，
 * 仍由 main/Kconfig.projbuild 的 EXAMPLE_I2S_* 配置，这里不重复定义。
 */
#pragma once

#include "sdkconfig.h"
#include "driver/gpio.h"

#if CONFIG_BOARD_REV_REWORK

#define BOARD_REV_NAME              "REWORK"

/* ---------------------------- UART1 <-> S3 ---------------------------- */
#define BOARD_UART1_TX_GPIO         GPIO_NUM_13  /* 原 13；13 在未画反的另一半 */
#define BOARD_UART1_RX_GPIO         GPIO_NUM_4   /* 原 21 -> 4（接 S3 GPIO9 TX） */

/* --------------------------- SN74LVC157A ------------------------------ */
#define BOARD_MUX_CON_GPIO          GPIO_NUM_17  /* 原 18 -> 17 */
#define BOARD_MUX_OE_N_GPIO         GPIO_NUM_16  /* 原 19 -> 16 */

/* ------------------------- UART2 串口屏 (LCD) ------------------------- */
#define BOARD_LCD_UART_TX_GPIO      GPIO_NUM_19  /* 原 17 -> 19（WROOM TX -> LCD RX） */
#define BOARD_LCD_UART_RX_GPIO      GPIO_NUM_18  /* 原 16 -> 18（WROOM RX <- LCD TX） */

/* ------------------------------ PAM8403 ------------------------------- */
#define BOARD_AMP_SHDN_GPIO         GPIO_NUM_2   /* 高=工作；飞线到功放模块 */
#define BOARD_AMP_MUTE_GPIO         GPIO_NUM_15  /* 低=静音；飞线到功放模块 */

/* --------------------------- 按键 / 电池 ADC -------------------------- */
#define BOARD_KEY_GPIO              GPIO_NUM_32  /* 低有效，内部上拉 */
#define BOARD_BAT_ADC_GPIO          GPIO_NUM_36  /* ADC1_CH0，仅输入 */

#else  /* CONFIG_BOARD_REV_ORIG：2026-12-06 原始设计值，必须原样保留 */

#define BOARD_REV_NAME              "ORIG"

/* ---------------------------- UART1 <-> S3 ---------------------------- */
#define BOARD_UART1_TX_GPIO         GPIO_NUM_13
#define BOARD_UART1_RX_GPIO         GPIO_NUM_21

/* --------------------------- SN74LVC157A ------------------------------ */
#define BOARD_MUX_CON_GPIO          GPIO_NUM_18
#define BOARD_MUX_OE_N_GPIO         GPIO_NUM_19

/* ------------------------- UART2 串口屏 (LCD) ------------------------- */
#define BOARD_LCD_UART_TX_GPIO      GPIO_NUM_17
#define BOARD_LCD_UART_RX_GPIO      GPIO_NUM_16

/* ------------------------------ PAM8403 ------------------------------- */
#define BOARD_AMP_SHDN_GPIO         GPIO_NUM_2
#define BOARD_AMP_MUTE_GPIO         GPIO_NUM_15

/* --------------------------- 按键 / 电池 ADC -------------------------- */
#define BOARD_KEY_GPIO              GPIO_NUM_32
#define BOARD_BAT_ADC_GPIO          GPIO_NUM_36

#endif /* CONFIG_BOARD_REV_REWORK */
