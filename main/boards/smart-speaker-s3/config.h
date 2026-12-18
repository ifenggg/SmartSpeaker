#ifndef _SMART_SPEAKER_S3_CONFIG_H_
#define _SMART_SPEAKER_S3_CONFIG_H_

#include <driver/gpio.h>
#include <driver/uart.h>

/*
 * Smart Speaker dual-MCU board (graduation project).
 *
 * ESP32-S3-WROOM-1-N16R8 is the AI main controller.  The original
 * ESP32-WROOM-32E keeps Bluetooth/LCD/LED/power/MUX ownership.
 *
 * S3 audio path:
 *   I2S TX GPIO15/16/7 -> SN74LVC157A B input -> PCM5102 -> PAM8403
 *
 * S3 microphone:
 *   INMP441 WS=GPIO4, BCLK=GPIO5, SD=GPIO6, L/R tied to GND.
 *
 * S3 never drives MUX_CON, MUX_OE_N, PAM8403 MUTE or SHDN.
 */

#define AUDIO_INPUT_SAMPLE_RATE   16000
#define AUDIO_OUTPUT_SAMPLE_RATE  24000

/* INMP441: 24-bit data, MSB first, captured with a 32-bit data width/32-bit slot. */
#define AUDIO_I2S_MIC_GPIO_WS     GPIO_NUM_4
#define AUDIO_I2S_MIC_GPIO_SCK    GPIO_NUM_5
#define AUDIO_I2S_MIC_GPIO_DIN    GPIO_NUM_6
#define AUDIO_I2S_MIC_RAW_SHIFT   16

/* PCM5102: MSB (left-justified) I2S, 16-bit stereo, matching S3_test. */
#define AUDIO_I2S_SPK_GPIO_DOUT   GPIO_NUM_7
#define AUDIO_I2S_SPK_GPIO_BCLK   GPIO_NUM_15
#define AUDIO_I2S_SPK_GPIO_LRCK   GPIO_NUM_16

/*
 * Buttons:
 *   GPIO0 = BOOT (also CH340C DTR download, official boot/chat button)
 *   GPIO1 = source-select, external 10k pull-up, button to GND, active low
 */
#define BOOT_BUTTON_GPIO          GPIO_NUM_0
#define SOURCE_BUTTON_GPIO        GPIO_NUM_1

/*
 * UART1 to WROOM:
 *   S3 GPIO9 TX  -> WROOM GPIO21 RX
 *   S3 GPIO10 RX <- WROOM GPIO13 TX
 */
#define S3_LINK_UART              UART_NUM_1
#define S3_LINK_TX_GPIO           GPIO_NUM_9
#define S3_LINK_RX_GPIO           GPIO_NUM_10
#define S3_LINK_BAUD_RATE         115200

#endif  // _SMART_SPEAKER_S3_CONFIG_H_
