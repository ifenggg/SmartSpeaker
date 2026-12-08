/**
 * @file hw_test_app.h
 * @brief 新版 PCB 硬件测试固件的应用入口（只在 CONFIG_WROOM_HW_TEST=y 时编译进固件）。
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 测试固件主入口：初始化 MUX/功放/电池 ADC/按键/UART1/I2S，
 *        然后启动音源仲裁状态机。不初始化蓝牙、串口屏、灯带。
 */
void hw_test_app_main(void);

#ifdef __cplusplus
}
#endif
