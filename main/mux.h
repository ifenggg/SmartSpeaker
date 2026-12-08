/**
 * @file mux.h
 * @brief SN74LVC157A 三路 I2S 选择器控制（WROOM 是唯一控制者）。
 *
 * 真值表（与需求一致）：
 *   MUX_CON  = 0  -> A 通道 = WROOM I2S (GPIO26/27/25)
 *   MUX_CON  = 1  -> B 通道 = S3    I2S (GPIO15/16/7)
 *   MUX_OE_N = 0  -> 使能输出到 PCM5102
 *   MUX_OE_N = 1  -> 输出高阻（禁用）
 *
 * 第四路未使用，输入接地、输出 NC，本模块不涉及。
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 GPIO18/19：先定死电平（CON=WROOM、OE=禁用）再切输出，避免上电毛刺。
 */
void mux_init(void);

/** @brief 选择 A 通道（WROOM）。调用者必须已先禁用 MUX。 */
void mux_select_wroom(void);

/** @brief 选择 B 通道（S3）。调用者必须已先禁用 MUX。 */
void mux_select_s3(void);

/** @brief 使能/禁用 MUX 输出（OE_N 低/高）。 */
void mux_enable(bool enable);

/** @brief 当前是否使能。 */
bool mux_is_enabled(void);

/** @brief 当前是否选中 S3。 */
bool mux_is_s3_selected(void);

/** @brief 当前选中音源的字符串（"WROOM"/"S3"），用于日志。 */
const char *mux_selected_name(void);

/** @brief 当前 OE 状态的字符串（"ENABLED"/"DISABLED"），用于日志。 */
const char *mux_oe_name(void);

#ifdef __cplusplus
}
#endif
