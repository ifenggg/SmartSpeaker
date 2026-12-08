/**
 * @file wroom_voice.h
 * @brief WROOM 自己的 I2S 测试语音播放（接 SN74LVC157A 的 A 通道）。
 *
 * 与蓝牙固件的区别：原版 I2S 由 A2DP 数据流驱动；测试固件不跑蓝牙，
 * 直接把编译进 flash 的 PCM 资源按 44.1 kHz / 16-bit / 立体声写进 I2S0。
 *
 * 三个状态：
 *   DISABLED : 通道未使能（BCLK/LRCK/DATA 不动作，MUX 可以安全切走）
 *   ARMED    : 通道已使能但不出声（auto_clear 输出 0），用于"先给 PCM5102 时钟，
 *              再使能 MUX，最后解除功放静音"的防爆音时序
 *   PLAYING  : 后台任务按 2 KB 分块喂 PCM
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 创建 I2S0 通道并启动播放任务（通道暂不使能）。 */
void wroom_voice_init(void);

/** @brief 使能通道并输出静音（不播放），供"MUX 使能前先给时钟"使用。 */
bool wroom_voice_arm(void);

/** @brief 从 PCM 资源第 0 字节开始播放（会自动确保通道已使能）。 */
bool wroom_voice_play(void);

/** @brief 停止播放并禁用通道（异步任务会先退出写操作）。 */
void wroom_voice_stop(void);

/** @brief 是否正在播放。 */
bool wroom_voice_is_playing(void);

/** @brief 内嵌 PCM 资源字节数（由 WAV 转换脚本决定）。 */
size_t wroom_voice_asset_bytes(void);

#ifdef __cplusplus
}
#endif
