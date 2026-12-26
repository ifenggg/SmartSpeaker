/**
 * @file audio_source.h
 * @brief WROOM 侧双主控音源管理（UART1 协议 + SN74LVC157A + PAM8403）。
 *
 * 职责：
 *   - 保持与 S3（AI 小智）的 UART1 音频所有权协议；
 *   - S3 发 REQ:S3 时，按已验证的时序把 MUX 切到 B；
 *   - Home 键（GPIO32）当前实现“从 S3 收回音源”；
 *   - 统一管理 PAM8403，避免原版 A2DP/串口屏/健康代码与 S3 抢功放。
 *
 * 原版模块对功放的请求请使用下面的 audio_source_wroom_amp_* 接口：
 * 只有 WROOM 当前拥有输出通路时才会立即作用到功放；S3 占用或切换过程中
 * 只记录 WROOM 的意图，等切回 WROOM 后再恢复。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化音源管理（UART1、Home 键、状态机任务）。须在 amp_init() 之后调用。 */
void audio_source_init(void);

/* 仅在 A2DP 的实际连接边沿通知，AVRCP 单独断开不播报。 */
void audio_source_bt_connection(bool connected);
void audio_source_bt_missing(void);

/**
 * @brief 通知音源管理：蓝牙播放状态被用户/外部改变。
 *
 * A2DP 被手机重新播放、蓝牙连接断开、串口屏 btpau/btpla 等都会调用。
 * 若当前正在 S3 接管期间，这会取消“切回 WROOM 时自动 AVRCP PLAY”的意图；
 * 用户自己暂停/恢复/断开后，不再替用户覆盖状态。
 */
void audio_source_on_bt_user_control(void);
void audio_source_on_bt_disconnected(void);
void audio_source_on_bt_started(void);
void audio_source_on_bt_playback(bool playing);

/* ------------------------- WROOM 侧功放请求 ------------------------- */
void audio_source_wroom_amp_set_power(bool on);
void audio_source_wroom_amp_set_mute(bool mute);
void audio_source_wroom_amp_power_off_delayed(uint32_t delay_ms);
/* seq=0 表示旧帧或 RESTORE。返回 true 表示已受理，执行时仍按同批优先级仲裁。 */
bool audio_source_watch_event(int event, uint16_t seq);

#ifdef __cplusplus
}
#endif
