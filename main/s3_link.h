/**
 * @file s3_link.h
 * @brief WROOM <-> S3 的 UART1 文本协议链路（非阻塞）。
 *
 * CTRL:<命令>,<独立序号>[,<百分比>] → CTRL_ACK / CTRL_ERR
 * S3_CTRL_VOLUME_ACK 开启时，仅音量成功帧为 CTRL_ACK:<命令>,<序号>,<实际百分比>。
 * EVENT:AI_READY,<启动序号> → EVENT_ACK:AI_READY,<启动序号>
 * 序号为非零十进制 uint32，每次 S3 启动重新选取，同次重试保持不变。
 * ACK 表示已登记，重复通知仅回 ACK，不触发音源切换。
 * 所有权协议：
 *   S3  -> WROOM : REQ:S3,<seq>
 *   S3  -> WROOM : RELEASE:S3,<seq>（AI 进入 Idle 后主动释放音频）
 *   WROOM -> S3  : PREPARE:S3,<seq> / START:S3,<seq> / STOP:S3,<seq>
 *   S3  -> WROOM : READY:S3,<seq> / ACTIVE:S3,<seq> / STOPPED:S3,<seq>
 *   WROOM -> S3  : OWNER:WROOM,<seq> / OWNER:S3,<seq>
 *   S3  -> WROOM : ACK_OWNER:WROOM,<seq> / ACK_OWNER:S3,<seq>
 *
 * 本模块只负责"收字节 -> 断行 -> 解析 -> 投递事件"和"发一行"，不含状态机；
 * 超时与仲裁全部在 audio_source.c 里，这样协议链路可以单独复用。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "audio_events.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t tx_lines;      /* 已发送行数 */
    uint32_t rx_lines;      /* 已接收行数 */
    uint32_t errors;        /* 解析失败/队列满等 */
} s3_link_stats_t;

/**
 * @brief 初始化 UART1（TX=GPIO13, RX=GPIO21, 115200 8N1）并启动接收任务。
 * @param evt_queue audio_source 的事件队列（元素类型 audio_evt_t）
 */
void s3_link_init(QueueHandle_t evt_queue);

/**
 * @brief 发送一行（自动补 '\n'）。线程安全，失败返回 false。
 * @note  只允许发送协议表里的命令；参数用 printf 风格。
 */
bool s3_link_send(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

void s3_link_flush_busy(void);

/** @brief 读取收发统计。 */
void s3_link_get_stats(s3_link_stats_t *out);

#ifdef __cplusplus
}
#endif
