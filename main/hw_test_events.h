/**
 * @file hw_test_events.h
 * @brief 硬件测试固件的统一事件定义（按键 / UART 协议行 / 超时）。
 *
 * 所有模块只往同一个 FreeRTOS 队列投递事件，由 hw_test_app.c 的状态机串行处理，
 * 避免 UART 任务、按键任务、播放任务各自改状态导致竞态。
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HW_EVT_NONE = 0,
    HW_EVT_BUTTON_WROOM,    /* GPIO32 按下：选择/重播 WROOM 音源 */
    HW_EVT_REQ_S3,          /* 收到 REQ:S3,<seq>      */
    HW_EVT_READY,           /* 收到 READY:S3,<seq>    */
    HW_EVT_ACTIVE,          /* 收到 ACTIVE:S3,<seq>   */
    HW_EVT_STOPPED,         /* 收到 STOPPED:S3,<seq>  */
    HW_EVT_ACK_WROOM,       /* 收到 ACK_OWNER:WROOM,<seq> */
    HW_EVT_ACK_S3,          /* 收到 ACK_OWNER:S3,<seq>    */
} hw_evt_type_t;

typedef struct {
    uint8_t type;           /* hw_evt_type_t */
    char    seq[32];        /* 协议序号（按键事件为空） */
} hw_evt_t;

#ifdef __cplusplus
}
#endif
