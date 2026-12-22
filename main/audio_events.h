/**
 * @file audio_events.h
 * @brief WROOM 音源管理模块的统一事件定义（Home 键 / UART 协议行 / 超时）。
 *
 * Home 键任务和 UART1 接收任务都只往同一个队列投递事件，
 * 由 audio_source.c 的状态机串行处理，避免多任务直接改音源状态。
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AUDIO_EVT_NONE = 0,
    AUDIO_EVT_HOME_KEY,     /* GPIO32 Home 键按下 */
    AUDIO_EVT_REQ_S3,       /* 收到 REQ:S3,<seq> */
    AUDIO_EVT_RELEASE_S3,   /* 收到 RELEASE:S3,<seq>：S3 空闲，主动释放 */
    AUDIO_EVT_READY,        /* 收到 READY:S3,<seq> */
    AUDIO_EVT_ACTIVE,       /* 收到 ACTIVE:S3,<seq> */
    AUDIO_EVT_STOPPED,      /* 收到 STOPPED:S3,<seq> */
    AUDIO_EVT_ACK_WROOM,    /* 收到 ACK_OWNER:WROOM,<seq> */
    AUDIO_EVT_ACK_S3,       /* 收到 ACK_OWNER:S3,<seq> */
    AUDIO_EVT_AI_READY,      /* 独立启动事件，无需持有音源 */
    AUDIO_EVT_CTRL,
    AUDIO_EVT_BT_STARTED,
    AUDIO_EVT_BT_PLAYING,
    AUDIO_EVT_BT_PAUSED,
    AUDIO_EVT_BT_DISCONNECTED,
    AUDIO_EVT_BT_USER_CONTROL, /* 蓝牙播放被用户/外部改变，取消 AI 暂停后的自动恢复 */
} audio_evt_type_t;

typedef struct {
    uint8_t type;           /* audio_evt_type_t */
    union {
        char seq[32];       /* 所有权协议序号 */
        struct {
            uint32_t id;
            char name[24];
            char args[12];  /* 含前导逗号 */
            uint8_t percent;
            uint8_t bad_arg;
        } ctrl;
    };
    uint32_t ts_ms;         /* 事件产生时刻；用于忽略 AI 暂停前的陈旧 BT 事件 */
} audio_evt_t;

#ifdef __cplusplus
}
#endif
