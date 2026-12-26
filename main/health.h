/** 手表健康数据与独立睡眠控制。DATA 不携带控制语义。
 * 仅保存实测 HR/SPO2/STEP/ST，SPO2=0 表示未测，ST 为累计小时。
 * GET/END 仅管理 DATA。睡眠事件由音源任务统一执行。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- 可调参数 ---------------- */
#define HEALTH_TICK_MS              1000    /* 节拍周期：NVS 落盘 / 链路轮询 */
#define HEALTH_DIM_DOWN_MS          10000
#define HEALTH_DIM_UP_MS            3000    /* SLEEP=0：回到 100% 用时（线性） */
#define HEALTH_DIM_FLOOR_PERMILLE   200
#define HEALTH_NVS_MIN_INTERVAL_MS  60000   /* 两次 NVS 落盘最小间隔（防写坏闪存） */

/* 睡眠标志取值（SLEEP 字段） */
#define HEALTH_SLEEP_AWAKE          0       /* 清醒 */
#define HEALTH_SLEEP_DROWSY         1       /* 准备入睡 */
#define HEALTH_SLEEP_ASLEEP         2       /* 睡眠 */

/**
 * @brief 初始化：从 NVS 载入上次数值、注册 BLE 接收回调、启动节拍任务
 * @note  必须在 bt_init()（NVS 已初始化）与 ble_client_init() 之后调用
 */
void health_init(void);

/**
 * @brief BLE 通知回调（内部注册给 ble_client_set_rx_cb）
 * @param data 收到的原始字节（仅在回调期间有效）
 * @param len  字节数
 * @note  只做"重组 + 解析 + 更新 RAM + 置待办标志"，重活（NVS/UART/功放）交给节拍任务，
 *        避免在蓝牙协议栈回调里做耗时操作
 */
void health_on_ble_frame(uint8_t *data, uint16_t len);

/**
 * @brief 用当前已存数据刷新 health 页的 t0~t3（内部判断是否停在 health 页）
 */
void health_ui_push(void);

/**
 * @brief 向手表请求一次传感器数据（$GET,DATA\r\n）
 * @note  进入 health 页时调用；链路未连接则只打印提示
 */
void health_request_from_watch(void);

/**
 * @brief 通知手表停止传感器上报（$END\r\n）
 * @note  离开 health 页或屏幕休眠时调用；链路不可用时记下待补发
 */
void health_stop_stream(void);

/**
 * @brief A2DP 重连事件（解除 SLEEP=2 锁定）
 */
void health_on_a2dp_connected(void);

/**
 * @brief 用户主动播放（btpla）事件（解除 SLEEP=2 锁定）
 */
void health_on_user_play(void);
void health_on_output_enabled(void);

/**
 * @brief 当前睡眠标志（0/1/2；未收到过返回 0）
 */
uint8_t health_get_sleep_flag(void);

/**
 * @brief 当前减弱系数（千分比，1000=未减弱）
 */
uint16_t health_get_dim_permille(void);

#ifdef __cplusplus
}
#endif
