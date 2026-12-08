/**
 * @file adc.h
 * @brief 3S 锂电池电压采样（新版 PCB：BAT_ADC = GPIO36 / ADC1_CH0）。
 *
 * 与旧版的区别（旧版代码保留在 git 历史里）：
 *   - 旧版用的是 ADC2_CH6(GPIO14)，且在上电流程里被 #if 0 停用；
 *   - 新版按需求改为 ADC1_CH0(GPIO36)，12 dB 衰减，150k/33k 分压；
 *   - 旧版把 ADC 原始值按 1.8V/2.6V… 分段直接当"电量"用，新版先做
 *     ADC 校准换算成 mV，再按分压比换算成电池总电压，最后才给一个
 *     **明确标注为未标定** 的线性百分比估算。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int      raw_min;        /* 本轮采样最小原始值 */
    int      raw_max;        /* 本轮采样最大原始值 */
    int      raw_median;     /* 32 点中值（滤波前） */
    int      filtered_raw;   /* 8 点滑动平均后的原始值 */
    int      node_mv;        /* 分压节点电压（ADC 引脚上），mV */
    int      battery_mv;     /* 电池总电压，mV */
    uint8_t  percent_est;    /* 线性估算百分比（未按电池曲线标定，仅供参考） */
    bool     calibrated;     /* 是否成功使用 eFuse 校准 */
} battery_sample_t;

/**
 * @brief 初始化 ADC1_CH0 + 校准 + 启动周期采样任务（1 s 一次）。
 *        上电会先打印一次分压比、理论满电节点电压等信息。
 */
void battery_adc_init(void);

/**
 * @brief 读取最近一次测量结果（线程安全）。
 * @return true=已有有效数据
 */
bool battery_adc_get_latest(battery_sample_t *out);

#ifdef __cplusplus
}
#endif
