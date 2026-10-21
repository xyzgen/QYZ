#ifndef __WATER_TIMING_H
#define __WATER_TIMING_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef struct {
    uint32_t backwater_sec;      /* 从排水计时开始，到打开回水阀的累计秒数 */
    uint32_t circulation_sec;    /* 从排水计时开始，到打开循环泵的累计秒数 */
    uint32_t total_sec;          /* 从排水计时开始，到停止排水的累计秒数 */
    uint32_t final_rinse_sec;    /* 换水结束后，冲洗泵单独运行的秒数 */
    uint8_t quality_percent;     /* 水质对应的中心比例，仅供日志显示（90~110） */
    uint8_t short_mode;          /* 云端原始时间 1~119 秒：四执行器同步运行模式 */
} WaterTimingChangePlan;

/*
 * 根据云端旧泵标定时间生成一次换水计划。
 *
 * 1. 云端时间按旧流量 2.4 秒/升计算，当前泵实测为 11 升/分钟，先乘：
 *        (60 / 11) / 2.4 = 25 / 11，约 2.273
 * 2. 修正后的总时间拆成三个排水阶段，各阶段根据启动时的水质和随机扰动
 *    独立取 90%~110%。plan 中保存的是三个“累计切换时刻”。
 * 3. 整个计划只在动作开始时生成一次；动作进行中即使传感器或云端配置变化，
 *    本次阈值也不会改变，下次动作才重新计算。
 *
 * 示例：云端传入 600 秒，流量修正后约 1364 秒。若三个阶段本次分别取
 * 99%、102%、100%，则日志中的累计切换点约为 119 / 351 / 1368 秒：
 * 119 秒开回水阀，351 秒开循环泵，1368 秒停止排水。
 */
void WaterTiming_BuildChangePlan(uint32_t received_full_time,
                                 WaterTimingChangePlan *plan);

/*
 * 给一个冲洗阶段生成本次实际时长，不做换水泵流量修正。
 * base_seconds 是云端配置或固定安全阶段的原始秒数；stage_id 用来区分各阶段，
 * 使相邻阶段得到独立扰动；percent_out 可选返回本次采用的 90~110 比例。
 * 例：冲洗配置 60 秒，本次比例为 103%，返回约 62 秒，并一直使用到本阶段结束。
 */
uint32_t WaterTiming_AdjustDuration(uint32_t base_seconds,
                                    uint8_t stage_id,
                                    uint8_t *percent_out);

#ifdef __cplusplus
}
#endif

#endif /* __WATER_TIMING_H */