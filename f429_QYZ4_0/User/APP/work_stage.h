#ifndef __WORK_STAGE_H
#define __WORK_STAGE_H

#include "rtthread.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 多器件联动动作的"阶段号"上报 (2026-11-06)
 *
 * 云端只下发一个开关(换水 / 反冲洗), 本机是**多个器件配合**分阶段执行的。
 * 任何一个环节出问题, 云端需要知道"卡在哪一步", 所以上报**一个数字**,
 * 云端把这个属性当枚举存即可。
 *
 * 编号规则(十进制, 十位 = 任务, 个位 = 阶段):
 *
 *      0           空闲 / 动作已完成
 *      1 .. 9      换水            阶段 1..9
 *     11 .. 19     手动反冲洗      阶段 1..9
 *     21 .. 29     自动反冲洗      阶段 1..9
 *     31 .. 39     自动补水        阶段 1..9
 *    101 .. 109    换水            **阶段 N 失败**
 *    111 .. 119    手动反冲洗      **阶段 N 失败**
 *    121 .. 129    自动反冲洗      **阶段 N 失败**
 *    131 .. 139    自动补水        **阶段 N 失败**
 *
 * ★ 失败编码 = 100 + 进行中编码, 云端用 `code >= 100` 就能区分"进行中/失败",
 *   `code % 10` 就是阶段号。
 *
 * 阶段内容对照(与代码里的 state 一一对应, state + 1 = 阶段号):
 *
 *   换水(ChangeWater.c, MANUAL_CHANGE_WATER_PROCESS 的 case 0..6):
 *     1 = 关循环泵 / 开强排阀(启动)
 *     2 = 等 5 s 开排污泵
 *     3 = 排水(backwater_sec)
 *     4 = 开回水阀 / 循环泵前准备(circulation_sec)
 *     5 = 组合抽水 + 反冲洗间歇(total_sec)
 *     6 = 最终冲洗 + 清水仓水位检测(final_rinse_sec / CGQ1)
 *     7 = 短时模式(四执行器同时, total_sec)
 *
 *   手动反冲洗(RinsePump.c, RinsePump_state 0..5):
 *     1 = 关循环泵 / 开强排阀 / 生成计划
 *     2 = 5 s 后开排污泵
 *     3 = 排污泵运行(interval)
 *     4 = 开冲洗泵 / 关排污泵(rinse)
 *     5 = 关冲洗泵(排污继续)
 *     6 = 关排污泵(tail)
 *
 *   自动反冲洗(RinsePump.c, auto_backwash_state 0..5): 同上 6 步
 *
 * ★ 本模块**只上报, 不参与控制**。任何一行都不改执行逻辑, 因此接入风险为零。
 * ========================================================================== */

typedef enum {
    WORK_TASK_NONE         = 0,
    WORK_TASK_CHANGE_WATER = 1,   /* 换水:      1..9   */
    WORK_TASK_RINSE_MANUAL = 2,   /* 手动反冲洗: 11..19 */
    WORK_TASK_RINSE_AUTO   = 3,   /* 自动反冲洗: 21..29 */
    WORK_TASK_REFILL       = 4    /* 自动补水:   31..39 */
} work_task_t;

/* 上报"当前阶段". stage = 0 表示该任务空闲/已完成。
 * 只在编号变化时发一条, 重复调用不会刷屏。 */
void work_stage_update(work_task_t task, uint8_t stage);

/* 上报"某阶段失败"(编码 100 + 进行中编码)。
 * 调用后该任务的阶段号停在失败码上, 直到下一次 update(..., 0) 清除。 */
void work_stage_fail(work_task_t task, uint8_t stage);

/* 当前已上报的编号(调试/自检用) */
uint16_t work_stage_current(void);

/* ============================================================================
 * 器件故障上报 (2026-11-06 追加)
 *
 * 用户要的不是"第几步", 而是"**哪个器件出了什么毛病**"。
 * 编码: fault_code = 器件号 * 100 + 毛病号, 0 = 无故障。
 *
 *   例: 107 = 循环泵·未接电机    301 = 排污泵·开路    502 = 强排阀·粘连
 *
 * 云端只要建一个 int 属性 `fault_code`, 枚举值按"器件×100+毛病"展开即可;
 * 解码: dev = code / 100, problem = code % 100。
 * ========================================================================== */

/* 器件号 —— 与硬件通道一一对应(docs/dc_current_channel_map.md):
 *   1  循环泵   pump1 (FU6866 驱动)
 *   2  造浪泵   pump2 (FU6866 驱动)
 *   3  排污泵   DC3
 *   4  反冲洗泵 DC1
 *   5  强排电子球阀 DC2
 *   6  回水电子球阀 DC4
 *   7  补水电子球阀 DC5
 *   8  反冲洗电子球阀 DC6
 *   9  杀菌灯   DC9
 *  10  清水仓水位 CGQ1
 *  11  沉淀仓水位 CGQ2
 *  12  过滤仓水位 CGQ3 */
typedef enum {
    WORK_DEV_NONE              = 0,
    WORK_DEV_CIRC_PUMP         = 1,
    WORK_DEV_WAVE_PUMP         = 2,
    WORK_DEV_SEWAGE_PUMP       = 3,
    WORK_DEV_WASH_PUMP         = 4,
    WORK_DEV_FILTER_VALVE      = 5,
    WORK_DEV_BACKWATER_VALVE   = 6,
    WORK_DEV_REFILL_VALVE      = 7,
    WORK_DEV_BACKWASH_VALVE    = 8,
    WORK_DEV_GERMICIDAL_LAMP   = 9,
    WORK_DEV_LEVEL_CLEAN       = 10,
    WORK_DEV_LEVEL_SEDIMENT    = 11,
    WORK_DEV_LEVEL_FILTER      = 12
} work_device_t;

/* 毛病号 */
typedef enum {
    WORK_PROB_NONE        = 0,
    WORK_PROB_OPEN        = 1,   /* 开路: 命令开但无电流          */
    WORK_PROB_STUCK       = 2,   /* 粘连: 命令关但仍有电流        */
    WORK_PROB_COMM        = 3,   /* 通讯失败(Modbus 超时/无应答)  */
    WORK_PROB_OVER_VOLT   = 4,   /* 过压                          */
    WORK_PROB_UNDER_VOLT  = 5,   /* 欠压                          */
    WORK_PROB_DRY_RUN     = 6,   /* 空转/干转                     */
    WORK_PROB_NO_MOTOR    = 7,   /* 未接电机                      */
    WORK_PROB_STALL       = 8,   /* 卡泵                          */
    WORK_PROB_START_FAIL  = 9    /* 启动失败(有电流不转)          */
} work_problem_t;

/* 上报某器件的一种故障; 重复调用同一编码不会重复发。
 * 故障消失时调 work_fault_clear(dev), 全部清空后上报 0。 */
void work_fault_report(work_device_t dev, work_problem_t problem);

/* 清除某器件的故障 */
void work_fault_clear(work_device_t dev);

/* 当前故障编码(0 = 无) */
uint16_t work_fault_current(void);

#ifdef __cplusplus
}
#endif

#endif /* __WORK_STAGE_H */
