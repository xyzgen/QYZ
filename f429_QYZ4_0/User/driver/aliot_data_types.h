/**
 ******************************************************************************
 * @file    aliot_data_types.h
 * @brief   云端物模型数据结构定义
 * @note    独立成一个"只依赖 stdint/stdbool"的头文件, 目的: 让 Flash 存取/迁移
 *          逻辑可以在主机侧(x86 gcc)编译并做单元测试 —— 迁移逻辑最容易出错,
 *          必须能被自动化验证.
 *
 *          V4 结构体布局(乙版: 每模块 5 段时间窗):
 *            - 每个执行模块 = 一个 SchedModule(22 字节): 星期掩码 + 开关/档位 + 5 段起止分钟
 *            - 只保留有执行者的 6 个模块: Germicidal / Temp5 / Temp6 /
 *              CirculationPump / WavePump / Feed
 *            - 砍掉 time_param_2..5 之外的冗余: 设备端原本只消费 tp_1, 现在 5 段全部消费
 *          对外(云端)物模型层一个字节没动: 下发格式、属性名、条数、类型全部不变,
 *          云端"格式不改, 改内容"(开始下发 5 段的值).
 *
 *          为什么 days_mask 只存一份: 云端一个策略对象里只有**一个** days_mask
 *          和 5 个 time_param, 所以星期掩码对 5 段统一生效; 若每段各存一份,
 *          另外 4 份永远是死数据, 还多占 4 字节/模块.
 ******************************************************************************
 */
#ifndef __ALIOT_DATA_TYPES_H
#define __ALIOT_DATA_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* 每个模块支持的时间窗数量(云端 time_param_1..5) */
#define SCHED_WINDOW_COUNT 5

/* 换水数据 */
struct Change_Water_Data {
  uint8_t ChangeWater;            // 换水总开关
  uint32_t One_Change_Water_Time; // 单次换水时间
};
// 反冲数据
struct Rinse_Data {
  uint8_t RinsePump;       // 反冲洗总开关
  uint32_t One_Rinse_Time; // 单次冲洗时间
  uint32_t interval_Time; // 自动反冲洗间隔时间（秒），B/C分支使用
  uint32_t Rinse_Time; // 手动反冲洗运行时间（秒），B/C分支使用
};

/* ---------------------------------------------------------------------------
 * 调度模块: 星期掩码 + 开关/档位 + 5 段时间窗
 *   days_mask : bit0-6 星期(Week[8] 掩码表), bit7 不用, 对 5 段统一生效
 *   flags     : bit0 总开关 | bit1-3 档位(0-7) | bit4-7 预留
 *   start_min : 各段起始分钟 0-1439
 *   end_min   : 各段结束分钟 0-1439
 *   约定: 某段 start_min == end_min 表示"空窗口"(不下发/已清除), 执行层不动作
 * ------------------------------------------------------------------------- */
typedef struct {
	uint8_t  days_mask;
	uint8_t  flags;
	uint16_t start_min[SCHED_WINDOW_COUNT];
	uint16_t end_min[SCHED_WINDOW_COUNT];
} SchedModule;

/* 读开关 */
#define SCHED_ON(S)          (((S).flags & SCHED_FLAG_ON) ? 1 : 0)
/* 读档位(0-7) */
#define SCHED_GEAR(S)        ((uint8_t)(((S).flags >> SCHED_FLAG_GEAR_SHIFT) & SCHED_FLAG_GEAR_MASK))
/* 写开关 */
#define SCHED_SET_ON(S, v)                                                   \
	do {                                                                       \
		if (v) {                                                               \
			(S).flags |= SCHED_FLAG_ON;                                         \
		} else {                                                               \
			(S).flags = (uint8_t)((S).flags & (uint8_t)(~SCHED_FLAG_ON));       \
		}                                                                      \
	} while (0)
/* 写档位 */
#define SCHED_SET_GEAR(S, g)                                                  \
	do {                                                                       \
		(S).flags = (uint8_t)(((S).flags & (uint8_t)(~SCHED_FLAG_GEAR_MASK))   \
			| (uint8_t)(((g) << SCHED_FLAG_GEAR_SHIFT) & SCHED_FLAG_GEAR_MASK)); \
	} while (0)

#define SCHED_FLAG_ON          0x01U
#define SCHED_FLAG_GEAR_SHIFT  1
#define SCHED_FLAG_GEAR_MASK   0x07U


/* ---------------------------------------------------------------------------
 * 调度窗口判定(开始+时长语义), 全工程只此一份
 *   时长   = (end_min - start_min + 1440) % 1440
 *   时长==0 -> 空窗口(未下发/已清除/起止相同), 跳过
 *   end < start -> 跨午夜, 时长自动跨到次日, 单段即可表达 22:00-06:00
 *   窗口是 [start, start+时长) 半开区间; 5 段任一命中即动作
 * ------------------------------------------------------------------------- */
static inline uint8_t sched_module_in_range(const SchedModule *m, int hour, int minute)
{
	int now = hour * 60 + minute;
	uint8_t i;

	if (m == 0) {
		return 0U;
	}
	for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
		int duration = ((int)m->end_min[i] - (int)m->start_min[i] + 1440) % 1440;
		int since;

		if (duration == 0) {
			continue;		/* 空窗口 */
		}
		since = (now - (int)m->start_min[i] + 1440) % 1440;
		if (since < duration) {
			return 1U;
		}
	}
	return 0U;
}

struct Aliot_data {
  long long serverSendTime;                    // 阿里云时间戳
  uint8_t WorkMode;                            // 工作模式
  SchedModule Germicidal;                      // 杀菌灯
  SchedModule Temp5;                          // Temp5
  SchedModule Temp6;                          // Temp6
  SchedModule CirculationPump;                // 循环泵(档位在 flags bit1-3)
  SchedModule WavePump;                       // 造浪泵(档位在 flags bit1-3)
  SchedModule Feed;                           // 喂食
  struct Change_Water_Data Change_Water;       // 换水
  struct Rinse_Data Rinse;                     // 反冲
  uint8_t DrainageCmd; // 排污命令（0=无动作, 1=关循环泵+关回水阀,
                       // 2=开强排阀+5s后开排污泵）
  bool Filter_water; // 是否根据过滤仓来开始造浪泵档位
  bool Lack_water;   // 是否根据清水仓来开启水泵
  uint8_t FishType;
  float TargetPH;
  /* ===== 末尾追加字段（旧Flash里是0xFF，读取时由 aliot_data_sanitize 兜底） ===== */
  int TargetDO;         // 目标溶解氧
  int TargetTemperature;// 目标温度
  float Targetnitrite;  // 目标亚硝酸盐
  int Targetsalinity;   // 目标盐度
	uint8_t Once_Rinse;      // 一次性冲洗（只开冲洗泵，不开排污、不关循环泵），App 点击即触发一次
};

#ifdef __cplusplus
}
#endif

#endif /* __ALIOT_DATA_TYPES_H */
