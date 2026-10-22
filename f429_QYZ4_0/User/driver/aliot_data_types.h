/**
 ******************************************************************************
 * @file    aliot_data_types.h
 * @brief   云端物模型数据结构定义
 * @note    独立成一个"只依赖 stdint/stdbool"的头文件, 目的: 让 Flash 存取/迁移
 *          逻辑可以在主机侧(x86 gcc)编译并做单元测试 —— 迁移逻辑最容易出错,
 *          必须能被自动化验证.
 *
 *          V4 结构体布局(5 段版, 每段 32 bit 打包):
 *            每段(窗口)一个 uint32:
 *              bit0-10   起始分钟 0-1439
 *              bit11-21  结束分钟 0-1439
 *              bit22-24  段级档位 0-7   (云端尚未下发段级档位, 0 = 跟随模块级)
 *              bit25-31  段级星期掩码 bit0-6, 0 = 该段无效(一天都不执行)
 *            每段自带"开关/星期/档位", 所以清掉某一段不会牵连别的段.
 *            模块级只留两样东西, 6 个模块共 24 bit 打包进 1 个 uint32:
 *              bit0-3   每个模块 4 bit: bit0 总开关, bit1-3 模块级档位
 *            窗口判定: 闭区间 [start, end]; start==end 是空窗口; start>end 解析层拒绝.
 *
 *          对外(云端)物模型层一个字节没动: 下发格式、属性名、条数、类型全部不变.
 *          外部仍是 12 bit 打包(start | end<<12), 内部解成 11 bit 存, 回执时重新打包.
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
/* 有执行者的模块数 */
#define SCHED_MOD_COUNT    6

/* 模块索引 */
#define SCHED_MOD_GERMICIDAL   0
#define SCHED_MOD_TEMP5       1
#define SCHED_MOD_TEMP6       2
#define SCHED_MOD_CIRCULATION 3
#define SCHED_MOD_WAVEPUMP    4
#define SCHED_MOD_FEED        5

/* ---- 段(窗口)字位分配: start(11) | end(11) | gear(3) | days(7) = 32 bit ---- */
#define SCHED_WIN_START_SHIFT   0
#define SCHED_WIN_START_MASK    0x7FFU
#define SCHED_WIN_END_SHIFT     11
#define SCHED_WIN_END_MASK      0x7FFU
#define SCHED_WIN_GEAR_SHIFT    22
#define SCHED_WIN_GEAR_MASK     0x7U
#define SCHED_WIN_DAYS_SHIFT    25
#define SCHED_WIN_DAYS_MASK     0x7FU

/* ---- 模块级 flags: 每模块 4 bit (bit0 总开关, bit1-3 模块级档位) ---- */
#define SCHED_MF_ON_SHIFT       0
#define SCHED_MF_GEAR_SHIFT     1
#define SCHED_MF_GEAR_MASK      0x7U
#define SCHED_MF_PER_MOD        4
/* 6 个模块 x 4 bit = 24 bit, 高 8 bit 是预留位(脏数据要在 sanitize 里清掉) */
#define SCHED_MF_ALL_MASK       0x00FFFFFFU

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

/* 一个模块的 5 段窗口, 每段 32 bit */
typedef struct {
	uint32_t win[SCHED_WINDOW_COUNT];
} SchedModule;

struct Aliot_data {
  long long serverSendTime;                    // 阿里云时间戳
  uint8_t WorkMode;                            // 工作模式
  SchedModule modules[SCHED_MOD_COUNT];        // 6 个模块 × 5 段 × 4B = 120
  uint32_t module_flags;                       // 模块级: 每模块 4 bit(总开关+模块档位)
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

/* ==========================================================================
 * 访问器(全工程只此一份)
 * ========================================================================== */

static inline uint32_t sched_win_make(uint16_t start_min, uint16_t end_min, uint8_t gear, uint8_t days)
{
	return ((uint32_t)start_min & SCHED_WIN_START_MASK)
		 | (((uint32_t)end_min & SCHED_WIN_END_MASK) << SCHED_WIN_END_SHIFT)
		 | (((uint32_t)gear & SCHED_WIN_GEAR_MASK) << SCHED_WIN_GEAR_SHIFT)
		 | (((uint32_t)days & SCHED_WIN_DAYS_MASK) << SCHED_WIN_DAYS_SHIFT);
}

static inline uint16_t sched_win_start(uint32_t w)
{
	return (uint16_t)((w >> SCHED_WIN_START_SHIFT) & SCHED_WIN_START_MASK);
}

static inline uint16_t sched_win_end(uint32_t w)
{
	return (uint16_t)((w >> SCHED_WIN_END_SHIFT) & SCHED_WIN_END_MASK);
}

static inline uint8_t sched_win_gear(uint32_t w)
{
	return (uint8_t)((w >> SCHED_WIN_GEAR_SHIFT) & SCHED_WIN_GEAR_MASK);
}

static inline uint8_t sched_win_days(uint32_t w)
{
	return (uint8_t)((w >> SCHED_WIN_DAYS_SHIFT) & SCHED_WIN_DAYS_MASK);
}

/* 模块级: 总开关 */
static inline uint8_t sched_mod_on(const struct Aliot_data *d, uint8_t mod)
{
	uint32_t shift = (uint32_t)mod * SCHED_MF_PER_MOD;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return 0U;
	}
	return (uint8_t)((d->module_flags >> shift) & 0x1U);
}

static inline void sched_mod_set_on(struct Aliot_data *d, uint8_t mod, uint8_t on)
{
	uint32_t shift = (uint32_t)mod * SCHED_MF_PER_MOD;
	uint32_t bit;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return;
	}
	bit = 1UL << (shift + SCHED_MF_ON_SHIFT);
	if (on) {
		d->module_flags |= bit;
	} else {
		d->module_flags &= ~bit;
	}
}

/* 模块级: 模块档位(云端只有一个 Pump_gear/wave_gear, 解析时同步写进 5 段的 gear 位) */
static inline uint8_t sched_mod_gear(const struct Aliot_data *d, uint8_t mod)
{
	uint32_t shift = (uint32_t)mod * SCHED_MF_PER_MOD;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return 0U;
	}
	return (uint8_t)((d->module_flags >> (shift + SCHED_MF_GEAR_SHIFT)) & SCHED_MF_GEAR_MASK);
}

static inline void sched_mod_set_gear(struct Aliot_data *d, uint8_t mod, uint8_t gear)
{
	uint32_t shift;
	uint32_t mask;
	uint8_t i;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return;
	}
	shift = (uint32_t)mod * SCHED_MF_PER_MOD;
	mask = (uint32_t)SCHED_MF_GEAR_MASK << (shift + SCHED_MF_GEAR_SHIFT);
	d->module_flags = (d->module_flags & ~mask)
			| (((uint32_t)gear & SCHED_MF_GEAR_MASK) << (shift + SCHED_MF_GEAR_SHIFT));
	/* 段级 gear 位跟着模块级走.
	 * 云端目前只有一个模块级档位(Pump_gear/wave_gear), 段级 gear 是空位;
	 * 这里保持两处一致, 以后云端真下发段级档位时, 段里已经有一致的初值,
	 * 不会出现"模块显示 3 档、段里存 0 档"这种自相矛盾的状态. */
	for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
		uint32_t w = d->modules[mod].win[i];

		w = (w & ~((uint32_t)SCHED_WIN_GEAR_MASK << SCHED_WIN_GEAR_SHIFT))
			| (((uint32_t)gear & SCHED_WIN_GEAR_MASK) << SCHED_WIN_GEAR_SHIFT);
		d->modules[mod].win[i] = w;
	}
}

/* ---------------------------------------------------------------------------
 * 窗口判定(闭区间, 与 V3 量产逐分钟一致)
 *   段有效 = 段星期掩码 != 0 (一天都没选 = 该段关) 且 start != end (零长度)
 *   命中   = 该段星期掩码命中今天 且 now 在 [start, end] 内
 *   5 段任一命中即动作
 * ------------------------------------------------------------------------- */
static inline uint8_t sched_module_should_run(const struct Aliot_data *d, uint8_t mod,
											   int hour, int minute, uint8_t weekday_mask)
{
	int now = hour * 60 + minute;
	uint8_t i;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return 0U;
	}
	if (sched_mod_on(d, mod) == 0U) {
		return 0U;
	}
	for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
		uint32_t w = d->modules[mod].win[i];
		uint8_t days = sched_win_days(w);

		if (days == 0U) {
			continue;					/* 该段无效(星期一天都没选) */
		}
		if ((days & weekday_mask) == 0U) {
			continue;					/* 今天不在该段的星期里 */
		}
		if (sched_win_start(w) == sched_win_end(w)) {
			continue;					/* 零长度窗口 */
		}
		if (now >= (int)sched_win_start(w) && now <= (int)sched_win_end(w)) {
			return 1U;
		}
	}
	return 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* __ALIOT_DATA_TYPES_H */
