/**
 ******************************************************************************
 * @file    aliot_data_types.h
 * @brief   云端物模型数据结构定义
 * @note    独立成一个"只依赖 stdint/stdbool"的头文件, 目的: 让 Flash 存取/迁移
 *          逻辑可以在主机侧(x86 gcc)编译并做单元测试 —— 迁移逻辑最容易出错,
 *          必须能被自动化验证.
 *
 *          ================= 内部存储: 每段 32 bit 打包 =================
 *            bit0-10   起始分钟 0-1439
 *            bit11-21  结束分钟 0-1439
 *            bit22-24  段级档位 0-7  (0 = 继承模块级档位)
 *            bit25-31  段级星期掩码 bit0-6, 0 = 该段无效(一天都不执行)
 *            每段自带"开关/星期/档位", 所以清掉某一段不会牵连别的段.
 *
 *          ================= 模块级: 6 个模块共 24 bit =================
 *            打包进 1 个 uint32, 每模块 4 bit: bit0 总开关, bit1-3 模块级档位
 *
 *          ============ 外部(云端)time_param: 两套格式并存 ============
 *            老格式(云端现行): start(12) | end(12)<<12        -> 值恒 < 2^24
 *            新格式(将来切换): start(11) | end(11)<<11
 *                               | gear(3)<<22 | days(7)<<25
 *                               days != 0 的有效段 -> 值恒 >= 2^25
 *
 *            判别表(sched_tp_classify, 全工程唯一一份):
 *              tp == 0              -> 空段(两套格式含义一致)
 *              0 < tp < 2^24        -> 老格式
 *              2^24 <= tp < 2^25    -> 死区: 既不是合法老格式, 也不满足新格式
 *                                      days != 0 -> 非法, 拒绝 + 不回执
 *              tp >= 2^25           -> 新格式
 *
 *            ★★ 云端必须遵守的约定(设备侧无法弥补, 只能靠约定):
 *               新格式里"关掉的段"一律下发 0, 不要下发
 *               "days = 0 但还带窗口/档位"的值 —— 那类值落在老格式区间,
 *               设备无法把它和合法的老格式值区分开(会解出乱掉的窗口).
 *
 *            设备侧守得住的三条不变式:
 *              1) 存下来的段字: days == 0 时段级档位恒为 0(清段连带清档位);
 *                 days != 0 时段字一定是合法新格式值(可被再次判别);
 *              2) 设备回执一律还原成老格式(12 bit 打包), 永远不会产出歧义值;
 *              3) 死区 [2^24, 2^25) 的值一律拒绝, 不回执.
 *
 *          窗口判定: 闭区间 [start, end]; start == end 是空窗口; start > end 解析层拒绝.
 *          对外(云端)物模型层一个字节没动: 属性名/条数/类型/回执结构全部不变.
 ******************************************************************************
 */
#ifndef __ALIOT_DATA_TYPES_H
#define __ALIOT_DATA_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "dev_cfg.h"      /* struct Dev_cfg / DEV_CFG_BLOB_SIZE / DEV_CFG_MAGIC */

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

/* 合法分钟上限(一天 1440 分钟, 00:00 ~ 23:59) */
#define SCHED_MINUTE_MAX  1439U
/* 合法星期掩码上限(Week[8] 只用 bit0-6, bit7 永远匹配不上任何一天) */
#define SCHED_DAYS_MAX    0x7FU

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

/* ---- 外部 time_param 的两套格式 ---- */
/* 老格式值域上界(不含): 12 bit start + 12 bit end -> 值恒 < 2^24 */
#define SCHED_TP_OLD_LIMIT      0x01000000UL
/* 新格式有效段值域下界: days != 0 占 bit25-31 -> 值恒 >= 2^25 */
#define SCHED_TP_NEW_MIN        0x02000000UL

/* 格式分类 */
#define SCHED_TP_FMT_OLD        1U   /* 老格式: start(12) | end(12)<<12 */
#define SCHED_TP_FMT_NEW        2U   /* 新格式: start(11) | end(11) | gear(3) | days(7) */
#define SCHED_TP_FMT_ILLEGAL    3U   /* 落在判别死区 -> 拒绝 */

/* 解包结果码 */
#define SCHED_TP_OK             0U
#define SCHED_TP_ERR_RANGE      1U   /* 分钟越界(> 1439) */
#define SCHED_TP_ERR_ORDER      2U   /* start > end(配错) */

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
  /* ===== v4 追加: 设备配置(可下发/断电保持) =====
   * ★ 存的是 dev_cfg.c 的 TLV blob, 不是结构体本身:
   *     1) 以后加配置项只需要改 dev_cfg 的项表, 不必再动 Flash 布局;
   *     2) blob 里带魔数 + 版本, 读不出来就走"出厂默认"(= 旧固件写死的那份),
   *        所以老设备升级上来行为不变.
   * ★ 它随策略记录一起原子落盘(同一条记录、同一个 CRC), 见 aliot_data_store.h. */
  /* 困水仓(2026-12): 只占 reserved_pad 的 7 字节, 结构体大小和 blob 偏移都不变,
 * 所以不需要升 ALIOT_STORE_VERSION —— 老记录里这 7 字节是 0, 正好是"困水仓不启用"的默认值。
 * 注意: pad 起始偏移是奇数, 先放 1 字节占位再放 u16, 否则编译器插对齐字节会让 blob 偏移变成 193 */
uint8_t  pad_align0;                /* 对齐占位(奇数偏移) */
uint16_t aging_of_water;            /* 上报: 困水仓缺水秒数 */
uint8_t  aging_pump;                /* 云端: 困水仓总闸(1=启用) */
uint8_t  aging_refill;              /* 上报: 困水仓正在补水(1=C 开) */
uint8_t  smart_force;               /* 云端: 智能强排换水 */
uint8_t  reserved_pad[1];           /* 剩余对齐占位: 让 blob 正好落在 192 字节边界 */
  uint8_t dev_cfg_blob[DEV_CFG_BLOB_SIZE];
};

/* ==========================================================================
 * 段字访问器(全工程只此一份)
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

/* ==========================================================================
 * 外部 time_param 的格式判别与解包(全工程只此一份)
 * ========================================================================== */

/* 判定一个外部 time_param 属于哪套格式.
 * 判别只发生在"收到云端下发"的时候, 存下来的段字不会被再次派发. */
static inline uint8_t sched_tp_classify(uint32_t tp)
{
	if (tp == 0U) {
		/* 两套格式都表示"这一段空着", 按老格式解出来就是 start=end=0 */
		return SCHED_TP_FMT_OLD;
	}
	if (tp >= SCHED_TP_NEW_MIN) {
		/* days 占 bit25-31, 非零就一定 >= 2^25 */
		return SCHED_TP_FMT_NEW;
	}
	if (tp < SCHED_TP_OLD_LIMIT) {
		return SCHED_TP_FMT_OLD;
	}
	/* 死区: 既不是合法老格式(老格式值恒 < 2^24), 也不满足新格式 days != 0 */
	return SCHED_TP_FMT_ILLEGAL;
}

/* 老格式解包: start(12) | end(12)<<12 -> 内部存 11 bit.
 * 返回 SCHED_TP_OK / _ERR_RANGE / _ERR_ORDER.
 * 注意: 老格式没有段级星期/档位, 星期用云端那一份 days_mask, 段级档位=0(继承模块级). */
static inline uint8_t sched_tp_decode_old(uint32_t tp, uint16_t *start_min, uint16_t *end_min)
{
	uint32_t s = tp & 0xFFFU;
	uint32_t e = (tp >> 12) & 0xFFFU;

	if (s > SCHED_MINUTE_MAX || e > SCHED_MINUTE_MAX) {
		/* 12bit 分钟字段越界(>1439). 例如 0x0FFFF000 = 起始 0 + 结束 4095,
		 * 执行器 current>=start && current<=end 恒真 = 全天开, 高危输入. */
		return SCHED_TP_ERR_RANGE;
	}
	if (s > e) {
		/* 起始 > 结束: 分钟区间恒不匹配, 属于配错(跨午夜请拆两段) */
		return SCHED_TP_ERR_ORDER;
	}
	*start_min = (uint16_t)s;
	*end_min = (uint16_t)e;
	return SCHED_TP_OK;
}

/* 新格式解包: start(11) | end(11)<<11 | gear(3)<<22 | days(7)<<25
 * 返回 SCHED_TP_OK / _ERR_RANGE / _ERR_ORDER.
 * 调用方只会在 classify 判成 NEW 时调它, 此时 days 一定非零. */
static inline uint8_t sched_tp_decode_new(uint32_t tp, uint16_t *start_min, uint16_t *end_min,
										  uint8_t *gear, uint8_t *days)
{
	uint16_t s = (uint16_t)((tp >> SCHED_WIN_START_SHIFT) & SCHED_WIN_START_MASK);
	uint16_t e = (uint16_t)((tp >> SCHED_WIN_END_SHIFT) & SCHED_WIN_END_MASK);
	uint8_t g = (uint8_t)((tp >> SCHED_WIN_GEAR_SHIFT) & SCHED_WIN_GEAR_MASK);
	uint8_t d = (uint8_t)((tp >> SCHED_WIN_DAYS_SHIFT) & SCHED_WIN_DAYS_MASK);

	if (s > SCHED_MINUTE_MAX || e > SCHED_MINUTE_MAX) {
		return SCHED_TP_ERR_RANGE;
	}
	if (s > e) {
		return SCHED_TP_ERR_ORDER;
	}
	if (d == 0U) {
		/* 不变式: 新格式里关掉的段一律下发 0.
		 * 收到"days=0 却还带窗口/档位"的值属于破坏约定, 拒绝. */
		return SCHED_TP_ERR_ORDER;
	}
	*start_min = s;
	*end_min = e;
	*gear = g;
	*days = d;
	return SCHED_TP_OK;
}

/* ==========================================================================
 * 模块级访问器
 * ========================================================================== */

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

/* 模块级: 模块档位(云端只有一个 Pump_gear/wave_gear) */
static inline uint8_t sched_mod_gear(const struct Aliot_data *d, uint8_t mod)
{
	uint32_t shift = (uint32_t)mod * SCHED_MF_PER_MOD;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return 0U;
	}
	return (uint8_t)((d->module_flags >> (shift + SCHED_MF_GEAR_SHIFT)) & SCHED_MF_GEAR_MASK);
}

/* 写模块级档位. 注意: **不写进 5 段的 gear 位**.
 * 段级 gear 的语义是"0 = 继承模块级, 非 0 = 段级覆盖".
 * 如果这里把模块级档位同步进 5 段, 段级 gear 就永远不可能是 0,
 * "继承"这个语义就没了, 将来云端下发段级档位也会被模块级改动冲掉. */
static inline void sched_mod_set_gear(struct Aliot_data *d, uint8_t mod, uint8_t gear)
{
	uint32_t shift;
	uint32_t mask;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return;
	}
	shift = (uint32_t)mod * SCHED_MF_PER_MOD;
	mask = (uint32_t)SCHED_MF_GEAR_MASK << (shift + SCHED_MF_GEAR_SHIFT);
	d->module_flags = (d->module_flags & ~mask)
			| (((uint32_t)gear & SCHED_MF_GEAR_MASK) << (shift + SCHED_MF_GEAR_SHIFT));
}

/* ==========================================================================
 * 窗口判定(闭区间, 与 V3 量产逐分钟一致)
 *   段有效 = 段星期掩码 != 0 (一天都没选 = 该段关) 且 start != end (零长度)
 *   命中   = 该段星期掩码命中今天 且 now 在 [start, end] 内
 *   5 段任一命中即动作; 多段同时命中取段号最小的那段(确定性)
 * ------------------------------------------------------------------------- */
static inline uint8_t sched_module_hit_segment(const struct Aliot_data *d, uint8_t mod,
												int hour, int minute, uint8_t weekday_mask)
{
	int now = hour * 60 + minute;
	uint8_t i;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return 0xFFU;
	}
	if (sched_mod_on(d, mod) == 0U) {
		return 0xFFU;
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
			return i;
		}
	}
	return 0xFFU;
}

static inline uint8_t sched_module_should_run(const struct Aliot_data *d, uint8_t mod,
											   int hour, int minute, uint8_t weekday_mask)
{
	return (sched_module_hit_segment(d, mod, hour, minute, weekday_mask) != 0xFFU) ? 1U : 0U;
}

/* 档位解析: 段级 gear != 0 -> 用段级; 段级 gear == 0 -> 继承模块级档位.
 * 云端目前还没有段级档位字段, 所以 5 段的 gear 都是 0 -> 全部继承模块级,
 * 行为与"只有模块级档位"的量产固件完全一致.
 * 将来云端加了段级档位字段, 执行器只要把"读模块级档位"换成这个函数即可. */
static inline uint8_t sched_module_gear(const struct Aliot_data *d, uint8_t mod,
										int hour, int minute, uint8_t weekday_mask)
{
	uint8_t seg = sched_module_hit_segment(d, mod, hour, minute, weekday_mask);
	uint8_t g;

	if (seg == 0xFFU) {
		return 0U;
	}
	g = sched_win_gear(d->modules[mod].win[seg]);
	if (g != 0U) {
		return g;
	}
	return sched_mod_gear(d, mod);
}

#ifdef __cplusplus
}
#endif

#endif /* __ALIOT_DATA_TYPES_H */
