/**
 ******************************************************************************
 * @file    dev_cfg.h
 * @brief   设备配置(DeviceConfig): 运行时可下发 / 断电保持 / 可校验
 * @note    背景:
 *          以前"冲洗泵跑多久""排污泵等几秒""DC1 接的是冲洗泵还是排污泵"
 *          全部写死在 .c 里, 改一个数字就要重新烧一片; 三个机型(淡水有预埋 /
 *          淡水超滤魔方 / 海水)更是各编一份固件, 发版和定制都很重。
 *          本模块把这些"写死的东西"变成一张**配置表**:
 *
 *            - 一张表(dev_cfg_items)描述全部配置项: 名字 / 类型 / 范围 / 默认值
 *            - 运行时结构体 struct Dev_cfg: 执行器直接读字段, 无查表开销
 *            - Flash 里只存 **与默认值不同的项**(TLV, 按稳定数字 ID),
 *              所以加一个新配置项**不需要动 Flash 布局、不需要迁移**
 *            - 默认值 = 本文件落地前的那份写死值, 因此"没下发过配置"的设备
 *              行为与旧固件逐字节一致
 *
 *          设计约束:
 *            1) 本头文件只依赖 stdint.h —— 它会被 aliot_data_types.h 包含,
 *               而后者要能在主机侧(x86 gcc)单独编译做单元测试;
 *            2) 配置结构体只增不改: 追加字段不会移动已有字段的偏移;
 *            3) 所有值都必须落在 [min,max]: 落盘/开机/下发三条路径统一走
 *               dev_cfg_clamp_one(), 任何一条路径都不可能把越界值送进执行器。
 ******************************************************************************
 */
#ifndef __DEV_CFG_H
#define __DEV_CFG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 基础常量
 * ========================================================================== */

/* 配置 blob 在 struct Aliot_data 里占的字节数(见 aliot_data_types.h).
 * blob = 8 字节头 + TLV 列表; 只存"非默认值"的项.
 * ★ 512 是按最坏情况留的: 78 项全部改掉约 290 字节, 再留一倍余量给以后加的项。
 *   别为了省 Flash 压小它 —— 一旦现场整机定制存不下, 表现是"下发回 err,
 *   一部分配置生效一部分没生效", 比多占几百字节难查得多。
 * ★ 这个数字**进 Flash 布局**: 改它 -> sizeof(struct Aliot_data) 变 ->
 *   ALIOT_STORE_VERSION 必须 +1 并补迁移(见 aliot_data_store.h)。 */
#define DEV_CFG_BLOB_SIZE          512U

/* blob 头魔数 "DCFG" */
#define DEV_CFG_MAGIC              0x47464344UL
/* blob 布局版本: 只在新旧固件对**同一个 ID 的含义**理解不一致时才需要 +1.
 * 单纯追加新配置项不用改(解码按 ID 查表, 不认识的就跳过). */
#define DEV_CFG_LAYOUT             1U

/* ==========================================================================
 * 机型 (profile)
 * ========================================================================== */
#define DEV_PROFILE_FRESH_EMBEDDED 0U   /* 淡水有预埋   */
#define DEV_PROFILE_FRESH_CUBE     1U   /* 淡水超滤魔方 */
#define DEV_PROFILE_SALTWATER      2U   /* 海水有预埋   */
#define DEV_PROFILE_MAX            2U

/* ==========================================================================
 * DC 角色: 业务代码只说"我要开冲洗泵", 具体是第几个 DC 口由配置决定.
 * 0 = 该角色不接任何口(禁用), 1..9 = DC 口号 (9 = 杀菌灯通道)
 *
 * ★ 7/8 号口**不是"预留"**: 板上 DC7 接 Temp6、DC8 接 Temp5 —— 就是用户说的
 *   "自定义口 1 / 自定义口 2"(云端属性 Temp5/Temp6 + 各自的时间策略)。
 *   角色名按**驱动它的业务**命名; 早先 sys_config.h 写着"DC7/DC8 保留未使用"
 *   是过期注释, 实际是 Temp5.c / Temp6.c 直接写引脚 —— 现在它们也走角色层了。
 *   角色号与口号仍然一一对应(TEMP6=7->DC7, TEMP5=8->DC8), 所以默认映射不变。
 * ========================================================================== */
#define DEV_DC_ROLE_NONE            0U
#define DEV_DC_ROLE_RINSE_PUMP       1U   /* 冲洗泵 / 反冲洗泵     */
#define DEV_DC_ROLE_DRAINAGE_VALVE    2U   /* 强排电子球阀          */
#define DEV_DC_ROLE_DRAINAGE_PUMP     3U   /* 排污泵                */
#define DEV_DC_ROLE_BACKWATER_VALVE 4U   /* 回水电子球阀          */
#define DEV_DC_ROLE_REFILL_VALVE    5U   /* 补水电子球阀          */
#define DEV_DC_ROLE_FORCE_VALVE  6U   /* 反冲洗电子球阀        */
#define DEV_DC_ROLE_TEMP6           7U   /* 自定义口 1 = DC7, 由 Temp6 模块驱动 */
#define DEV_DC_ROLE_TEMP5           8U   /* 自定义口 2 = DC8, 由 Temp5 模块驱动 */
#define DEV_DC_ROLE_GERMICIDAL      9U   /* 杀菌灯                */
/* 困水仓(默认都不接 = 0; 配了口才启用对应逻辑) */
#define DEV_DC_ROLE_AGING_PUMP      10U  /* 困水泵 A              */
#define DEV_DC_ROLE_AGING_VALVE     11U  /* 困水阀 B(循环阀)      */
#define DEV_DC_ROLE_AGING_REFILL_VALVE 12U /* 补水阀(困水仓) C    */
#define DEV_DC_ROLE_COUNT           13U  /* 含 0 号占位           */
#define DEV_DC_PORT_MAX             9U

/* ==========================================================================
 * 水位传感器角色
 * ========================================================================== */
/* 四个水位角色: 配置一个角色 = 第几路 CGQ, 上报和判定都从这里走.
 * 默认: 清水仓=CGQ1, 过滤仓=CGQ2, 沉淀仓=CGQ3, 盐箱=0(不接) */
#define DEV_CGQ_ROLE_CLEAN_WATER    0U   /* 清水仓(补水/缺水判定)  */
#define DEV_CGQ_ROLE_FILTER         1U   /* 过滤仓(堵塞反冲洗)     */
#define DEV_CGQ_ROLE_SEDIMENT       2U   /* 沉淀仓                 */
#define DEV_CGQ_ROLE_SALT_TANK      3U   /* 盐箱(海水机型, 默认不接) */
#define DEV_CGQ_ROLE_AGING_TANK     4U   /* 困水仓水位 D(默认不接)   */
#define DEV_CGQ_ROLE_COUNT          5U

/* ==========================================================================
 * 功能位: 同一份固件靠它开关一整套业务(专属定制时不必裁代码)
 * ========================================================================== */
#define DEV_FEAT_AUTO_BACKWASH      (1U << 0)  /* 自动反冲洗(堵塞水位触发) */
#define DEV_FEAT_AUTO_REFILL        (1U << 1)  /* 自动补水                 */
#define DEV_FEAT_PERIODIC_RINSE     (1U << 2)  /* 定时冲洗(魔方/海水)      */
#define DEV_FEAT_PH_CHANGE_WATER    (1U << 3)  /* PH 触发自动换水          */
#define DEV_FEAT_CHANGE_WATER       (1U << 4)  /* 换水业务                 */
#define DEV_FEAT_DRAINAGE           (1U << 5)  /* 排污业务                 */
#define DEV_FEAT_WAVE_PUMP          (1U << 6)  /* 造浪泵                   */
#define DEV_FEAT_GERMICIDAL         (1U << 7)  /* 杀菌灯                   */
#define DEV_FEAT_FEED               (1U << 8)  /* 喂食器                   */
#define DEV_FEAT_LACK_WATER_GUARD   (1U << 9)  /* 缺水保护(泵仓水位)       */
#define DEV_FEAT_ALL_MASK           0x03FFU

/* ==========================================================================
 * 配置项类型
 * ========================================================================== */
#define DEV_CFG_T_U8                1U
#define DEV_CFG_T_U16               2U
#define DEV_CFG_T_U32               3U
#define DEV_CFG_T_BIT               4U   /* 写进 feat_mask 的某一位 */
#define DEV_CFG_T_ENUM              5U   /* U8 + 名字表(可用字符串下发) */

/* 配置项标志 */
#define DEV_CFG_F_READONLY          0x01U  /* 只读(本机固件信息, 下发会被拒) */
#define DEV_CFG_F_FACTORY           0x02U  /* 只允许本地 shell 改(产线/调试) */
#define DEV_CFG_F_DANGER            0x04U  /* 会影响接线/安全, 变更时打醒目日志 */
#define DEV_CFG_F_FEATBIT           0x08U  /* 这是 feat_mask 里的一位: 默认值按机型推 */
#define DEV_CFG_F_DISABLE_ON_BAD    0x10U  /* 数据越界时置 0(禁用), 而不是钳到边界 */

/* ==========================================================================
 * 运行时配置结构体
 *
 * ★ 只允许在末尾追加字段; 已有字段的名字/类型/顺序都不要动
 *   (偏移一变, 老固件解出来的就是错位数据).
 * ========================================================================== */
struct Dev_cfg
{
	/* ---- 头 ---- */
	uint32_t magic;              /* DEV_CFG_MAGIC */
	uint16_t layout;             /* DEV_CFG_LAYOUT */
	uint16_t rev;                /* 每次成功下发 +1, 云端据此判断"配置到没到" */

	/* ---- 机型 / 功能 ---- */
	uint8_t  profile;            /* DEV_PROFILE_* */
	uint8_t  ack_enable;         /* 下发后是否回执(1=回) */
	uint16_t feat_mask;          /* DEV_FEAT_* */

	/* ---- IO 映射 ---- */
	uint8_t  dc_map[DEV_DC_ROLE_COUNT];    /* 角色 -> DC 口号(0=不接) */
	uint8_t  cgq_map[DEV_CGQ_ROLE_COUNT];  /* 角色 -> CGQ 路号(1..8) */
	uint16_t cgq_inv_mask;                 /* bit0..7 = CGQ1..8 是否取反 */
	uint8_t  reserved_u8[2];

	/* ---- 冲洗 / 反冲洗(秒) ---- */
	uint16_t rinse_pump_sec;               /* 单次冲洗泵时长(云端没给时用它) */
	uint16_t backwash_interval_sec;        /* 排污泵 -> 冲洗泵 间隔 */
	uint16_t backwash_sewage_wait_sec;     /* 开阀 -> 开排污泵 等待 */
	uint16_t backwash_sewage_reon_sec;     /* 冲洗期间再开排污泵的时刻 */
	uint16_t backwash_tail_manual_sec;     /* 手动: 关冲洗泵后排污尾段 */
	uint16_t backwash_tail_auto_sec;       /* 自动: 关冲洗泵后排污尾段 */
	uint16_t backwash_valve_close_wait_sec;/* 关阀前等待 */
	uint16_t auto_rinse_interval_sec;      /* 定时冲洗间隔(魔方/海水) */
	uint16_t auto_rinse_max_sec;           /* 单次自动冲洗最长保护 */
	uint16_t manual_rinse_max_sec;         /* 单次手动冲洗最长保护 */
	uint16_t once_rinse_cooldown_sec;      /* 一次性冲洗冷却 */
	uint16_t auto_backwash_trigger_sec;    /* 堵塞水位持续多久触发自动反冲洗 */
	uint16_t auto_backwash_daily_max;      /* 每天最多几次 */
	uint16_t auto_backwash_min_interval_sec;/* 两次之间最小间隔 */
	uint16_t refill_low_confirm_sec;       /* 缺水确认(启动防抖) */
	uint16_t refill_high_confirm_sec;      /* 有水确认(停止防抖) */
	uint16_t refill_max_run_sec;           /* 补水最长保护 */
	uint16_t aging_refill_low_confirm_sec; /* 困水仓: 缺水持续多久才开补水阀 C */
	uint16_t aging_refill_high_confirm_sec;/* 困水仓: 有水持续多久才关补水阀 C */
	uint16_t aging_refill_max_run_sec;     /* 困水仓: 单次补水最长保护(超时关阀并锁存) */
	uint16_t rinse_pump_max_on_sec;        /* 冲洗泵单次最长通电(0=不限); 只在时长源头钳位, 不做全局闸门 */
	uint16_t rinse_pump_run_sec;           /* 冲洗泵间歇: 连续运行秒数(0=关闭间歇) */
	uint16_t rinse_pump_rest_sec;          /* 冲洗泵间歇: 休息秒数(0=关闭间歇) */
	uint16_t rinse_time_max_sec;           /* 冲洗时长上限(秒), 默认3600; 台架连夜测试可调大, 最大24h */

	/* ---- 换水(秒) ---- */
	uint16_t change_valve_wait_sec;        /* 开强排阀 -> 开排污泵 */
	uint16_t change_high_water_timeout_sec;/* 等不到高水位的兜底 */
	uint16_t change_pulse_start_sec;       /* 组合抽水阶段: 首次开冲洗泵时刻 */
	uint16_t change_pulse_period_sec;      /* 组合抽水阶段: 周期 */
	uint16_t change_pulse_on_sec;          /* 组合抽水阶段: 每周期开多久 */
	uint16_t change_short_threshold_sec;   /* 小于它走"短时模式" */
	uint16_t change_ph_trigger_sec;        /* PH 低于目标持续多久触发自动换水 */
	uint16_t change_circ_power_start;      /* 换水第 5 阶段: 循环泵起始功率(%) */
	uint16_t change_circ_power_step;       /* 换水第 5 阶段: 补水跟不上时每次加多少 */
	uint16_t change_circ_power_max;        /* 换水第 5 阶段: 加到这个功率为止 */
	uint16_t change_final_rinse_sec;       /* 最终冲洗 */
	uint16_t change_stage1_sec;            /* 排水第 1 段基础时长 */
	uint16_t change_second_div;            /* 第 2 段 = 总时间 / 它 */
	uint16_t change_flow_num;              /* 流量修正分子(旧泵->现泵) */
	uint16_t change_flow_den;              /* 流量修正分母 */
	uint16_t timing_percent_min;           /* 水质自适应时间下限(%) */
	uint16_t timing_percent_max;           /* 水质自适应时间上限(%) */
	uint16_t timing_jitter_pct;            /* 每段额外扰动(±%) */

	/* ---- 排污(秒) ---- */
	uint16_t drain_valve_wait_sec;         /* 开阀 -> 开排污泵 */
	uint16_t drain_settle_sec;             /* 关阀后稳定时间 */
	uint16_t sewage_drain_arm_ma;          /* 抽空判定: 高于此电流算"在抽" */
	uint16_t sewage_drain_off_ma;          /* 抽空判定: 低于此电流算"停了一下" */
	uint16_t sewage_drain_cycles;          /* 抽空判定: 几次循环 */
	uint16_t sewage_drain_min_sec;         /* 抽空判定: 至少抽多久 */
	uint16_t sewage_drain_stall_sec;       /* 命令开但没电流多久判"泵停了" */

	/* ---- 循环泵 / 通用(毫秒或秒, 见名字) ---- */
	uint16_t pump_valve_delay_ms;          /* 开回水阀 -> 开循环泵 */
	uint16_t pump_lack_guard_sec;          /* 缺水持续多久才停泵 */
	uint16_t pump_gear_offset;             /* 档位功率: power = offset + gear*step */
	uint16_t pump_gear_step;
	uint16_t waterlevel_report_sec;        /* 水位持续时长上报周期 */
	uint16_t feed_pump_protect_sec;        /* 喂食时循环泵保护时长 */

	/* ---- 保留区: 以后加字段从这里往后追加即可 ---- */
	uint16_t reserved_tail;
};

/* ==========================================================================
 * 配置项描述(表驱动: 校验/回执/回读/落盘全靠它)
 * ========================================================================== */
struct Dev_cfg_item
{
	const char *key;         /* JSON 路径, 如 "times.rinse_pump_sec" */
	const char *alias;       /* 可选的短名字(不带前缀也能匹配), 可为 0 */
	uint16_t    id;          /* Flash TLV 里的稳定数字 ID, 永不复用 */
	uint16_t    offset;      /* 在 struct Dev_cfg 里的字节偏移 */
	uint16_t    min;         /* 下限(含) */
	uint16_t    max;         /* 上限(含) */
	uint16_t    def;         /* 默认值(等于本文件落地前的写死值) */
	uint8_t     type;        /* DEV_CFG_T_* */
	uint8_t     flags;       /* DEV_CFG_F_* */
	uint8_t     bit;         /* DEV_CFG_T_BIT 时: 写进 feat_mask 的哪一位 */
	uint8_t     pad;         /* 对齐占位 */
};

extern const struct Dev_cfg_item dev_cfg_items[];
extern const uint16_t dev_cfg_item_count;
extern const uint32_t dev_cfg_struct_size;

/* ==========================================================================
 * 纯逻辑接口(主机侧可测, 不依赖 RT-Thread / Flash)
 * ========================================================================== */

/* 出厂默认值(= 旧固件写死的那份), 按编译时的 SYS_TYPE_* 决定 profile 与功能位 */
void dev_cfg_load_defaults(struct Dev_cfg *cfg);

/* 逐项钳位 + 交叉校验(dc_map 不许重复、角色不许越界、功能位不许有未知位).
 * 任何来源(Flash / 下发 / 默认值)的数据进执行器之前都必须过这里。
 * 返回被修正的项数。 */
uint16_t dev_cfg_sanitize(struct Dev_cfg *cfg);

/* 把 cfg 编码成 blob(只写与默认值不同的项). 返回实际长度, <0 = 放不下. */
int dev_cfg_encode(const struct Dev_cfg *cfg, uint8_t *blob, uint16_t blob_size);

/* 从 blob 解码(先铺默认值, 再按 TLV 覆盖). 返回 1=成功, 0=blob 无效(已铺默认值). */
uint8_t dev_cfg_decode(const uint8_t *blob, uint16_t blob_size, struct Dev_cfg *cfg);

/* 按 key / alias 找配置项, 找不到返回 0 */
const struct Dev_cfg_item *dev_cfg_find_item(const char *key);

/* 读一项的当前值(统一成 uint32 返回) */
uint32_t dev_cfg_item_get(const struct Dev_cfg *cfg, const struct Dev_cfg_item *item);

/* 写一项(自带类型/范围校验). 返回 0=成功, <0 = 非法 */
int dev_cfg_item_set(struct Dev_cfg *cfg, const struct Dev_cfg_item *item, uint32_t value);

/* 枚举项的名字表(可为 0). 用于 "profile":"fresh_cube" 这种字符串下发 */
const char *dev_cfg_item_name(const struct Dev_cfg_item *item, uint32_t value);
int dev_cfg_item_value(const struct Dev_cfg_item *item, const char *name, uint32_t *out);

/* 某一项的出厂默认值(功能位/机型是推出来的, 不是表里写死的) */
uint32_t dev_cfg_default_of(const struct Dev_cfg_item *item);

/* ==========================================================================
 * 运行时接口(实现在 dev_cfg_store.c: 依赖 Flash / RT-Thread / cJSON)
 * ========================================================================== */

struct cJSON;		/* 前向声明, 避免本头文件把 cJSON 传染给所有人 */

/* 当前生效配置. **永远不为 0**: 开机配置还没从 Flash 读出来时返回出厂默认值,
 * 所以执行器任何时候读都不会拿到"全 0 的时间/通道". */
const struct Dev_cfg *dev_cfg(void);

/* 功能位是否打开 */
static inline uint8_t dev_cfg_feat(uint16_t bit)
{
	return ((dev_cfg()->feat_mask & bit) != 0U) ? 1U : 0U;
}

/* 本固件编译时选的机型(与配置里的 profile 对照用) */
uint8_t dev_cfg_build_profile(void);
const char *dev_cfg_profile_name(uint8_t profile);

/* 开机: 铺出厂默认值(幂等, INIT_BOARD_EXPORT 级别调用) */
void dev_cfg_boot_init(void);
/* 开机: 从 aliot_data.dev_cfg_blob 解出生效配置(read_aiot_data 之后调用) */
void dev_cfg_load_from_aliot(void);

/* 云端/蓝牙下发入口: value 是 params.DeviceConfig 的值(对象或 JSON 字符串).
 * local=1 表示本机命令(允许改 factory-only 项). 返回 0 = 已生效. */
/* 主动上报当前配置(联网时调一次; 与 {"read":1} 的回读同格式) */
void dev_cfg_report_now(void);

int dev_cfg_handle_property(struct cJSON *value, uint8_t local);

/* 与出厂默认不同的项数 */
uint16_t dev_cfg_custom_count(const struct Dev_cfg *cfg);
/* 把"与默认不同"的项拼成 JSON(回读用). 返回长度, <0 = 缓冲不够 */
int dev_cfg_build_json(const struct Dev_cfg *cfg, char *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __DEV_CFG_H */
