/**
 ******************************************************************************
 * @file    dev_cfg.c
 * @brief   设备配置: 表驱动默认值 / 校验 / TLV 编解码 (纯逻辑, 主机侧可测)
 * @note    本文件**不依赖** RT-Thread / HAL / Flash, 只依赖 stdint + stddef,
 *          因此 tools/tests/dev_cfg 可以直接在 x86 上把它编进来跑单测。
 *          Flash 读写、云端回执、shell 命令都在 dev_cfg_store.c。
 *
 *          三件事必须同时成立, 否则"可配置"就是灾难:
 *            1) 默认值 == 旧固件写死的值   -> 没下发过的设备行为不变
 *            2) 所有写入都要过范围校验     -> 云端一个手滑不能把阀门设成常开
 *            3) Flash 只存"与默认值不同的项" -> 以后加配置项不用迁移
 ******************************************************************************
 */
#include "dev_cfg.h"

#include <stddef.h>
#include <string.h>

#ifdef DEV_CFG_HOST_TEST
/* 主机侧单测: 不引入 HAL / RT-Thread, 由测试脚本用 -D 指定 SYS_TYPE_* */
#else
#include "sys_config.h"     /* SYS_TYPE_* 的唯一权威来源 */
#endif

/* ==========================================================================
 * 编译期机型 -> 默认 profile / 默认功能位
 * ========================================================================== */
#if defined(SYS_TYPE_FRESH_CUBE)
#define DEV_CFG_BUILD_PROFILE   DEV_PROFILE_FRESH_CUBE
#elif defined(SYS_TYPE_SALTWATER)
#define DEV_CFG_BUILD_PROFILE   DEV_PROFILE_SALTWATER
#else
#define DEV_CFG_BUILD_PROFILE   DEV_PROFILE_FRESH_EMBEDDED
#endif

/* 各机型的"出厂功能集". 执行器靠 feat_mask 判断某套业务要不要跑;
 * 专属定制时可以用配置单独关掉其中任意一项, 不必再裁代码. */
static uint16_t dev_cfg_profile_feat_mask(uint8_t profile)
{
	switch (profile) {
	case DEV_PROFILE_FRESH_CUBE:
	case DEV_PROFILE_SALTWATER:
		/* 无预埋/海水: 只有"定时冲洗", 没有堵塞触发的反冲洗和 PH 自动换水 */
		return (uint16_t)(DEV_FEAT_PERIODIC_RINSE | DEV_FEAT_AUTO_REFILL
						| DEV_FEAT_CHANGE_WATER | DEV_FEAT_DRAINAGE
						| DEV_FEAT_WAVE_PUMP | DEV_FEAT_GERMICIDAL
						| DEV_FEAT_FEED | DEV_FEAT_LACK_WATER_GUARD);
	default:
		/* 淡水有预埋: 堵塞触发自动反冲洗 + PH 触发自动换水 */
		return (uint16_t)(DEV_FEAT_AUTO_BACKWASH | DEV_FEAT_AUTO_REFILL
						| DEV_FEAT_PH_CHANGE_WATER | DEV_FEAT_CHANGE_WATER
						| DEV_FEAT_DRAINAGE | DEV_FEAT_WAVE_PUMP
						| DEV_FEAT_GERMICIDAL | DEV_FEAT_FEED
						| DEV_FEAT_LACK_WATER_GUARD);
	}
}

/* ==========================================================================
 * 配置项表 —— **本文件唯一需要改的地方**
 *
 * 加一个新的可配置项:
 *   1) 在 dev_cfg.h 的 struct Dev_cfg 末尾加字段
 *   2) 在下面表里加一行(给一个**新的、永不复用**的 id)
 *   执行器里读 dev_cfg()->xxx 即可, Flash 布局与旧设备都不用动。
 *
 * id 分段: 0x00xx 元信息 / 0x001x DC 映射 / 0x002x 传感器 / 0x01xx 时间参数
 * ========================================================================== */
#define CFG_U8(key, alias, id, field, lo, hi, def) \
	{ (key), (alias), (id), (uint16_t)offsetof(struct Dev_cfg, field), \
	  (lo), (hi), (def), DEV_CFG_T_U8, 0U, 0U, 0U }

#define CFG_U16(key, alias, id, field, lo, hi, def) \
	{ (key), (alias), (id), (uint16_t)offsetof(struct Dev_cfg, field), \
	  (lo), (hi), (def), DEV_CFG_T_U16, 0U, 0U, 0U }

#define CFG_FEATBIT(key, alias, id, field, which) \
	{ (key), (alias), (id), (uint16_t)offsetof(struct Dev_cfg, field), \
	  0U, 1U, 0U, DEV_CFG_T_BIT, DEV_CFG_F_FEATBIT, (which), 0U }

#define CFG_BIT(key, alias, id, field, which, def) \
	{ (key), (alias), (id), (uint16_t)offsetof(struct Dev_cfg, field), \
	  0U, 1U, (def), DEV_CFG_T_BIT, 0U, (which), 0U }

#define CFG_DC(role, key, alias) \
	{ (key), (alias), (uint16_t)(0x0010U + (role)), \
	  (uint16_t)(offsetof(struct Dev_cfg, dc_map) + (role)), \
	  0U, DEV_DC_PORT_MAX, (role), DEV_CFG_T_U8, (DEV_CFG_F_DANGER | DEV_CFG_F_DISABLE_ON_BAD), 0U, 0U }

/* 同 CFG_DC, 但默认值 0 = 不接(新功能不能改变老机器的默认行为) */
#define CFG_DC0(role, key, alias) \
	{ (key), (alias), (uint16_t)(0x0010U + (role)), \
	  (uint16_t)(offsetof(struct Dev_cfg, dc_map) + (role)), \
	  0U, DEV_DC_PORT_MAX, 0U, DEV_CFG_T_U8, (DEV_CFG_F_DANGER | DEV_CFG_F_DISABLE_ON_BAD), 0U, 0U }
/* 0 = 这个仓没接传感器(可选); 1..8 = 接第几路 CGQ */
#define CFG_CGQ(role, key, alias, def) \
	{ (key), (alias), (uint16_t)(0x0020U + (role)), \
	  (uint16_t)(offsetof(struct Dev_cfg, cgq_map) + (role)), \
	  0U, 8U, (def), DEV_CFG_T_U8, (DEV_CFG_F_DANGER | DEV_CFG_F_DISABLE_ON_BAD), 0U, 0U }

const struct Dev_cfg_item dev_cfg_items[] = {
	/* ---------------- 元信息 ---------------- */
	{ "profile", 0, 0x0001U, (uint16_t)offsetof(struct Dev_cfg, profile),
	  0U, DEV_PROFILE_MAX, DEV_CFG_BUILD_PROFILE, DEV_CFG_T_ENUM, DEV_CFG_F_DANGER, 0U, 0U },
	{ "ack_enable", 0, 0x0002U, (uint16_t)offsetof(struct Dev_cfg, ack_enable),
	  0U, 1U, 1U, DEV_CFG_T_U8, 0U, 0U, 0U },
	{ "feat_mask", 0, 0x0003U, (uint16_t)offsetof(struct Dev_cfg, feat_mask),
	  0U, DEV_FEAT_ALL_MASK, 0U, DEV_CFG_T_U16, DEV_CFG_F_DANGER, 0U, 0U },

	/* ---------------- 功能位(可单独开关) ---------------- */
	CFG_FEATBIT("feat.auto_backwash", "auto_backwash", 0x0004U, feat_mask, 0U),
	CFG_FEATBIT("feat.auto_refill", "auto_refill", 0x0005U, feat_mask, 1U),
	CFG_FEATBIT("feat.periodic_rinse", "periodic_rinse", 0x0006U, feat_mask, 2U),
	CFG_FEATBIT("feat.ph_change_water", "ph_change_water", 0x0007U, feat_mask, 3U),
	CFG_FEATBIT("feat.change_water", "change_water", 0x0008U, feat_mask, 4U),
	CFG_FEATBIT("feat.drainage", "drainage", 0x0009U, feat_mask, 5U),
	CFG_FEATBIT("feat.wave_pump", "wave_pump", 0x000AU, feat_mask, 6U),
	CFG_FEATBIT("feat.germicidal", "germicidal", 0x000BU, feat_mask, 7U),
	CFG_FEATBIT("feat.feed", "feed", 0x000CU, feat_mask, 8U),
	CFG_FEATBIT("feat.lack_water_guard", "lack_water_guard", 0x000DU, feat_mask, 9U),

	/* ---------------- DC 口分配(角色 -> 第几路) ---------------- */
	CFG_DC(DEV_DC_ROLE_RINSE_PUMP, "io.rinse_pump", "rinse_pump"),
	CFG_DC(DEV_DC_ROLE_DRAINAGE_VALVE, "io.drainage_valve", "drainage_valve"),
	CFG_DC(DEV_DC_ROLE_DRAINAGE_PUMP, "io.drainage_pump", "drainage_pump"),
	CFG_DC(DEV_DC_ROLE_BACKWATER_VALVE, "io.backwater_valve", "backwater_valve"),
	CFG_DC(DEV_DC_ROLE_REFILL_VALVE, "io.refill_valve", "refill_valve"),
	CFG_DC(DEV_DC_ROLE_FORCE_VALVE, "io.force_valve", "force_valve"),
	/* 自定义口 1/2: DC7 = Temp6, DC8 = Temp5(角色号==口号, 默认映射不变) */
	CFG_DC(DEV_DC_ROLE_TEMP6, "io.temp6", "aux1"),
	CFG_DC(DEV_DC_ROLE_TEMP5, "io.temp5", "aux2"),
	CFG_DC(DEV_DC_ROLE_GERMICIDAL, "io.germicidal", "dc_germicidal"),
	/* 困水仓: 默认 0(不接), 配了口才启用对应逻辑 */
	CFG_DC0(DEV_DC_ROLE_AGING_PUMP, "io.aging_pump", "aging_pump"),
	CFG_DC0(DEV_DC_ROLE_AGING_VALVE, "io.aging_valve", "aging_valve"),
	CFG_DC0(DEV_DC_ROLE_AGING_REFILL_VALVE, "io.aging_refill_valve", "aging_refill_valve"),

	/* ---------------- 水位传感器 ---------------- */
	CFG_CGQ(DEV_CGQ_ROLE_CLEAN_WATER, "sensor.clean_water", 0, 1U),
	CFG_CGQ(DEV_CGQ_ROLE_FILTER, "sensor.filter", "filter", 2U),
	CFG_CGQ(DEV_CGQ_ROLE_SEDIMENT, "sensor.sediment", "sediment", 3U),
	/* 困水仓水位 D: 默认 0 = 没接 */
	{ "sensor.aging_tank", "aging_tank", 0x0024U,
	  (uint16_t)(offsetof(struct Dev_cfg, cgq_map) + DEV_CGQ_ROLE_AGING_TANK),
	  0U, 8U, 0U, DEV_CFG_T_U8, (DEV_CFG_F_DANGER | DEV_CFG_F_DISABLE_ON_BAD), 0U, 0U },
	/* 盐箱: 允许 0 = 没接(淡水机型默认), 接了就配 1..8; id 用 0x0028, 不要和掩码 0x0023 撞 */
	{ "sensor.salt_tank", "salt_tank", 0x0028U,
	  (uint16_t)(offsetof(struct Dev_cfg, cgq_map) + DEV_CGQ_ROLE_SALT_TANK),
	  0U, 8U, 0U, DEV_CFG_T_U8, (DEV_CFG_F_DANGER | DEV_CFG_F_DISABLE_ON_BAD), 0U, 0U },
	{ "sensor.cgq_invert_mask", "cgq_invert_mask", 0x0023U,
	  (uint16_t)offsetof(struct Dev_cfg, cgq_inv_mask),
	  0U, 0xFFU, 0x0FU, DEV_CFG_T_U16, DEV_CFG_F_DANGER, 0U, 0U },


	/* ---------------- 冲洗 / 反冲洗 ---------------- */
	CFG_U16("times.rinse_pump_sec", "rinse_pump_sec", 0x0100U, rinse_pump_sec, 1U, 3600U, 30U),
	CFG_U16("times.backwash_interval_sec", "backwash_interval_sec", 0x0101U, backwash_interval_sec, 0U, 3600U, 120U),
	CFG_U16("times.backwash_sewage_wait_sec", "backwash_sewage_wait_sec", 0x0102U, backwash_sewage_wait_sec, 0U, 600U, 5U),
	CFG_U16("times.backwash_sewage_reon_sec", "backwash_sewage_reon_sec", 0x0103U, backwash_sewage_reon_sec, 0U, 600U, 5U),
	CFG_U16("times.backwash_tail_manual_sec", "backwash_tail_manual_sec", 0x0104U, backwash_tail_manual_sec, 0U, 3600U, 30U),
	CFG_U16("times.backwash_tail_auto_sec", "backwash_tail_auto_sec", 0x0105U, backwash_tail_auto_sec, 0U, 3600U, 60U),
	CFG_U16("times.backwash_valve_close_wait_sec", "backwash_valve_close_wait_sec", 0x0106U, backwash_valve_close_wait_sec, 0U, 600U, 5U),
	CFG_U16("times.auto_rinse_interval_sec", "auto_rinse_interval_sec", 0x0107U, auto_rinse_interval_sec, 1U, 60000U, 300U),
	CFG_U16("times.auto_rinse_max_sec", "auto_rinse_max_sec", 0x0108U, auto_rinse_max_sec, 1U, 60000U, 600U),
	CFG_U16("times.manual_rinse_max_sec", "manual_rinse_max_sec", 0x0109U, manual_rinse_max_sec, 1U, 60000U, 600U),
	CFG_U16("times.once_rinse_cooldown_sec", "once_rinse_cooldown_sec", 0x010AU, once_rinse_cooldown_sec, 0U, 3600U, 10U),
	CFG_U16("times.auto_backwash_trigger_sec", "auto_backwash_trigger_sec", 0x010BU, auto_backwash_trigger_sec, 1U, 3600U, 30U),
	CFG_U16("times.auto_backwash_daily_max", "auto_backwash_daily_max", 0x010CU, auto_backwash_daily_max, 0U, 50U, 2U),
	CFG_U16("times.auto_backwash_min_interval_sec", "auto_backwash_min_interval_sec", 0x010DU, auto_backwash_min_interval_sec, 0U, 60000U, 21600U),
	CFG_U16("times.refill_low_confirm_sec", "refill_low_confirm_sec", 0x010EU, refill_low_confirm_sec, 0U, 600U, 15U),
	CFG_U16("times.refill_high_confirm_sec", "refill_high_confirm_sec", 0x010FU, refill_high_confirm_sec, 0U, 600U, 30U),
	CFG_U16("times.refill_max_run_sec", "refill_max_run_sec", 0x0110U, refill_max_run_sec, 1U, 60000U, 1800U),
	CFG_U16("times.aging_refill_low_confirm_sec", "aging_refill_low_confirm_sec", 0x0111U, aging_refill_low_confirm_sec, 0U, 600U, 10U),
	CFG_U16("times.aging_refill_high_confirm_sec", "aging_refill_high_confirm_sec", 0x0112U, aging_refill_high_confirm_sec, 0U, 600U, 10U),
	CFG_U16("times.aging_refill_max_run_sec", "aging_refill_max_run_sec", 0x0113U, aging_refill_max_run_sec, 1U, 60000U, 1800U),
	CFG_U16("times.rinse_pump_max_on_sec", "rinse_pump_max_on_sec", 0x0114U, rinse_pump_max_on_sec, 0U, 3600U, 0U),
	CFG_U16("times.rinse_pump_run_sec", "rinse_pump_run_sec", 0x0115U, rinse_pump_run_sec, 0U, 3600U, 0U),
	CFG_U16("times.rinse_pump_rest_sec", "rinse_pump_rest_sec", 0x0116U, rinse_pump_rest_sec, 0U, 3600U, 0U),
	/* 65535 = uint16 上限(18.2h); 冲冲洗不需要更长, 再长也存不下 */
	CFG_U16("times.rinse_time_max_sec", "rinse_time_max_sec", 0x0117U, rinse_time_max_sec, 600U, 65535U, 3600U),

	/* ---------------- 换水 ---------------- */
	CFG_U16("times.change_valve_wait_sec", "change_valve_wait_sec", 0x0120U, change_valve_wait_sec, 0U, 600U, 5U),
	CFG_U16("times.change_high_water_timeout_sec", "change_high_water_timeout_sec", 0x0121U, change_high_water_timeout_sec, 1U, 60000U, 300U),
	CFG_U16("times.change_pulse_start_sec", "change_pulse_start_sec", 0x0122U, change_pulse_start_sec, 0U, 60000U, 150U),
	CFG_U16("times.change_pulse_period_sec", "change_pulse_period_sec", 0x0123U, change_pulse_period_sec, 1U, 60000U, 100U),
	CFG_U16("times.change_pulse_on_sec", "change_pulse_on_sec", 0x0124U, change_pulse_on_sec, 0U, 60000U, 50U),
	CFG_U16("times.change_short_threshold_sec", "change_short_threshold_sec", 0x0125U, change_short_threshold_sec, 0U, 60000U, 120U),
	CFG_U16("times.change_ph_trigger_sec", "change_ph_trigger_sec", 0x012EU, change_ph_trigger_sec, 1U, 60000U, 30U),
	/* 换水第 5 阶段的循环泵提档(补水跟不上时 70% -> 80% -> ...) */
	CFG_U16("pump.change_circ_power_start", "change_circ_power_start", 0x0150U, change_circ_power_start, 0U, 1000U, 700U),
	CFG_U16("pump.change_circ_power_step", "change_circ_power_step", 0x0151U, change_circ_power_step, 0U, 1000U, 100U),
	CFG_U16("pump.change_circ_power_max", "change_circ_power_max", 0x0152U, change_circ_power_max, 0U, 1000U, 1000U),
	CFG_U16("times.change_final_rinse_sec", "change_final_rinse_sec", 0x0126U, change_final_rinse_sec, 0U, 3600U, 30U),
	CFG_U16("times.change_stage1_sec", "change_stage1_sec", 0x0127U, change_stage1_sec, 0U, 60000U, 120U),
	CFG_U16("times.change_second_div", "change_second_div", 0x0128U, change_second_div, 1U, 1000U, 10U),
	CFG_U16("times.change_flow_num", "change_flow_num", 0x0129U, change_flow_num, 1U, 1000U, 25U),
	CFG_U16("times.change_flow_den", "change_flow_den", 0x012AU, change_flow_den, 1U, 1000U, 11U),
	CFG_U16("times.timing_percent_min", "timing_percent_min", 0x012BU, timing_percent_min, 10U, 200U, 90U),
	CFG_U16("times.timing_percent_max", "timing_percent_max", 0x012CU, timing_percent_max, 10U, 200U, 110U),
	CFG_U16("times.timing_jitter_pct", "timing_jitter_pct", 0x012DU, timing_jitter_pct, 0U, 50U, 2U),

	/* ---------------- 排污 ---------------- */
	CFG_U16("times.drain_valve_wait_sec", "drain_valve_wait_sec", 0x0130U, drain_valve_wait_sec, 0U, 600U, 5U),
	CFG_U16("times.drain_settle_sec", "drain_settle_sec", 0x0131U, drain_settle_sec, 0U, 600U, 1U),
	CFG_U16("times.sewage_drain_arm_ma", "sewage_drain_arm_ma", 0x0132U, sewage_drain_arm_ma, 1U, 5000U, 100U),
	CFG_U16("times.sewage_drain_off_ma", "sewage_drain_off_ma", 0x0133U, sewage_drain_off_ma, 1U, 5000U, 40U),
	CFG_U16("times.sewage_drain_cycles", "sewage_drain_cycles", 0x0134U, sewage_drain_cycles, 1U, 100U, 3U),
	CFG_U16("times.sewage_drain_min_sec", "sewage_drain_min_sec", 0x0135U, sewage_drain_min_sec, 0U, 3600U, 15U),
	CFG_U16("times.sewage_drain_stall_sec", "sewage_drain_stall_sec", 0x0136U, sewage_drain_stall_sec, 1U, 3600U, 10U),

	/* ---------------- 循环泵 / 通用 ---------------- */
	CFG_U16("times.pump_valve_delay_ms", "pump_valve_delay_ms", 0x0140U, pump_valve_delay_ms, 0U, 60000U, 5000U),
	CFG_U16("times.pump_lack_guard_sec", "pump_lack_guard_sec", 0x0141U, pump_lack_guard_sec, 0U, 600U, 5U),
	CFG_U16("pump.gear_offset", "gear_offset", 0x0142U, pump_gear_offset, 0U, 1000U, 300U),
	CFG_U16("pump.gear_step", "gear_step", 0x0143U, pump_gear_step, 0U, 1000U, 100U),
	CFG_U16("times.waterlevel_report_sec", "waterlevel_report_sec", 0x0144U, waterlevel_report_sec, 1U, 60000U, 120U),
	CFG_U16("times.feed_pump_protect_sec", "feed_pump_protect_sec", 0x0145U, feed_pump_protect_sec, 0U, 3600U, 600U)
};

const uint16_t dev_cfg_item_count = (uint16_t)(sizeof(dev_cfg_items) / sizeof(dev_cfg_items[0]));
const uint32_t dev_cfg_struct_size = (uint32_t)sizeof(struct Dev_cfg);

uint8_t dev_cfg_build_profile(void)
{
	return (uint8_t)DEV_CFG_BUILD_PROFILE;
}
const char *dev_cfg_profile_name(uint8_t profile)
{
	const struct Dev_cfg_item *item = dev_cfg_find_item("profile");
	const char *name = dev_cfg_item_name(item, (uint32_t)profile);

	return (name != 0) ? name : "unknown";
}

#undef CFG_U8
#undef CFG_U16
#undef CFG_BIT
#undef CFG_FEATBIT
#undef CFG_DC
#undef CFG_CGQ

/* ==========================================================================
 * 枚举名字表
 * ========================================================================== */
static const char *const s_profile_names[] = {
	"fresh_embedded", "fresh_cube", "saltwater"
};

static const char *const *dev_cfg_item_names(uint16_t id)
{
	if (id == 0x0001U) {
		return s_profile_names;
	}
	return 0;
}

static uint8_t dev_cfg_item_count_of_names(uint16_t id)
{
	if (id == 0x0001U) {
		return (uint8_t)(sizeof(s_profile_names) / sizeof(s_profile_names[0]));
	}
	return 0U;
}

const char *dev_cfg_item_name(const struct Dev_cfg_item *item, uint32_t value)
{
	const char *const *names;
	uint8_t count;

	if (item == 0) {
		return 0;
	}
	names = dev_cfg_item_names(item->id);
	count = dev_cfg_item_count_of_names(item->id);
	if ((names == 0) || (value >= (uint32_t)count)) {
		return 0;
	}
	return names[value];
}

int dev_cfg_item_value(const struct Dev_cfg_item *item, const char *name, uint32_t *out)
{
	const char *const *names;
	uint8_t count;
	uint8_t i;

	if ((item == 0) || (name == 0) || (out == 0)) {
		return -1;
	}
	names = dev_cfg_item_names(item->id);
	count = dev_cfg_item_count_of_names(item->id);
	for (i = 0U; i < count; i++) {
		if (strcmp(names[i], name) == 0) {
			*out = (uint32_t)i;
			return 0;
		}
	}
	return -1;
}

/* ==========================================================================
 * 单项读 / 写
 * ========================================================================== */
static uint8_t dev_cfg_item_size(uint8_t type)
{
	switch (type) {
	case DEV_CFG_T_U16:
	case DEV_CFG_T_BIT:
		return 2U;
	case DEV_CFG_T_U32:
		return 4U;
	default:
		return 1U;
	}
}

/* 表里的"出厂默认值". 功能位是按机型推出来的, 不是表里写死的,
 * 这样三个机型的默认功能集只有一处定义(dev_cfg_profile_feat_mask). */
uint32_t dev_cfg_default_of(const struct Dev_cfg_item *item)
{
	if (item->id == 0x0001U) {
		return (uint32_t)DEV_CFG_BUILD_PROFILE;
	}
	if ((item->type == DEV_CFG_T_BIT) && ((item->flags & DEV_CFG_F_FEATBIT) != 0U)) {
		return (dev_cfg_profile_feat_mask((uint8_t)DEV_CFG_BUILD_PROFILE) & (1U << item->bit)) ? 1U : 0U;
	}
	if ((item->id == 0x0002U) || (item->id == 0x0003U)) {
		/* ack_enable=1, feat_mask=机型默认功能集 */
		return (item->id == 0x0002U) ? 1U : (uint32_t)dev_cfg_profile_feat_mask((uint8_t)DEV_CFG_BUILD_PROFILE);
	}
	return (uint32_t)item->def;
}

uint32_t dev_cfg_item_get(const struct Dev_cfg *cfg, const struct Dev_cfg_item *item)
{
	const uint8_t *base;
	uint32_t value = 0U;

	if ((cfg == 0) || (item == 0)) {
		return 0U;
	}
	if (item->offset + dev_cfg_item_size(item->type) > (uint16_t)sizeof(struct Dev_cfg)) {
		return 0U;		/* 表写错(越界): 宁可返回 0 也不越界读 */
	}
	base = (const uint8_t *)cfg + item->offset;
	switch (item->type) {
	case DEV_CFG_T_U16:
		memcpy(&value, base, 2U);
		break;
	case DEV_CFG_T_U32:
		memcpy(&value, base, 4U);
		break;
	case DEV_CFG_T_BIT: {
		uint16_t mask = 0U;
		memcpy(&mask, base, 2U);
		value = (mask & (uint16_t)(1U << item->bit)) ? 1U : 0U;
	}	break;
	default:
		value = (uint32_t)(*base);
		break;
	}
	return value;
}

int dev_cfg_item_set(struct Dev_cfg *cfg, const struct Dev_cfg_item *item, uint32_t value)
{
	uint8_t *base;
	uint16_t clamped;

	if ((cfg == 0) || (item == 0)) {
		return -1;
	}
	if (item->offset + dev_cfg_item_size(item->type) > (uint16_t)sizeof(struct Dev_cfg)) {
		return -1;
	}
	/* 功能位/取反位都是 u16 掩码: 位号越界直接拒(表写错时提前炸, 别悄悄错位) */
	if ((item->type == DEV_CFG_T_BIT) && (item->bit >= 16U)) {
		return -1;
	}
	if (item->type == DEV_CFG_T_BIT) {
		uint16_t mask = 0U;

		base = (uint8_t *)cfg + item->offset;
		memcpy(&mask, base, 2U);
		if (value != 0U) {
			mask |= (uint16_t)(1U << item->bit);
		} else {
			mask &= (uint16_t)~(1U << item->bit);
		}
		memcpy(base, &mask, 2U);
		return 0;
	}

	/* 越界: 钳到边界(而不是整条丢弃) —— 下发 7000 秒冲洗时间时,
	 * 设备按 3600 秒跑并且回执里能看到真实生效值, 比"静默不生效"好定位. */
	if (value < (uint32_t)item->min) {
		clamped = item->min;
	} else if (value > (uint32_t)item->max) {
		clamped = item->max;
	} else {
		clamped = (uint16_t)value;
	}

	base = (uint8_t *)cfg + item->offset;
	switch (item->type) {
	case DEV_CFG_T_U16:
		memcpy(base, &clamped, 2U);
		break;
	case DEV_CFG_T_U32: {
		uint32_t wide = (uint32_t)clamped;
		memcpy(base, &wide, 4U);
	}	break;
	default:
		*base = (uint8_t)clamped;
		break;
	}
	return 0;
}

const struct Dev_cfg_item *dev_cfg_find_item(const char *key)
{
	uint16_t i;
	const char *dot;

	if (key == 0) {
		return 0;
	}
	for (i = 0U; i < dev_cfg_item_count; i++) {
		if (strcmp(dev_cfg_items[i].key, key) == 0) {
			return &dev_cfg_items[i];
		}
	}
	/* 允许不带分组前缀: "rinse_pump_sec" == "times.rinse_pump_sec" */
	dot = strrchr(key, '.');
	if (dot != 0) {
		dot++;
		for (i = 0U; i < dev_cfg_item_count; i++) {
			const char *alias = dev_cfg_items[i].alias;

			if ((alias != 0) && (strcmp(alias, dot) == 0)) {
				return &dev_cfg_items[i];
			}
		}
	}
	for (i = 0U; i < dev_cfg_item_count; i++) {
		const char *alias = dev_cfg_items[i].alias;

		if ((alias != 0) && (strcmp(alias, key) == 0)) {
			return &dev_cfg_items[i];
		}
	}
	return 0;
}

static const struct Dev_cfg_item *dev_cfg_find_item_by_id(uint16_t id)
{
	uint16_t i;

	for (i = 0U; i < dev_cfg_item_count; i++) {
		if (dev_cfg_items[i].id == id) {
			return &dev_cfg_items[i];
		}
	}
	return 0;
}

/* ==========================================================================
 * 默认值 / 校验
 * ========================================================================== */
void dev_cfg_load_defaults(struct Dev_cfg *cfg)
{
	uint16_t i;
	uint8_t role;

	if (cfg == 0) {
		return;
	}
	memset(cfg, 0, sizeof(*cfg));
	cfg->magic = DEV_CFG_MAGIC;
	cfg->layout = DEV_CFG_LAYOUT;
	cfg->rev = 0U;
	cfg->profile = (uint8_t)DEV_CFG_BUILD_PROFILE;
	cfg->ack_enable = 1U;
	cfg->feat_mask = dev_cfg_profile_feat_mask(cfg->profile);
	/* 默认接线: 角色 N 接第 N 路(DC1..DC9), 与落地前完全一致 */
	for (role = 0U; role < DEV_DC_ROLE_COUNT; role++) {
		cfg->dc_map[role] = role;
	}
	cfg->cgq_map[DEV_CGQ_ROLE_CLEAN_WATER] = 1U;
	cfg->cgq_map[DEV_CGQ_ROLE_FILTER] = 2U;
	cfg->cgq_map[DEV_CGQ_ROLE_SEDIMENT] = 3U;
	cfg->cgq_map[DEV_CGQ_ROLE_SALT_TANK] = 0U;		/* 默认不接: 淡水机型没有盐箱 */
	cfg->cgq_map[DEV_CGQ_ROLE_AGING_TANK] = 0U;		/* 默认不接: 没有困水仓 */
	cfg->cgq_inv_mask = 0x0FU;		/* CGQ1~CGQ4 默认取反(与 input_output.h 原宏一致) */

	for (i = 0U; i < dev_cfg_item_count; i++) {
		const struct Dev_cfg_item *item = &dev_cfg_items[i];

		if ((item->flags & DEV_CFG_F_READONLY) != 0U) {
			continue;
		}
		(void)dev_cfg_item_set(cfg, item, dev_cfg_default_of(item));
	}
}

uint16_t dev_cfg_sanitize(struct Dev_cfg *cfg)
{
	uint16_t fixed = 0U;
	uint16_t i;
	uint8_t role;
	uint8_t seen_dc[DEV_DC_PORT_MAX + 1U];
	uint8_t seen_cgq[9];

	if (cfg == 0) {
		return 0U;
	}
	if (cfg->magic != DEV_CFG_MAGIC) {
		cfg->magic = DEV_CFG_MAGIC;
		fixed++;
	}
	if (cfg->layout != DEV_CFG_LAYOUT) {
		cfg->layout = DEV_CFG_LAYOUT;
		fixed++;
	}
	if (cfg->profile > DEV_PROFILE_MAX) {
		cfg->profile = (uint8_t)DEV_CFG_BUILD_PROFILE;
		fixed++;
	}
	cfg->feat_mask &= DEV_FEAT_ALL_MASK;

	/* 每一项都钳到 [min,max] —— 这是"越界值永远进不了执行器"的最后一道闸 */
	for (i = 0U; i < dev_cfg_item_count; i++) {
		const struct Dev_cfg_item *item = &dev_cfg_items[i];
		uint32_t value;

		if ((item->flags & DEV_CFG_F_READONLY) != 0U) {
			continue;
		}
		value = dev_cfg_item_get(cfg, item);
		if ((value < (uint32_t)item->min) || (value > (uint32_t)item->max)) {
			/* 接线类(dc/sensor)越界 -> 置 0 = "这一路不接", 绝不猜一个相邻端口;
			 * 时间类越界 -> 钳到最近的边界(60000 秒冲洗没有意义, 但 3600 是合法上限). */
			if ((item->flags & DEV_CFG_F_DISABLE_ON_BAD) != 0U) {
				(void)dev_cfg_item_set(cfg, item, 0U);
			} else if (value < (uint32_t)item->min) {
				(void)dev_cfg_item_set(cfg, item, item->min);
			} else {
				(void)dev_cfg_item_set(cfg, item, item->max);
			}
			fixed++;
		}
	}

	/* 交叉校验: 两个角色不许抢同一个 DC 口(否则"关冲洗泵"会把回水阀关掉).
	 * 撞车的角色一律置 0(不接), 并在调用方打日志 —— 宁可不动, 不可乱动。 */
	memset(seen_dc, 0, sizeof(seen_dc));
	for (role = 1U; role < DEV_DC_ROLE_COUNT; role++) {
		uint8_t port = cfg->dc_map[role];

		if (port > DEV_DC_PORT_MAX) {
			cfg->dc_map[role] = 0U;
			fixed++;
			continue;
		}
		if (port == 0U) {
			continue;
		}
		if (seen_dc[port] != 0U) {
			cfg->dc_map[role] = 0U;
			fixed++;
			continue;
		}
		seen_dc[port] = role;
	}

	memset(seen_cgq, 0, sizeof(seen_cgq));
	for (role = 0U; role < DEV_CGQ_ROLE_COUNT; role++) {
		uint8_t ch = cfg->cgq_map[role];

		if (ch == 0U) {
			continue;			/* 0 = 这个角色没接传感器(如淡水机型的盐箱) */
		}
		if ((ch > 8U) || (seen_cgq[ch] != 0U)) {
			cfg->cgq_map[role] = 0U;
			fixed++;
			continue;
		}
		seen_cgq[ch] = 1U;
	}

	/* 有依赖关系的项 */
	if (cfg->timing_percent_max <= cfg->timing_percent_min) {
		cfg->timing_percent_max = (uint16_t)(cfg->timing_percent_min + 1U);
		fixed++;
	}
	if (cfg->timing_percent_min < 10U) {
		cfg->timing_percent_min = 10U;
		fixed++;
	}
	if (cfg->change_pulse_period_sec == 0U) {
		cfg->change_pulse_period_sec = 1U;
		fixed++;
	}
	if (cfg->change_pulse_on_sec > cfg->change_pulse_period_sec) {
		cfg->change_pulse_on_sec = cfg->change_pulse_period_sec;
		fixed++;
	}
	/* 流量修正系数: 0 或"比例离谱"(<0.1 或 >10 倍)都当配置错误处理.
	 * 只判 0 是不够的: 分子被钳成 1 而分母还是 11, 换水实际只跑 1/11 的时间,
	 * 云端却显示"设置成功" —— 这种"合法但荒谬"的值必须一起拦掉。 */
	if ((cfg->change_flow_num == 0U) || (cfg->change_flow_den == 0U)
		|| ((uint32_t)cfg->change_flow_num * 10U < (uint32_t)cfg->change_flow_den)
		|| ((uint32_t)cfg->change_flow_num > (uint32_t)cfg->change_flow_den * 10U)) {
		cfg->change_flow_num = 25U;
		cfg->change_flow_den = 11U;
		fixed++;
	}
	if (cfg->change_second_div == 0U) {
		cfg->change_second_div = 10U;
		fixed++;
	}
	if (cfg->pump_gear_step == 0U) {
		cfg->pump_gear_step = 100U;
		fixed++;
	}
	if (cfg->pump_valve_delay_ms == 0U) {
		cfg->pump_valve_delay_ms = 1U;		/* 0 会让回水阀和泵同时动 */
		fixed++;
	}
	if (cfg->sewage_drain_off_ma >= cfg->sewage_drain_arm_ma) {
		cfg->sewage_drain_arm_ma = 100U;
		cfg->sewage_drain_off_ma = 40U;
		fixed++;
	}
	return fixed;
}

/* ==========================================================================
 * Flash blob 编解码 (TLV, 只存与默认值不同的项)
 *
 *   [0..3]  magic  LE
 *   [4..5]  layout LE
 *   [6..7]  rev    LE
 *   [8..]   条目: id(2) | len(1) | value(len)   ... 直到 blob 结束
 * ========================================================================== */
#define DEV_CFG_BLOB_HEADER  8U
#define DEV_CFG_TLV_ID_END   0xFFFFU

static void dev_cfg_put_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void dev_cfg_put_u32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)((v >> 8) & 0xFFU);
	p[2] = (uint8_t)((v >> 16) & 0xFFU);
	p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static uint16_t dev_cfg_get_u16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t dev_cfg_get_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
		 | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int dev_cfg_encode(const struct Dev_cfg *cfg, uint8_t *blob, uint16_t blob_size)
{
	uint16_t used = DEV_CFG_BLOB_HEADER;
	uint16_t i;

	if ((cfg == 0) || (blob == 0) || (blob_size < DEV_CFG_BLOB_HEADER)) {
		return -1;
	}
	memset(blob, 0xFF, blob_size);
	dev_cfg_put_u32(&blob[0], DEV_CFG_MAGIC);
	dev_cfg_put_u16(&blob[4], DEV_CFG_LAYOUT);
	dev_cfg_put_u16(&blob[6], cfg->rev);

	for (i = 0U; i < dev_cfg_item_count; i++) {
		const struct Dev_cfg_item *item = &dev_cfg_items[i];
		uint32_t value;
		uint8_t len;
		uint8_t need;

		if ((item->flags & DEV_CFG_F_READONLY) != 0U) {
			continue;
		}
		value = dev_cfg_item_get(cfg, item);
		if (value == dev_cfg_default_of(item)) {
			continue;		/* 与出厂值一样: 不占 Flash */
		}
		len = dev_cfg_item_size(item->type);
		need = (uint8_t)(3U + len);
		if ((uint16_t)(used + need) > blob_size) {
			return -2;		/* 放不下: 调用方必须报错, 不能静默截断 */
		}
		dev_cfg_put_u16(&blob[used], item->id);
		used += 2U;
		blob[used++] = len;
		if (len == 2U) {
			dev_cfg_put_u16(&blob[used], (uint16_t)value);
		} else if (len == 4U) {
			dev_cfg_put_u32(&blob[used], value);
		} else {
			blob[used] = (uint8_t)value;
		}
		used = (uint16_t)(used + len);
	}
	return (int)used;
}

uint8_t dev_cfg_decode(const uint8_t *blob, uint16_t blob_size, struct Dev_cfg *cfg)
{
	uint16_t used;
	uint16_t stored_layout;
	uint8_t ok = 0U;

	if (cfg == 0) {
		return 0U;
	}
	dev_cfg_load_defaults(cfg);
	if ((blob == 0) || (blob_size < DEV_CFG_BLOB_HEADER)) {
		return 0U;
	}
	if (dev_cfg_get_u32(&blob[0]) != DEV_CFG_MAGIC) {
		return 0U;
	}
	stored_layout = dev_cfg_get_u16(&blob[4]);
	cfg->layout = DEV_CFG_LAYOUT;
	cfg->rev = dev_cfg_get_u16(&blob[6]);
	/* 布局版本只做诊断: 解码按 ID 查表, 未来固件新增的 ID 老固件不认识就跳过,
	 * 老固件存的 ID 新固件都认识, 所以追加配置项**不需要**迁移。 */
	if (stored_layout > DEV_CFG_LAYOUT) {
		ok = 2U;		/* 来自更新固件写的配置: 认识多少用多少 */
	} else {
		ok = 1U;
	}

	used = DEV_CFG_BLOB_HEADER;
	while ((uint16_t)(used + 3U) <= blob_size) {
		uint16_t id = dev_cfg_get_u16(&blob[used]);
		uint8_t len;
		uint32_t value;
		const struct Dev_cfg_item *item;

		if (id == DEV_CFG_TLV_ID_END) {
			break;
		}
		len = blob[used + 2U];
		if ((uint16_t)(used + 3U + len) > blob_size) {
			break;		/* 半条记录: 后面的都不可信 */
		}
		item = dev_cfg_find_item_by_id(id);
		if ((item == 0) || (len != dev_cfg_item_size(item->type))) {
			/* 不认识(新固件的项) 或 长度对不上(类型改过): 跳过, 保留默认值 */
			used = (uint16_t)(used + 3U + len);
			continue;
		}
		if (len == 2U) {
			value = dev_cfg_get_u16(&blob[used + 3U]);
		} else if (len == 4U) {
			value = dev_cfg_get_u32(&blob[used + 3U]);
		} else {
			value = (uint32_t)blob[used + 3U];
		}
		(void)dev_cfg_item_set(cfg, item, value);
		used = (uint16_t)(used + 3U + len);
	}

	(void)dev_cfg_sanitize(cfg);
	return ok;
}
