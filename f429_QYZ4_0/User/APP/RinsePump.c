#include "RinsePump.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"
#include "pump.h"
#include "input_output.h"
#include "board_init.h"
#include "WaterTiming.h"
#include "work_stage.h"

/* ==========================================================================
 * 时序参数: 全部改为**运行时可配**(2026-11), 默认值 = 原来这里写死的值
 *
 * 以前改一个数字就要重烧一片; 现在它们来自 dev_cfg(设备配置),
 * 云端/蓝牙下发即生效, 断电保持。配置项名见 docs/device_config.md, 例:
 *   {"DeviceConfig":{"times":{"backwash_interval_sec":150,"rinse_pump_sec":60}}}
 *
 * ★ 这里的宏只是"给老代码起的别名", 不改变任何调用点的写法,
 *   所以接入配置这件事本身不会顺手改掉时序逻辑 —— 改动面越小越安全。
 * ========================================================================== */
#define RC()                                  (dev_cfg())

#define AUTO_RINSE_INTERVAL_DEFAULT           (RC()->auto_rinse_interval_sec)   /* 默认自动冲洗间隔(秒) */
#define AUTO_RINSE_DURATION_DEFAULT           (RC()->rinse_pump_sec)            /* 默认单次冲洗时长(秒) */

/* ==========================================================================
 *                    自动补水防抖参数(分支A及魔方使用)
 * ========================================================================== */
#define CGQ1_LOW_CONFIRM_SEC                  (RC()->refill_low_confirm_sec)    /* 缺水持续时间 = 启动防抖 */
#define CGQ1_HIGH_CONFIRM_SEC                 (RC()->refill_high_confirm_sec)   /* 有水持续时间 = 停止防抖 */
/* 2026-11-06: 补水最大运行时长 —— CGQ1 卡死/断线/浮子卡住时, 补水阀原本会
 * 一直开着(只有 CGQ1 恢复才关), 存在溢水风险。到点强制关阀并上报。 */
#define REFILL_MAX_RUN_SEC                    (RC()->refill_max_run_sec)

#define CUBE_AUTO_RINSE_MAX_RUN_SEC           (RC()->auto_rinse_max_sec)        /* 魔方自动冲洗最大总时长 */
#define CUBE_MANUAL_RINSE_MAX_RUN_SEC         (RC()->manual_rinse_max_sec)      /* 魔方手动冲洗最大总时长 */

/* ==========================================================================
 *                    自动反冲洗参数（仅分支A使用）
 * ========================================================================== */
#define AUTO_BACKWASH_SEWAGE_WAIT             (RC()->backwash_sewage_wait_sec)   /* 排污泵启动等待（秒） */
/* 动作收尾: 关阀/恢复循环泵前的稳定等待(秒). 以下两个别名保持老代码可读性 */
#define AUTO_BACKWASH_CLOSE_WAIT              (RC()->backwash_valve_close_wait_sec)
#define AUTO_BACKWASH_RESTART_WAIT            (RC()->backwash_valve_close_wait_sec)

/**
 * @brief 排污泵 -> 冲洗泵 的间隔(秒)
 * @note  以前这里按 One_Rinse_Time 映射(40/60/100 -> 40/80/120), 后来统一成 120.
 *        现在直接读配置 times.backwash_interval_sec(默认 120), 云端下发
 *        One_Rinse_Time 只决定"冲洗泵跑多久", 不再兼职决定间隔 —— 两件事分开配,
 *        现场调一个不会把另一个带偏。
 */
static uint32_t get_backwash_interval(uint32_t one_rinse_time) {
    (void)one_rinse_time;
    return (uint32_t)RC()->backwash_interval_sec;
}

/**
 * @brief 获取反冲洗运行时长（统一处理 One_Rinse_Time / Rinse_Time / 默认值）
 * @note  优先级：One_Rinse_Time (10~3600) > Rinse_Time (10~3600) > 配置默认值
 *        该函数集中处理范围校验，避免在状态机各处重复三目表达式
 * @return 反冲洗时长（秒）
 */
static uint32_t get_rinse_timeout(void)
{
    uint32_t one    = aliot_data.Rinse.One_Rinse_Time;
    uint32_t rinse  = aliot_data.Rinse.Rinse_Time;

    if (one >= 10 && one <= dev_cfg()->rinse_time_max_sec) {
        return one;
    }
    if (rinse >= 10 && rinse <= dev_cfg()->rinse_time_max_sec) {
        return rinse;
    }
    /* 兜底值也要受上限约束(配置的 rinse_pump_sec 可能比 rinse_time_max_sec 大) */
    {
        uint32_t def = AUTO_RINSE_DURATION_DEFAULT;
        uint32_t max = dev_cfg()->rinse_time_max_sec;

        return (def > max) ? max : def;
    }
}

/* 冲洗泵单次最长通电(2026-12): 这台缸一个口带两个 100W 泵, 只想给"冲洗泵这一路"设上限.
 * 做法是在**时长源头**把结果钳到上限, 而不是在输出端加闸门 —— 闸门会和状态机打架
 * (强制关断后状态机下一拍又写 1)。默认 0 = 不限, 其它机器零影响。 */
static uint8_t  s_rinse_want = 0U;      /* 状态机"想开"冲洗泵 */
static uint8_t  s_duty_on    = 0U;      /* 当前时隙是否通电 */
static uint16_t s_duty_on_sec = 0U;
static uint16_t s_duty_off_sec = 0U;

/* 冲洗泵输出: 状态机只管"请求", 实际通断由间歇调度器决定(没配间歇就是直通) */
static void rinse_out(uint8_t on)
{
    if (on == 0U) {
        s_rinse_want = 0U;
        s_duty_on = 0U;
        s_duty_on_sec = 0U;
        s_duty_off_sec = 0U;
        io_dc_write(DEV_DC_ROLE_RINSE_PUMP, 0U);
        return;
    }
    s_rinse_want = 1U;
    s_duty_on = 1U;
    s_duty_on_sec = 0U;
    s_duty_off_sec = 0U;
    io_dc_write(DEV_DC_ROLE_RINSE_PUMP, 1U);
}

/* 每秒调用一次: 配了 run/rest 就按"转 run 秒 -> 停 rest 秒"循环 */
static void rinse_duty_tick(void)
{
    uint16_t run  = dev_cfg()->rinse_pump_run_sec;
    uint16_t rest = dev_cfg()->rinse_pump_rest_sec;

    if (s_rinse_want == 0U) {
        return;
    }
    if ((run == 0U) || (rest == 0U)) {          /* 没配间歇: 一直通 */
        if (s_duty_on == 0U) {
            s_duty_on = 1U;
            io_dc_write(DEV_DC_ROLE_RINSE_PUMP, 1U);
        }
        return;
    }
    if (s_duty_on != 0U) {
        if (s_duty_on_sec < 0xFFFFU) { s_duty_on_sec++; }
        if (s_duty_on_sec >= run) {
            s_duty_on = 0U;
            s_duty_off_sec = 0U;
            io_dc_write(DEV_DC_ROLE_RINSE_PUMP, 0U);
            rt_kprintf("[RINSE] duty: rest %us\r\n", (unsigned)rest);
        }
    } else {
        if (s_duty_off_sec < 0xFFFFU) { s_duty_off_sec++; }
        if (s_duty_off_sec >= rest) {
            s_duty_on = 1U;
            s_duty_on_sec = 0U;
            io_dc_write(DEV_DC_ROLE_RINSE_PUMP, 1U);
            rt_kprintf("[RINSE] duty: run %us\r\n", (unsigned)run);
        }
    }
}

/* 目标时长换算:
 *   1) 先按 rinse_pump_max_on_sec 钳"有效泵水时长"(0=不限)
 *   2) 配了间歇就把墙钟目标按占空比放大: 有效 30s @20/10 -> 墙钟 45s,
 *      期间转 20 停 10, 累计泵水仍是 30s(方案 B: 效果不打折, 只是流程变长) */
static uint32_t rinse_limit(uint32_t sec)
{
    uint32_t max_on = dev_cfg()->rinse_pump_max_on_sec;
    uint32_t run    = dev_cfg()->rinse_pump_run_sec;
    uint32_t rest   = dev_cfg()->rinse_pump_rest_sec;

    if ((max_on != 0U) && (sec > max_on)) {
        sec = max_on;
    }
    if ((run != 0U) && (rest != 0U)) {
        sec = sec * (run + rest) / run;
    }
    return sec;
}

/* 过滤仓水位 = "按角色取传感器"(默认 CGQ2, 通道/取反可配) */
#define Filter_Sensor		io_cgq_read_role(DEV_CGQ_ROLE_FILTER)
// 泵仓水位（用户新装在循环水泵处）：
//   CGQ1 = 水位传感器（CGQ1==1 缺水，CGQ1==0 有水）
// 注意：本工程 input_output.h 中 CGQ1~CGQ4 全部 CGQn_INV=1（active-low 取反），
//       上述语义基于"取反后"的值，即 CGQ1==1 等价于"物理引脚=0=缺水"。

/* DC1~DC6 业务宏统一来自 sys_config.h（通过 aiot_mqtt_data.h 包含） */

#define CLOSE_Circulating_pump 		pump1(0)		//循环泵关
#define OPEN_Circulating_pump 		pump1			//循环泵开（带参数）

/* 自动补水状态变量（淡水有预埋与淡水魔方共用）
 * refill_state: 0=空闲（变量=0）  1=正在补（变量=1）
 * cgq1_low_start_tick: 缺水持续 tick（CGQ1==1 累计秒数），CGQ1==0 时清零
 * cgq1_high_start_tick: 有水持续 tick（CGQ1==0 累计秒数），CGQ1==1 时清零
 *   启动：缺水持续 >= 15s
 *   停止：有水持续 >= 30s（防抖，避免传感器瞬时脱离误关阀）
 */
#if defined(SYS_TYPE_FRESH_EMBEDDED) || defined(SYS_TYPE_FRESH_CUBE)
static uint8_t refill_state = 0;
static uint8_t refill_low_timing = 0;
static uint8_t refill_high_timing = 0;
static uint8_t refill_lock_held = 0;
static uint8_t refill_timeout_latched = 0;
static uint32_t cgq1_low_start_tick = 0;
static uint32_t cgq1_high_start_tick = 0;
static uint32_t refill_start_tick = 0;
static uint32_t refill_diag_tick = 0;
#endif

/* 动作互斥锁：手动换水 / 手动反冲洗 / 自动反冲洗 三个动作共用
 * 1 = 某个动作在跑（持锁），其他动作进入 case 0 时排队等待
 * 0 = 空闲
 * 头文件 RinsePump.h 有 extern 声明，供 ChangeWater.c 访问
 */
volatile uint8_t g_action_lock = 0;

uint8_t action_lock_try_acquire_for_change_water(void)
{
	if(g_action_lock == 0U){
		g_action_lock = 1U;
		return 1U;
	}
#if defined(SYS_TYPE_FRESH_CUBE)
	if(refill_state != 0U && refill_lock_held != 0U){
		refill_lock_held = 0U;
		return 1U;
	}
#endif
	return 0U;
}

void action_lock_release_after_change_water(void)
{
#if defined(SYS_TYPE_FRESH_CUBE)
	if(refill_state != 0U){
		refill_lock_held = 1U;
		g_action_lock = 1U;
		return;
	}
#endif
	g_action_lock = 0U;
}

#if defined(SYS_TYPE_FRESH_EMBEDDED) || defined(SYS_TYPE_FRESH_CUBE)
/*
 * 两个淡水机型共用同一套 CGQ1 双侧防抖和 DC5 控制。
 * protected_mode=0：保留淡水有预埋原行为；
 * protected_mode=1：魔方增加动作互锁、10 分钟超时及故障重试锁定。
 */
static void auto_refill_process()
{
	uint32_t now_tick = rt_tick_get();
	uint32_t high_elapsed;
	uint32_t low_elapsed = 0U;

	/* ★ 2026-11: 自动补水由配置开关 + 传感器映射决定.
	 *   - 功能位 feat.auto_refill = 0  -> 整套自动补水不跑(专属定制里关掉它)
	 *   - 泵仓水位没接(cgq_map[pump_bay] = 0) -> 没有判据, 绝不能瞎补
	 *     (否则"没接 = 一直缺水"会把补水阀开到溢水) */
	if ((dev_cfg_feat(DEV_FEAT_AUTO_REFILL) == 0U)
		|| (io_cgq_role_valid(DEV_CGQ_ROLE_CLEAN_WATER) == 0U)) {
		return;
	}

	if(SENSOR_CLEAN_WATER == 1){
		if(refill_low_timing == 0U){
			cgq1_low_start_tick = now_tick;
			refill_low_timing = 1U;
		}
		refill_high_timing = 0U;
	}else{
		if(refill_high_timing == 0U){
			cgq1_high_start_tick = now_tick;
			refill_high_timing = 1U;
		}
		refill_low_timing = 0U;
	}

	if(refill_state != 0U){
		/* ★ 2026-11-06: 最大补水时长保护。
		 *   以前只有"CGQ1 变有水并持续 30 s"这一个出口; CGQ1 卡在缺水时
		 *   补水阀会永远开着 -> 溢水。到点强制关阀、清锁并上报。 */
		if((now_tick - refill_start_tick) >=
		   ((uint32_t)REFILL_MAX_RUN_SEC * RT_TICK_PER_SECOND)){
			Water_replenish_Valve_OFF;
			refill_state = 0U;
			refill_start_tick = 0U;
			refill_low_timing = 0U;
			refill_high_timing = 0U;
			if(refill_lock_held != 0U){
				refill_lock_held = 0U;
				g_action_lock = 0U;
			}
			Aliyun_Property_Reported("{\"WaterRefill\":0}");
			rt_kprintf("[Refill] TIMEOUT %us, valve closed (check CGQ1)\r\n",
				(unsigned)REFILL_MAX_RUN_SEC);
			return;
		}
		if(SENSOR_CLEAN_WATER == 0 && refill_high_timing != 0U &&
		   (now_tick - cgq1_high_start_tick) >=
			(CGQ1_HIGH_CONFIRM_SEC * RT_TICK_PER_SECOND)){
			high_elapsed = now_tick - cgq1_high_start_tick;
			Water_replenish_Valve_OFF;
			refill_state = 0U;
			refill_start_tick = 0U;
			if(refill_lock_held != 0U){
				refill_lock_held = 0U;
				g_action_lock = 0U;
			}
			Aliyun_Property_Reported("{\"WaterRefill\":0}");
			rt_kprintf("Auto refill completed (CGQ1 normal %us)\r\n",
				(unsigned)(high_elapsed / RT_TICK_PER_SECOND));
		}
		return;
	}

	if(SENSOR_CLEAN_WATER == 1 && refill_low_timing != 0U){
		low_elapsed = now_tick - cgq1_low_start_tick;
	}

	if(SENSOR_CLEAN_WATER == 1 && refill_low_timing != 0U &&
	   (now_tick - cgq1_low_start_tick) >=
		(CGQ1_LOW_CONFIRM_SEC * RT_TICK_PER_SECOND)){
		refill_state = 1U;
		refill_start_tick = now_tick;
		Water_replenish_Valve_ON;
		rt_kprintf("Auto refill started (CGQ1 low %us)\r\n",
			(unsigned)((now_tick - cgq1_low_start_tick) / RT_TICK_PER_SECOND));
	}
}
#endif

/* 自动反冲洗状态变量（仅分支A使用） */
static uint8_t auto_backwash_active = 0;
static uint8_t auto_backwash_state = 0;
static uint32_t auto_backwash_timeout = 0;
static uint32_t filter_sensor_low_tick = 0;  /* 记录Filter_Sensor=0的起始时间 */

/* 自动反冲洗每日次数上限：防 CGQ2 永远 0 时死循环冲 */
#define AUTO_BACKWASH_DAILY_MAX     (RC()->auto_backwash_daily_max)
static uint16_t auto_backwash_daily_count = 0;  /* 今日已触发的自动反冲洗次数 */
static uint32_t auto_backwash_day_tick = 0;     /* 上次"新一天"重置的时刻(秒) */

/* 两次自动反冲洗之间的最小间隔(秒) */
#define AUTO_BACKWASH_MIN_INTERVAL  (RC()->auto_backwash_min_interval_sec)
static uint32_t auto_backwash_last_done_tick = 0;  /* 上次自动反冲洗完成的时刻(秒) */

/*
 * 各类冲洗时长缓存：进入动作时一次性生成，退出、完成或取消时清零。
 * 冲洗沿用云端秒数原义，不乘换水使用的 25/11 流量修正系数；每个阶段只在
 * 自己的基础时长上独立应用 90%~110%。固定 5 秒阀门安全等待和 6 小时保护
 * 间隔不随机化。
 *
 * 淡水有预埋手动反冲洗时间轴示例（假设基础冲洗 60 秒）：
 *   固定等 5 秒开排污泵 -> 浮动后的排污间隔（基础 120 秒） -> 开冲洗泵；
 *   浮动后的冲洗时长（基础 60 秒） -> 关冲洗泵；
 *   浮动后的排污尾段（基础 30 秒） -> 关排污泵；固定等 5 秒关强排阀。
 * 若三个浮动比例为 98% / 103% / 100%，对应约 118 / 62 / 30 秒。
 */
static uint32_t g_rinse_remaining = 0;
static uint32_t g_backwash_interval = 0;
static uint32_t g_auto_backwash_interval = 0;
static uint32_t g_auto_backwash_rinse = 0;
static uint32_t g_backwash_tail = 0;
static uint32_t g_auto_backwash_tail = 0;

/* 一次性冲洗(Once_Rinse)状态变量：只开冲洗泵 DC1，不开排污、关循环泵。
 * 2026-11-06: 会持 g_action_lock(与换水/反冲洗互斥), 并且只释放自己设的锁。 */
static uint8_t  once_rinse_active = 0;
static uint8_t  once_rinse_holds_lock = 0;   /* 2026-11-06: 锁是不是自己设的 */
static uint32_t once_rinse_timeout = 0;
static uint32_t once_rinse_target = 0;

/* 冷却期:防止 App 持续发 1 死循环(跑完 60 秒内不响应新触发) */
static uint32_t once_rinse_last_done_tick = 0;

void RinsePump_entry(void *parameter){
/* ★ 2026-11-06: Once_Rinse 是持久化字段, 掉电前若停在 1, 开机 10 秒后会自动
 *   跑一次冲洗(意外动作)。线程启动时先把它清掉, 只接受本次开机后的命令。 */
	if(aliot_data.Once_Rinse != 0U)
	{
		aliot_data.Once_Rinse = 0U;
		rt_kprintf("[RinsePump] stale Once_Rinse cleared at boot\r\n");
	}
uint8_t RinsePump_state = 0;  /* 线程函数不返回，局部状态在循环间持续保留 */
uint32_t timeout = 0;
uint8_t start_flag = 0;
	
	/* 保存循环泵状态 */
	uint8_t saved_cir_pump_enabled = 0;
	uint8_t saved_cir_pump_gear = 0;
	
	/* 自动定时反冲洗参数 */
	uint8_t auto_rinse_active = 0;
	uint32_t auto_rinse_timer = 0;
	uint32_t auto_rinse_duration = 0;
	uint32_t auto_rinse_target = 0;
	uint32_t cube_rinse_total_guard = 0;
	static uint8_t cube_startup_safe_reset = 1U;

	while(1){
#ifdef SYS_TYPE_FRESH_EMBEDDED
		/* ========================================================================== */
/*          分支 A：淡水有预埋版本 - 反冲洗 + 自动补水                          */
		/* ========================================================================== */
		/* ----- 自动反冲洗逻辑（仅分支A） ----- */
		/* 硬件：主循环泵、回水电子球阀、高压反冲泵、杀菌灯、堵塞水位传感器(Filter_Sensor)、反冲洗电子球阀、排污泵、过滤仓高水位传感器 */
		/* 过滤仓传感器持续低水位 N 秒(times.auto_backwash_trigger_sec, 默认 30 秒) + WorkMode==0 才执行自动反冲洗 */
		/* 新增 g_action_lock == 0 检查：手动换水/反冲洗在跑时不能触发自动反冲洗（避免硬件冲突） */
		if(Filter_Sensor == 0 && aliot_data.WorkMode == 0  && auto_backwash_active == 0 && aliot_data.Rinse.RinsePump == 0 && start_flag == 0 && g_action_lock == 0
			&& dev_cfg_feat(DEV_FEAT_AUTO_BACKWASH) != 0U
			&& io_cgq_role_valid(DEV_CGQ_ROLE_FILTER) != 0U){
			uint32_t current_tick = rt_tick_get() / RT_TICK_PER_SECOND;
			if(filter_sensor_low_tick == 0){
				filter_sensor_low_tick = current_tick;  /* 记录开始时间 */
			}else{
				uint32_t elapsed = current_tick - filter_sensor_low_tick;
				if(elapsed >= RC()->auto_backwash_trigger_sec){  /* 堵塞水位持续多久触发(可配, 默认30秒) */
					/* 每日次数上限检查：跨天自动重置 */
					uint32_t now = rt_tick_get() / RT_TICK_PER_SECOND;
					if(auto_backwash_day_tick == 0 || (now - auto_backwash_day_tick) >= 86400){
						auto_backwash_day_tick = now;
						auto_backwash_daily_count = 0;
					}
					/* 6 小时间隔检查：上次完成到现在 < 6h 则跳过 */
					if(auto_backwash_last_done_tick != 0
						&& (now - auto_backwash_last_done_tick) < AUTO_BACKWASH_MIN_INTERVAL){
						filter_sensor_low_tick = 0;
						rt_kprintf("Auto backwash interval %uh < 6h, skip\r\n",
							(unsigned)((now - auto_backwash_last_done_tick) / 3600));
					}
					else if(auto_backwash_daily_count >= AUTO_BACKWASH_DAILY_MAX){
						/* 今日已达上限：跳过本次，清掉累计等明天 0 点 */
						filter_sensor_low_tick = 0;
						rt_kprintf("Auto backwash daily limit reached (%d/%d), skip\r\n",
							auto_backwash_daily_count, AUTO_BACKWASH_DAILY_MAX);
					} else {
						uint8_t interval_percent;
						uint8_t rinse_percent;
						uint8_t tail_percent;
						auto_backwash_active = 1;
						auto_backwash_state = 0;
						auto_backwash_timeout = 0;
						/* 三个阶段分别计算并缓存；自动冲洗过程中不再重读传感器或云端值。 */
						g_auto_backwash_interval = WaterTiming_AdjustDuration(
							get_backwash_interval(aliot_data.Rinse.One_Rinse_Time), 20U,
							&interval_percent);
						g_auto_backwash_rinse = WaterTiming_AdjustDuration(
							get_rinse_timeout(), 21U, &rinse_percent);
						g_auto_backwash_rinse = rinse_limit(g_auto_backwash_rinse);
						g_auto_backwash_tail = WaterTiming_AdjustDuration(60U, 22U,
							&tail_percent);
						filter_sensor_low_tick = 0;  /* 重置计时 */
						rt_kprintf("[Auto backwash plan] interval=%us(%u%%) rinse=%us(%u%%) tail=%us(%u%%)\r\n",
							(unsigned)g_auto_backwash_interval, (unsigned)interval_percent,
							(unsigned)g_auto_backwash_rinse, (unsigned)rinse_percent,
							(unsigned)g_auto_backwash_tail, (unsigned)tail_percent);
					}
				}
			}
		}else if(Filter_Sensor != 0){
			filter_sensor_low_tick = 0;  /* 传感器恢复，重置计时 */
		}
		/* 自动反冲洗状态机 */
		if(auto_backwash_active == 1){
			switch(auto_backwash_state){
				case 0:{		//关循环（pump1内部自动关回水阀），开反冲洗电子球阀，开强排阀（与手动 case 0 对齐）
					rt_kprintf("Auto backwash state = %d\r\n",auto_backwash_state);
					CLOSE_Circulating_pump;			//关循环（pump1内部自动关回水阀）
					Filter_Valve_ON;				//打开电磁阀(DC2)
					g_action_lock = 1;				// 持锁
					auto_backwash_state = 1;
					auto_backwash_timeout = 0;
				}break;
				case 1:{		//5秒后开排污泵（与手动 case 1 对齐）
					auto_backwash_timeout++;
					if(auto_backwash_timeout >= AUTO_BACKWASH_SEWAGE_WAIT){
						Sewage_pump_ON;				//打开排污泵(DC3)
						auto_backwash_state = 2;
						auto_backwash_timeout = 0;
						rt_kprintf("Auto backwash state = 2\r\n");
					}
				}break;
				case 2:{		//根据One_Rinse_Time映射决定排污泵到冲洗泵间隔，开冲洗、关排污（与手动 case 2 对齐）
					auto_backwash_timeout++;
			if(auto_backwash_timeout >= g_auto_backwash_interval){
						rinse_out(1U);				//打开冲洗泵
						Sewage_pump_OFF;			//关闭排污泵
						auto_backwash_state = 3;
						auto_backwash_timeout = 0;
						rt_kprintf("Auto backwash state = 3\r\n");
					}
				}break;
				case 3:{		//5s后再开排污泵，再跑 One_Rinse_Time，关冲洗泵（与手动 case 3 对齐）
					auto_backwash_timeout++;
					if(auto_backwash_timeout == RC()->backwash_sewage_reon_sec){
						Sewage_pump_ON;				//再开排污泵
					}
					if(auto_backwash_timeout >= g_auto_backwash_rinse){
						auto_backwash_timeout = 0;
						g_auto_backwash_interval = 0;
						g_auto_backwash_rinse = 0;
						rinse_out(0U);				//关冲洗泵（排污泵继续开）
						auto_backwash_state = 4;
					}
				}break;
				case 4:{		//60秒后关排污泵（与手动 case 4 对齐）
					auto_backwash_timeout++;
					if(auto_backwash_timeout >= g_auto_backwash_tail){
						Sewage_pump_OFF;			//关排污泵
						auto_backwash_state = 5;
						auto_backwash_timeout = 0;
						g_auto_backwash_tail = 0;
					}
				}break;
				case 5:{		//5秒后关强排阀，清锁，完成（与手动 case 5 对齐，不上报）
					auto_backwash_timeout++;
					if(auto_backwash_timeout >= AUTO_BACKWASH_CLOSE_WAIT){
						Filter_Valve_OFF;			//关强排阀
						g_action_lock = 0;			// 清锁
						auto_backwash_active = 0;
						auto_backwash_state = 0;
						auto_backwash_timeout = 0;
						auto_backwash_daily_count++;	// 今日已触发次数 +1
						auto_backwash_last_done_tick = rt_tick_get() / RT_TICK_PER_SECOND;	// 记录完成时间(间隔检查用)
						rt_kprintf("Auto backwash completed (today %d/%d)\r\n",
							auto_backwash_daily_count, AUTO_BACKWASH_DAILY_MAX);
					}
				}break;
			}
		}

		/* 两个淡水机型共用补水状态机；分支 A 保持原有非互锁行为。 */
		auto_refill_process();

		/* ----- 一次性冲洗(Once_Rinse)逻辑 -----
		 * 极简反冲洗:只开 DC1,关循环泵(用户要求"不开循环泵")
		 * 持锁:让 PUMP_APP 不动循环泵,保持关
		 * ★ 2026-11-06: 启动前必须 g_action_lock == 0(与换水/反冲洗/排污互斥排队);
		 *   结束时只在"锁是自己设的"时才清, 不能替别的动作放锁。
		 * 10 秒冷却:防 App 持续发 1 死循环(否则设备关 DC1 几毫秒后又被 App 重新触发)
		 * App 发 0 可立即取消 */
		{
			uint32_t now = rt_tick_get() / RT_TICK_PER_SECOND;
			if(once_rinse_active == 0 && aliot_data.Once_Rinse == 1
				&& (now - once_rinse_last_done_tick) >= RC()->once_rinse_cooldown_sec
				&& g_action_lock == 0U){
				uint8_t rinse_percent;
				once_rinse_active = 1;
				once_rinse_timeout = 0;
				once_rinse_target = WaterTiming_AdjustDuration(get_rinse_timeout(), 30U,
					&rinse_percent);
				once_rinse_target = rinse_limit(once_rinse_target);
				CLOSE_Circulating_pump;			/* 极简反冲洗:关循环泵(用户要求) */
				g_action_lock = 1;					/* 持锁:让 PUMP_APP 不动循环泵,保持关 */
				once_rinse_holds_lock = 1U;			/* 记下: 这把锁是自己设的 */
				rinse_out(1U);
				rt_kprintf("Once_Rinse started, will run %us (%u%%)\r\n",
					(unsigned)once_rinse_target, (unsigned)rinse_percent);
			} else if(once_rinse_active == 1){
				/* 跑期间 App 主动发 0 取消(允许云端立即中断) */
				if(aliot_data.Once_Rinse == 0){
					rinse_out(0U);
					if(once_rinse_holds_lock != 0U){	/* 只清自己的锁 */
						g_action_lock = 0U;
						once_rinse_holds_lock = 0U;
					}
					once_rinse_active = 0;
					once_rinse_timeout = 0;
					once_rinse_target = 0;
					once_rinse_last_done_tick = now;		/* 也启动冷却,防被立刻重触发 */
					rt_kprintf("Once_Rinse cancelled by app (Once_Rinse=0)\r\n");
				} else {
					once_rinse_timeout++;
					if(once_rinse_timeout >= once_rinse_target){
						rinse_out(0U);
						if(once_rinse_holds_lock != 0U){	/* 只清自己的锁 */
							g_action_lock = 0U;
							once_rinse_holds_lock = 0U;
						}
						once_rinse_active = 0;
						once_rinse_timeout = 0;
						once_rinse_target = 0;
						aliot_data.Once_Rinse = 0;		/* 清标志 */
						Aliyun_Property_Reported("{\"Once_Rinse\":0}");
						once_rinse_last_done_tick = now;		/* 记录完成时间,启动 10 秒冷却 */
						rt_kprintf("Once_Rinse completed (cooldown %us)\r\n", (unsigned)RC()->once_rinse_cooldown_sec);
					}
				}
			}
		}

		/* ----- 手动反冲洗逻辑 ----- */
		if(aliot_data.Rinse.RinsePump == 1){		//判断反冲任务(不互斥,Once_Rinse 在跑时被其他动作打断会自己结束)
			// 反冲洗期间 CGQ1 状态不可信，清掉两侧 tick 让反冲洗结束后重新确认
			cgq1_low_start_tick = 0;
			cgq1_high_start_tick = 0;

			switch(RinsePump_state){
				case 0:{						//关循环（pump1内部自动关回水阀），开反冲洗电子球阀，开强排阀
					uint8_t interval_percent;
					uint8_t rinse_percent;
					uint8_t tail_percent;
					/* 互斥锁检查：手动换水或自动反冲洗在跑时，手动反冲洗排队等待 */
					if(g_action_lock != 0){
						break;		// 锁占用，不动硬件，停在 case 0 等下次主循环再查
					}
					rt_kprintf("RinsePump_state = %d [Fresh Embedded]\r\n",RinsePump_state);
					start_flag = 1;
					CLOSE_Circulating_pump;			//关循环（pump1内部自动关回水阀）
					Filter_Valve_ON;				//打开电磁阀(DC2)
					g_action_lock = 1;				// 持锁
					/* 手动动作同样在持锁后一次生成完整的 interval/rinse/tail 计划。 */
					g_backwash_interval = WaterTiming_AdjustDuration(
						get_backwash_interval(aliot_data.Rinse.One_Rinse_Time), 40U,
						&interval_percent);
					g_rinse_remaining = WaterTiming_AdjustDuration(
						get_rinse_timeout(), 41U, &rinse_percent);
					g_rinse_remaining = rinse_limit(g_rinse_remaining);
					g_backwash_tail = WaterTiming_AdjustDuration(30U, 42U,
						&tail_percent);
					RinsePump_state = 1;
					timeout = 0;
					rt_kprintf("[Manual backwash plan] interval=%us(%u%%) rinse=%us(%u%%) tail=%us(%u%%)\r\n",
						(unsigned)g_backwash_interval, (unsigned)interval_percent,
						(unsigned)g_rinse_remaining, (unsigned)rinse_percent,
						(unsigned)g_backwash_tail, (unsigned)tail_percent);
				}break;
				case 1:{						//5秒后开排污泵
					rt_kprintf("RinsePump_state = %d\r\n",RinsePump_state);
					timeout++;
					if(timeout >= AUTO_BACKWASH_SEWAGE_WAIT){
						Sewage_pump_ON;					//打开排污泵(DC3)
						RinsePump_state = 2;
						timeout = 0;
					}
				}break;
				case 2:{						//根据One_Rinse_Time映射决定排污泵到冲洗泵间隔
					rt_kprintf("RinsePump_state = %d\r\n",RinsePump_state);
					timeout++;
					if(timeout >= g_backwash_interval){
						rinse_out(1U);				//打开冲洗泵
						Sewage_pump_OFF;		//关闭排污泵
						RinsePump_state = 3;
						timeout = 0;
					}
				}break;
			case 3:{						//等待反冲洗时间到（由 One_Rinse_Time 决定），关冲洗泵，排污泵继续开
					rt_kprintf("RinsePump_state = %d\r\n",RinsePump_state);
					timeout++;
					if(timeout >= RC()->backwash_sewage_reon_sec)
					{
						Sewage_pump_ON;
					}
					if(timeout >= g_rinse_remaining){
						timeout = 0;
						rinse_out(0U);			//关冲洗泵（排污泵继续开）
						/* 回水阀由 PUMP_APP 接管时自动开 */
						RinsePump_state = 4;
						g_rinse_remaining = 0;
						g_backwash_interval = 0;
					}
				}break;
				case 4:{						//30秒后关排污泵
					rt_kprintf("RinsePump_state = %d\r\n",RinsePump_state);
					timeout++;
					if(timeout >= g_backwash_tail){
						Sewage_pump_OFF;			//关排污泵
						RinsePump_state = 5;
						timeout = 0;
						g_backwash_tail = 0;
					}
				}break;
				case 5:{						//5秒后关强排阀，动作完成
					rt_kprintf("RinsePump_state = %d\r\n",RinsePump_state);
					timeout++;
					if(timeout >= AUTO_BACKWASH_CLOSE_WAIT){
						Filter_Valve_OFF;			//关强排阀
						aliot_data.Rinse.RinsePump = 0;
						g_action_lock = 0;		// 清锁（手动反冲洗完成）
						start_flag = 0;
						Aliyun_Property_Reported("{\"RinsePump\":0}");
						rt_kprintf("RinsePump Completed\r\n");
						RinsePump_state = 0;
					}
				}break;
			}
		}else{
			/* 取消分支：start_flag==1 说明动作已持锁（已进 case 0+），需要清锁+立即关阀+立即上报
			 * start_flag==0 说明动作没持锁（被锁挡在 case 0 外，或动作已完成），不需要清锁 */
			RinsePump_state = 0;
			timeout = 0;
			g_rinse_remaining = 0;
			g_backwash_interval = 0;
			g_backwash_tail = 0;
			if(start_flag == 1){
				g_action_lock = 0;		// 清锁（持锁状态下被取消）
				start_flag = 0;
				Filter_Valve_OFF;
				Sewage_pump_OFF;
				rinse_out(0U);
				CLOSE_Circulating_pump;
				Aliyun_Property_Reported("{\"RinsePump\":0}");
			}
		}
		
#elif defined(SYS_TYPE_FRESH_CUBE) || defined(SYS_TYPE_SALTWATER)
		/* ========================================================================== */
		/*          分支 B/C：淡水无预埋超滤魔方 / 海水有预埋 - 共用自动反冲洗逻辑       */
		/*          RinsePump == 0 时：自动反冲洗一直在循环执行                         */
		/*          RinsePump == 1 时：手动触发额外冲洗一次，冲完继续自动                */
		/* ========================================================================== */
#ifdef SYS_TYPE_FRESH_CUBE
		/* OTA 从普通鱼缸切换到魔方后，旧版本可能留下 RinsePump=1 或半截动作。
		 * 首次进入线程只允许从安全空闲状态开始，避免 DC1 长开并永久占用动作锁。 */
		if(cube_startup_safe_reset != 0U){
			cube_startup_safe_reset = 0U;
			rinse_out(0U);
			Filter_Valve_OFF;
			Forced_Valve_OFF;
			Sewage_pump_OFF;
			RinsePump_state = 0U;
			start_flag = 0U;
			g_rinse_remaining = 0U;
			g_backwash_interval = 0U;
			g_backwash_tail = 0U;
			auto_rinse_active = 0U;
			auto_rinse_timer = 0U;
			auto_rinse_duration = 0U;
			auto_rinse_target = 0U;
			cube_rinse_total_guard = 0U;
			g_action_lock = 0U;
			/* 触发位是一次性命令，不能让旧普通版状态在新版本继续执行。 */
			aliot_data.Rinse.RinsePump = 0U;
			aliot_data.Once_Rinse = 0U;
			rt_kprintf("[Cube startup] stale rinse state cleared, DC1/DC2/DC3/DC6 OFF\r\n");
		}
		/* 魔方复用公共补水状态机，并开启动作互锁、超时及故障重试锁定。 */
		auto_refill_process();
#endif
		if (dev_cfg_feat(DEV_FEAT_PERIODIC_RINSE) != 0U
			&& auto_rinse_active == 0 && aliot_data.Rinse.RinsePump == 0) {

			// 空闲状态：计时等待触发
			uint32_t interval_time = (aliot_data.Rinse.interval_Time > 0)
									 ? aliot_data.Rinse.interval_Time
									 : AUTO_RINSE_INTERVAL_DEFAULT;
			auto_rinse_timer++;
			if (auto_rinse_timer >= interval_time && g_action_lock == 0U) {
				uint8_t rinse_percent;
				g_action_lock = 1U;
				auto_rinse_active = 1;
				auto_rinse_timer = 0;
				auto_rinse_duration = 0;
				cube_rinse_total_guard = 0U;
				auto_rinse_target = WaterTiming_AdjustDuration(get_rinse_timeout(), 50U,
					&rinse_percent);
				auto_rinse_target = rinse_limit(auto_rinse_target);
				rinse_out(1U);  // 开反冲洗泵
				rt_kprintf("Auto rinse pump started, will run for %u seconds (%u%%)\r\n",
					(unsigned)auto_rinse_target, (unsigned)rinse_percent);
			}
		} else if (auto_rinse_active == 1) {
			// 运行状态：计时运行时长
			auto_rinse_duration++;
			cube_rinse_total_guard++;
			if (auto_rinse_target == 0U ||
					auto_rinse_duration >= auto_rinse_target ||
					cube_rinse_total_guard >= CUBE_AUTO_RINSE_MAX_RUN_SEC) {
				rinse_out(0U);
				g_action_lock = 0U;
				auto_rinse_active = 0;
				auto_rinse_duration = 0;
				auto_rinse_timer = 0;
				cube_rinse_total_guard = 0U;
				rt_kprintf("Auto rinse pump stopped after %u seconds\r\n",
					(unsigned)auto_rinse_target);
				auto_rinse_target = 0;
			}
		}
		
		// 手动反冲洗控制（RinsePump == 1 时触发额外冲洗一次，根据 Rinse_Time 运行）
		if(aliot_data.Rinse.RinsePump == 1){
			if(RinsePump_state != 0U &&
				cube_rinse_total_guard < CUBE_MANUAL_RINSE_MAX_RUN_SEC){
				cube_rinse_total_guard++;
			}
			// 如果自动反冲洗正在运行，先停止它
			if (auto_rinse_active == 1) {
				rinse_out(0U);
				g_action_lock = 0U;
				auto_rinse_active = 0;
				auto_rinse_duration = 0;
				auto_rinse_timer = 0;
			}
			
			switch(RinsePump_state){
				case 0:{						//关循环，开反冲洗泵
					if(g_action_lock != 0U){
						break;
					}
					rt_kprintf("RinsePump_state = %d [Cube/Saltwater]\r\n",RinsePump_state);
					start_flag = 1;
					g_action_lock = 1U;
					// 保存当前循环泵状态
					if (sched_mod_on(&aliot_data, SCHED_MOD_CIRCULATION)) {
						saved_cir_pump_enabled = 1;
						saved_cir_pump_gear = sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION);
					} else {
						saved_cir_pump_enabled = 0;
						saved_cir_pump_gear = 0;
					}
					CLOSE_Circulating_pump;		//关循环泵
					rinse_out(1U);				//开反冲洗泵(DC1)
					/* 进入 case1 前一次性算出本次反冲洗时长，避免云端改值导致时序跳变 */
					{
						uint8_t rinse_percent;
						g_rinse_remaining = WaterTiming_AdjustDuration(get_rinse_timeout(), 51U,
							&rinse_percent);
						g_rinse_remaining = rinse_limit(g_rinse_remaining);
						rt_kprintf("[Manual Rinse] will run for %u seconds (%u%%)\r\n",
							(unsigned)g_rinse_remaining, (unsigned)rinse_percent);
					}
					RinsePump_state = 1;
					timeout = 0;
					cube_rinse_total_guard = 0U;
				}break;
				case 1:{						//等待反冲洗时间到（用缓存的 g_rinse_remaining，不再重读）
					rt_kprintf("RinsePump_state = %d\r\n",RinsePump_state);
					timeout++;
					if(g_rinse_remaining == 0U || timeout >= g_rinse_remaining ||
						cube_rinse_total_guard >= CUBE_MANUAL_RINSE_MAX_RUN_SEC){
						timeout = 0;
						rinse_out(0U);			//关反冲洗泵
						RinsePump_state = 2;
						g_rinse_remaining = 0;	/* 状态机推进，清缓存 */
					}
				}break;
				case 2:{						//5s后恢复循环泵
					timeout++;
					if(timeout >= AUTO_BACKWASH_RESTART_WAIT){
						timeout = 0;
						// 恢复循环泵到之前状态
						if (saved_cir_pump_enabled == 1) {
							OPEN_Circulating_pump(pump_gear_to_power(saved_cir_pump_gear));

						} else {
							CLOSE_Circulating_pump;
						}
						start_flag = 0;
						g_action_lock = 0U;
						aliot_data.Rinse.RinsePump = 0;
						Aliyun_Property_Reported("{\"RinsePump\":0}");
						RinsePump_state = 0;
					}
				}break;
			}
		} else {
			RinsePump_state = 0;
			timeout = 0;
			g_rinse_remaining = 0;	/* 兜底清缓存，防止下次进入时残留上次值 */
			if(start_flag == 1){
				start_flag = 0;
				g_action_lock = 0U;
				rinse_out(0U);
				// 恢复循环泵到之前状态
				if (saved_cir_pump_enabled == 1) {
					OPEN_Circulating_pump(pump_gear_to_power(saved_cir_pump_gear));
				} else {
					CLOSE_Circulating_pump;
				}
				Aliyun_Property_Reported("{\"RinsePump\":0}");
			}
		}
#endif
		
		/* 阶段上报(纯上报): 手动/自动两条状态机各报各的, 只有真正在跑的那条会生效 */
		work_stage_update(WORK_TASK_RINSE_MANUAL,
			(start_flag != 0U) ? (uint8_t)(RinsePump_state + 1U) : 0U);
		work_stage_update(WORK_TASK_RINSE_AUTO,
			(auto_backwash_active != 0U) ? (uint8_t)(auto_backwash_state + 1U) : 0U);

		rinse_duty_tick();
	rt_thread_mdelay(1000);
	}
}

int RinsePump_APP_init(void){
	rt_thread_t RinsePump_APPID;
	RinsePump_APPID = rt_thread_create("RinsePump_APP",                  
                           &RinsePump_entry, RT_NULL,
                           RINSEPUMP_APP_STACK_SIZE,
                           RINSEPUMP_APP_PRIORITY,
                           RINSEPUMP_APP_TIMESLICE);
    if (RinsePump_APPID != RT_NULL)
        rt_thread_startup(RinsePump_APPID);

    return RT_EOK;
}
INIT_APP_EXPORT(RinsePump_APP_init);

