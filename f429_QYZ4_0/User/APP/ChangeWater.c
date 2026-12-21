#include "ChangeWater.h"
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
#include "Sensor.h"
#include "RinsePump.h"   // 访问 g_action_lock（与手动/自动反冲洗互斥）
#include "WaterTiming.h"
#include "work_stage.h"
#include "sewage_drain.h"
#include "dc_current.h"

/* 过滤仓/沉淀仓水位: 通道与取反都可配(默认还是 CGQ2/CGQ3) */
#define Filter_Sensor		io_cgq_read_role(DEV_CGQ_ROLE_FILTER)

/* DC1~DC6 业务宏统一来自 sys_config.h（通过 aiot_mqtt_data.h 包含） */

/* ★ 2026-11: 时序/阈值全部来自设备配置(默认值 = 原来写死的值) */
#define CW()                     (dev_cfg())

/* 排污泵所接物理通道的电流(A). 角色没接通道时按 0 A 处理:
 * "没接"绝不能被误判成"在抽水", 也不能被误判成"抽空". */
#define SEWAGE_CURRENT_A()       ((io_dc_port(DEV_DC_ROLE_DRAINAGE_PUMP) >= 1U) ? \
                                  dc_current_get_avg((dc_current_channel_t)(io_dc_port(DEV_DC_ROLE_DRAINAGE_PUMP) - 1U)) : 0.0f)

#define Circulating_pump 		pump1		//循环泵

//#define CLOSE_Miry_pump 			Colse_pump2()		//排污泵
//#define OPEN_Miry_pump 				Open_pump2

/* 保存循环泵状态 */
static uint8_t saved_cir_pump_enabled = 0;
static uint8_t saved_cir_pump_gear = 0;
volatile uint8_t g_change_water_active = 0U;

/* ========================================================================== */
/* ========================================================================== */
/* 流程状态上报(2026-11-06)                                                   */
/*   云端只下发一个开关, 本机多器件分阶段执行。                                     */
/*   两条属性, 每条一个数字:                                                  */
/*       change_water_status : 换水                                            */
/*       backwash_status     : 反冲洗(手动/自动共用)                            */
/*   编码 = 阶段 * 100 + 错误:                                                */
/*       0     空闲 / 已完成                                                  */
/*       N00   第 N 阶段进行中                                                */
/*       N0X   第 N 阶段出错, X = 毛病号(1..9, 见 docs/device_fault_codes.md)  */
/*   ★ 本段只读状态、只发上报, 不参与控制。                                    */
/* ========================================================================== */
static uint16_t s_flow_status[2];                        /* [0]=换水 [1]=反冲洗 */
static work_task_t s_active_task = WORK_TASK_NONE;       /* 当前在跑的任务 */
static uint8_t s_active_stage;                           /* 当前阶段(1..9) */
static uint8_t s_active_error;                           /* 0 = 无错, 否则毛病号 */
static uint8_t s_active_error_dev;                       /* 报错设备号(清除时匹配用) */

/* 排水阶段检测到"抽空"后置位: 状态机看到它就提前推进(2026-11-06) */
static uint8_t g_change_water_drained;

/* 阶段 5 的循环泵档位(70%起, 补水跟不上时逐级 +10%, 上限 100%) */
/* ★ 2026-11: 起始/步进/上限来自设备配置(pump.change_circ_power_*), 默认 700/100/1000 */
#define STAGE5_POWER_START   ((uint16_t)dev_cfg()->change_circ_power_start)
#define STAGE5_POWER_STEP    ((uint16_t)dev_cfg()->change_circ_power_step)
#define STAGE5_POWER_MAX     ((uint16_t)dev_cfg()->change_circ_power_max)
static uint16_t g_stage5_circ_power = 700U;

static int flow_index(work_task_t task)
{
    if (task == WORK_TASK_CHANGE_WATER) {
        return 0;
    }
    if ((task == WORK_TASK_RINSE_MANUAL) || (task == WORK_TASK_RINSE_AUTO)) {
        return 1;
    }
    return -1;
}

static void flow_status_publish(int index, uint16_t code)
{
    static const char *const names[2] = {"change_water_status", "backwash_status"};
    char payload[48];

    if ((index < 0) || (index > 1)) {
        return;
    }
    if (code == s_flow_status[index]) {
        return;
    }
    s_flow_status[index] = code;
    snprintf(payload, sizeof(payload), "{\"%s\":%u}", names[index], (unsigned)code);
    Aliyun_Property_Reported(payload);
    rt_kprintf("[FlowStatus] %s=%u\r\n", names[index], (unsigned)code);
}

void work_stage_update(work_task_t task, uint8_t stage)
{
    int index = flow_index(task);

    if (index < 0) {
        return;
    }
    if (stage == 0U) {
        /* 只有"自己占着"的任务才能清 0: RinsePump 线程每轮会同时汇报
         * 手动/自动两路, 另一路的 0 不能把正在跑的任务冲掉。 */
        if (s_active_task != task) {
            return;
        }
        s_active_task = WORK_TASK_NONE;
        s_active_stage = 0U;
        s_active_error = 0U;
        flow_status_publish(index, 0U);
        return;
    }
    if (stage > 9U) {
        stage = 9U;
    }
    s_active_task = task;
    s_active_stage = stage;
    flow_status_publish(index, (uint16_t)((uint16_t)stage * 100U + s_active_error));
}

/* 阶段失败: 把错误并进该流程的状态码(阶段*100 + 毛病号) */
void work_stage_fail(work_task_t task, uint8_t stage)
{
    int index = flow_index(task);

    if ((index < 0) || (stage == 0U)) {
        return;
    }
    s_active_task = task;
    s_active_stage = (stage > 9U) ? 9U : stage;
    s_active_error = 1U;        /* 未指定毛病时按"器件异常" */
    flow_status_publish(index,
                        (uint16_t)((uint16_t)s_active_stage * 100U + s_active_error));
}

uint16_t work_stage_current(void)
{
    int index = flow_index(s_active_task);
    return (index < 0) ? 0U : s_flow_status[index];
}

/* ---- 器件故障: 并入"当前流程的状态码" ---------------------------------- *
 * 用户已经在云端逐个器件上报了状态, 所以这里**不再单独发 fault_code**;
 * 只在有流程在跑时, 把毛病号写进该流程状态码的个位(如 308 = 第3阶段·卡泵)。
 * 没有流程在跑时只打一行日志(器件状态本来就有)。                          */
void work_fault_report(work_device_t dev, work_problem_t problem)
{
    int index;

    if ((dev <= WORK_DEV_NONE) || (problem == WORK_PROB_NONE)) {
        return;
    }
    rt_kprintf("[WorkFault] dev=%u problem=%u\r\n",
               (unsigned)dev, (unsigned)problem);
    if ((s_active_task == WORK_TASK_NONE) || (s_active_stage == 0U)) {
        return;
    }
    index = flow_index(s_active_task);
    if (index < 0) {
        return;
    }
    s_active_error = (uint8_t)problem;
    s_active_error_dev = (uint8_t)dev;      /* 记住是哪个设备报的, 清除时按它匹配 */
    flow_status_publish(index,
                        (uint16_t)((uint16_t)s_active_stage * 100U + s_active_error));
}

void work_fault_clear(work_device_t dev)
{
    int index;

    /* 只清除"报这个错的那台设备"; 否则 A 设备恢复会把 B 设备的故障码一起抹掉 */
    if ((s_active_task == WORK_TASK_NONE) || (s_active_stage == 0U) ||
        (s_active_error == 0U) || ((uint8_t)dev != s_active_error_dev)) {
        return;
    }
    index = flow_index(s_active_task);
    if (index < 0) {
        return;
    }
    s_active_error = 0U;
    flow_status_publish(index, (uint16_t)((uint16_t)s_active_stage * 100U));
}

uint16_t work_fault_current(void)
{
    return (uint16_t)s_active_error;
}

/* ========================================================================== */
/* 排污泵抽空检测(2026-11-06)                                                  */
/*   干抽时泵会"抽一下停一下" -> DC3 电流在高/低之间来回跳。                     */
/*   统计循环次数, 到 N 次且抽够最短时间 -> 判定抽空。                          */
/*   ★ 判定结果: 阶段2/3 = 提前进入下一步; 阶段5 = 循环泵逐级提档。            */
/* ========================================================================== */
/* ★ 2026-11: 抽空判据的电流阈值/循环次数/最短时间全部来自设备配置(默认值不变) */
#define SEWAGE_DRAIN_ARM_A       ((float)dev_cfg()->sewage_drain_arm_ma / 1000.0f)
#define SEWAGE_DRAIN_OFF_A       ((float)dev_cfg()->sewage_drain_off_ma / 1000.0f)
#define SEWAGE_DRAIN_CYCLES      ((uint8_t)dev_cfg()->sewage_drain_cycles)
#define SEWAGE_DRAIN_MIN_MS      ((uint32_t)dev_cfg()->sewage_drain_min_sec * 1000U)
#define SEWAGE_DRAIN_DIAG_MS     5000U   /* 诊断打印间隔(纯日志, 不参与判定) */
#define SEWAGE_DRAIN_STALL_MS    ((uint32_t)dev_cfg()->sewage_drain_stall_sec * 1000U)

typedef struct {
    uint8_t  started;
    uint8_t  armed;      /* 见过"在抽水" */
    uint8_t  dipped;     /* 命令 ON 期间见过"掉下去" */
    uint8_t  cycles;     /* "抽-停-抽"循环次数 */
    uint8_t  stalled;    /* 1 = 命令抽水但电流持续为 0 */
    uint8_t  stall_reported;
    uint32_t begin_ms;
    uint32_t diag_ms;
    uint32_t last_ms;
    uint32_t stall_ms;
} sewage_drain_t;

static sewage_drain_t s_drain;

void sewage_drain_begin(uint32_t now_ms)
{
    rt_memset(&s_drain, 0, sizeof(s_drain));
    s_drain.started = 1U;
    s_drain.begin_ms = now_ms;
    s_drain.diag_ms = now_ms;
    s_drain.last_ms = now_ms;
}

uint8_t sewage_drain_update(uint32_t now_ms, float amp, uint8_t commanded_on)
{
    uint32_t dt = 0U;

    if (s_drain.started == 0U) {
        return 0U;
    }
    dt = now_ms - s_drain.last_ms;
    s_drain.last_ms = now_ms;

    /* ★ 主动停泵(保活复位)期间: 不做任何判定。
     *   否则 "每 60 s 主动停 5 s" 会被当成一次抽空循环, 也会被当成"泵停了"。 */
    if (commanded_on == 0U) {
        s_drain.dipped = 0U;
        s_drain.stall_ms = 0U;
        if (s_drain.stall_reported != 0U) {
            s_drain.stall_reported = 0U;
            s_drain.stalled = 0U;
            work_fault_clear(WORK_DEV_SEWAGE_PUMP);
        }
        return 0U;
    }

    if (amp > SEWAGE_DRAIN_ARM_A) {
        if (s_drain.dipped != 0U) {
            s_drain.cycles++;
            s_drain.dipped = 0U;
        }
        s_drain.armed = 1U;
        s_drain.stall_ms = 0U;
        if (s_drain.stall_reported != 0U) {
            s_drain.stall_reported = 0U;
            s_drain.stalled = 0U;
            work_fault_clear(WORK_DEV_SEWAGE_PUMP);
        }
    } else if (amp < SEWAGE_DRAIN_OFF_A) {
        if (s_drain.armed != 0U) {
            s_drain.dipped = 1U;
        }
        /* ★ 命令 ON 却持续没电流 -> 泵彻底停了(干抽保护锁死/断线),
         *   这不是"抽空", 要报故障。 */
        s_drain.stall_ms += dt;
        if ((s_drain.stall_ms >= SEWAGE_DRAIN_STALL_MS) &&
            (s_drain.stall_reported == 0U)) {
            s_drain.stalled = 1U;
            s_drain.stall_reported = 1U;
            rt_kprintf("[Drain] pump STALLED (commanded ON, no current for %u ms)\r\n",
                       (unsigned)s_drain.stall_ms);
            work_fault_report(WORK_DEV_SEWAGE_PUMP, WORK_PROB_DRY_RUN);
        }
    } else {
        s_drain.stall_ms = 0U;
    }

    if ((now_ms - s_drain.diag_ms) >= SEWAGE_DRAIN_DIAG_MS) {
        s_drain.diag_ms = now_ms;
        rt_kprintf("[Drain] amp=%u mA cycles=%u stalled=%u elapsed=%u s\r\n",
                   (unsigned)((amp * 1000.0f) + 0.5f),
                   (unsigned)s_drain.cycles, (unsigned)s_drain.stalled,
                   (unsigned)((now_ms - s_drain.begin_ms) / 1000U));
    }

    if (((now_ms - s_drain.begin_ms) >= SEWAGE_DRAIN_MIN_MS) &&
        (s_drain.cycles >= SEWAGE_DRAIN_CYCLES)) {
        s_drain.started = 0U;
        return 1U;
    }
    return 0U;
}

void sewage_drain_end(void)
{
    s_drain.started = 0U;
}

uint8_t sewage_drain_cycles(void)
{
    return s_drain.cycles;
}

uint8_t sewage_drain_is_stalled(void)
{
    return s_drain.stalled;
}

/* ========================================================================== */
/*          手动换水逻辑宏定义（分支A和分支B共用）                               */
/*
 * 时间轴（timeout 从排污泵启动后累计，不包含前面的固定 5 秒安全等待）：
 *   0 -> backwater_sec       ：排水，到点打开回水阀；
 *   -> circulation_sec       ：继续排水，到点打开循环泵；
 *   -> total_sec             ：继续排水，到点关闭排污泵和强排阀；
 *   -> 液位满足              ：进入最后冲洗；
 *   -> final_rinse_sec       ：关闭冲洗泵，释放互斥锁并完成。
 * backwater_sec/circulation_sec/total_sec 都是累计时刻，不是各段单独时长。
 */
/* ========================================================================== */
/* 智能强排换水(smart_force=1): 流程和普通换水一样, 只是"排污阀"换成"强排阀".
 *   普通: 开 drainage_valve(排污阀) 排水
 *   强排: 开 force_valve(强排阀) 排水, 排污阀保持关闭
 * 关闭时两个都关, 防止模式中途切换导致某个阀卡在开状态。 */
#define DRAIN_VALVE_ON()   do { \
		rt_kprintf("[CW] drain valve = %s (smart_force=%u)\r\n", \
				   (aliot_data.smart_force != 0U) ? "FORCE(force_valve)" : "DRAIN(drainage_valve)", \
				   (unsigned)aliot_data.smart_force); \
		if (aliot_data.smart_force != 0U) { Forced_Valve_ON; } else { Filter_Valve_ON; } } while (0)
#define DRAIN_VALVE_OFF()  do { Filter_Valve_OFF; Forced_Valve_OFF; } while (0)

#define MANUAL_CHANGE_WATER_PROCESS() \
do { \
	switch(ChangeWater_state){ \
		case 0:{						/* 关循环泵(自动关回水阀)，开强排阀 */ \
			/* 检查触发标志与互斥锁 */ \
			if((dev_cfg_feat(DEV_FEAT_CHANGE_WATER) == 0U) || \
			   (aliot_data.Change_Water.ChangeWater == 0) || \
			   (aliot_data.Change_Water.One_Change_Water_Time == 0) || \
			   (action_lock_try_acquire_for_change_water() == 0U)){ \
				break;		/* 未收到指令或锁占用，保持待机 */ \
			} \
			rt_kprintf("ChangeWater_state = %d [Manual]\r\n",ChangeWater_state); \
			start_flag = 1; \
			/* 启动瞬间锁定本次计划；后续只读 change_plan，不再读取云端时间和水质。 */ \
			WaterTiming_BuildChangePlan(aliot_data.Change_Water.One_Change_Water_Time, &change_plan); \
			rt_kprintf("[Change plan] received=%u corrected=%u quality=%u%% short=%u stages=%u/%u final=%u\r\n", \
				(unsigned)aliot_data.Change_Water.One_Change_Water_Time, \
				(unsigned)change_plan.total_sec, (unsigned)change_plan.quality_percent, \
				(unsigned)change_plan.short_mode, \
				(unsigned)change_plan.backwater_sec, (unsigned)change_plan.circulation_sec, \
				(unsigned)change_plan.final_rinse_sec); \
			g_change_water_active = 1U; \
			g_change_water_drained = 0U; \
			g_stage5_circ_power = STAGE5_POWER_START; \
			timeout = 0; \
			if(change_plan.short_mode != 0U){ \
				DRAIN_VALVE_ON(); \
				Sewage_pump_ON; \
				Back_water_UP; \
				Circulating_pump(700); /* pump1 保留阀门先开 5 秒的硬件保护 */ \
				pump2((uint16_t)dev_cfg()->change_circ_power_start);	\
				ChangeWater_state = 6; \
				rt_kprintf("[Change short] four actuators ON, target=%u seconds\r\n", (unsigned)change_plan.total_sec); \
			}else{ \
				Circulating_pump(0);	/* 关主循环泵（pump1内部自动关回水阀） */ \
				pump2(0);	\
				DRAIN_VALVE_ON();		/* 打开排污电子球阀 */ \
				ChangeWater_state = 1; \
			} \
		}break; \
		case 1:{						/* 等待5秒后开启排污泵 */ \
			rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state); \
			timeout++; \
			if(timeout >= CW()->change_valve_wait_sec){ \
				timeout = 0; \
				Sewage_pump_ON;				/* 打开排污泵 */ \
				ChangeWater_state = 2; \
			} \
		}break; \
		case 2:{						/* 排水 */ \
			rt_kprintf("ChangeWater_state = %d, timeout = %d\r\n",ChangeWater_state,timeout); \
			timeout++; \
			if((g_change_water_drained != 0U) || (timeout >= change_plan.backwater_sec)){ \
				Back_water_UP;			/* 单独开回水阀(DC4) */ \
				rt_kprintf("ChangeWater_state = %d [Manual timeout=%d backwater UP]\r\n",ChangeWater_state,timeout); \
				ChangeWater_state = 3; \
			} \
		}break; \
		case 3:{						/* 开启循环泵前准备 */ \
			rt_kprintf("ChangeWater_state = %d, timeout = %d\r\n",ChangeWater_state,timeout); \
			timeout++; \
			if((g_change_water_drained != 0U) || (timeout >= change_plan.circulation_sec)){ \
				g_stage5_circ_power = STAGE5_POWER_START;	/* 阶段5 起始档位; 跟不上再提 */ \
				Circulating_pump(g_stage5_circ_power); \
				pump2((uint16_t)dev_cfg()->change_circ_power_start); \
				rt_kprintf("ChangeWater_state = %d [Manual timeout=%d pump1(500)]\r\n",ChangeWater_state,timeout); \
				ChangeWater_state = 4; \
			} \
		}break; \
		case 4:{						/* 组合抽水与冲洗阶段 */ \
			rt_kprintf("ChangeWater_state = %d, timeout = %d\r\n",ChangeWater_state,timeout); \
			timeout++; \
			if((timeout > CW()->change_pulse_start_sec) && (((timeout - CW()->change_pulse_start_sec) % CW()->change_pulse_period_sec) <= CW()->change_pulse_on_sec)){ \
				Wash_pump_UP; \
			} else { \
				Wash_pump_Down; \
			} \
			if(timeout >= change_plan.total_sec){ \
				Sewage_pump_OFF;		/* 关排污泵 */ \
				Wash_pump_UP;			/* 强制开反冲洗泵，收尾 30s */ \
				Circulating_pump(0);	/* 关循环泵 */ \
				pump2(0);	\
				DRAIN_VALVE_OFF();		/* 关排污电子球阀 */ \
				rt_kprintf("ChangeWater_state = %d [Manual timeout=%d final rinse start]\r\n",ChangeWater_state,timeout); \
				ChangeWater_state = 5; \
				timeout = 0;			/* 清零，给 case 6 计时用 */ \
			} \
		}break; \
		case 5:{						/* 最终冲洗与水位检测 */ \
			timeout++; \
			if(timeout >= change_plan.final_rinse_sec){ \
				Wash_pump_Down;			/* 修正：关闭反冲洗泵 */ \
				rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state); \
				if(SENSOR_CLEAN_WATER == 0||timeout>=CW()->change_high_water_timeout_sec){			/* 检测到高水位 */ \
					start_flag = 0; \
					aliot_data.Change_Water.ChangeWater = 0; \
					g_change_water_active = 0U; \
					action_lock_release_after_change_water(); \
					Aliyun_Property_Reported("{\"ChangeWater\":0}"); \
					rt_kprintf("Change water completed\r\n"); \
					ChangeWater_state = 0; \
					timeout = 0; \
				} \
			} \
		}break; \
		case 6:{						/* 短时模式：四执行器持续运行，到时统一关断 */ \
			timeout++; \
			if(timeout >= change_plan.total_sec){ \
				Sewage_pump_OFF; \
				DRAIN_VALVE_OFF(); \
				Circulating_pump(0); /* 同时关闭循环泵和回水阀 */ \
				pump2(0);	\
				Wash_pump_Down; \
				start_flag = 0; \
				aliot_data.Change_Water.ChangeWater = 0; \
				g_change_water_active = 0U; \
				action_lock_release_after_change_water(); \
				ChangeWater_state = 0; \
				timeout = 0; \
				Aliyun_Property_Reported("{\"ChangeWater\":0}"); \
				rt_kprintf("[Change short] completed, all actuators OFF\r\n"); \
			} \
		}break; \
	} \
} while(0)

void ChangeWater_entry(void *parameter){
	uint8_t ChangeWater_state = 0;
	uint32_t timeout = 0;
	uint8_t start_flag = 0;
	uint32_t PH_OutTime = 0;
	WaterTimingChangePlan change_plan = {0};

	while(1){
#ifdef SYS_TYPE_FRESH_EMBEDDED
		/* ========================================================================== */
/*          分支 A：淡水有预埋版本 - 自动/手动换水                               */
		/*          注：换水间隔和互斥逻辑由小程序处理，固件仅作为执行器                  */
		/* ========================================================================== */
		
		// 自动换水触发：PH超标（间隔限制由小程序控制）
		if(dev_cfg_feat(DEV_FEAT_PH_CHANGE_WATER) != 0U &&
			PH_Value > 0.0f && PH_Value <= 14.0f &&
			aliot_data.TargetPH > 0.0f && aliot_data.TargetPH <= 14.0f &&
			PH_Value <= aliot_data.TargetPH && aliot_data.WorkMode == 0 &&
			aliot_data.Change_Water.ChangeWater == 0 &&
			aliot_data.Change_Water.One_Change_Water_Time > 0){
			PH_OutTime++;
			if(PH_OutTime > CW()->change_ph_trigger_sec){
				PH_OutTime = 0;
				aliot_data.Change_Water.ChangeWater = 1;
				Aliyun_Property_Reported("{\"ChangeWater\":1}");
			}
		}else{
			PH_OutTime = 0;
		}
		
		if(aliot_data.Change_Water.ChangeWater == 1 &&
			aliot_data.Change_Water.One_Change_Water_Time > 0){
			PH_OutTime = 0;
			rt_kprintf("ChangeWater = %d,g_action_lock = %d\r\n",aliot_data.Change_Water.ChangeWater,g_action_lock);
			MANUAL_CHANGE_WATER_PROCESS();  /* 调用共用的手动换水逻辑 */
		}else{
			/* 取消分支：start_flag==1 说明动作已持锁（已进 case 0+），需要清锁+立即关阀+立即上报
			 * start_flag==0 说明动作没持锁（被锁挡在 case 0 外，或动作已完成），不需要清锁 */
			ChangeWater_state = 0;
			timeout = 0;
			if(start_flag == 1){
				g_change_water_active = 0U;
				action_lock_release_after_change_water();
				start_flag = 0;
				Sewage_pump_OFF;
				Wash_pump_Down;		// 反冲洗泵可能在 case 4 期间被打开, 立即关
				DRAIN_VALVE_OFF();
				/* 循环泵:如果还没进 case 4, 保持当前关状态;如果已进 case 4, 关掉 */
				Circulating_pump(0);
				Aliyun_Property_Reported("{\"ChangeWater\":0}");
			}
		}
		
#elif defined(SYS_TYPE_FRESH_CUBE)
		/* ========================================================================== */
		/* 分支 B：淡水无预埋超滤魔方版本 - 不允许自动换水，只有手动换水              */
		/* ========================================================================== */
		PH_OutTime = 0;  // 禁用自动换水
		
		if(aliot_data.Change_Water.ChangeWater == 1 &&
			aliot_data.Change_Water.One_Change_Water_Time > 0){
			MANUAL_CHANGE_WATER_PROCESS();  /* 调用共用的手动换水逻辑 */
		}else{
			ChangeWater_state = 0;
			timeout = 0;
			if(start_flag == 1){
				g_change_water_active = 0U;
				action_lock_release_after_change_water();
				start_flag = 0;
				DRAIN_VALVE_OFF();
				Sewage_pump_OFF;
				Wash_pump_Down;		// 反冲洗泵可能在 case 4 期间被打开, 立即关
				/* 回水阀由 pump1() 统一管理，此处无需再开 */
				Circulating_pump(0);
				Aliyun_Property_Reported("{\"ChangeWater\":0}");
			}
		}
		
#elif defined(SYS_TYPE_SALTWATER)
		/* ========================================================================== */
/*          分支 C：海水有预埋版本 - 排水与补水联动                                */
		/* ========================================================================== */
		
		if(aliot_data.Change_Water.ChangeWater == 1 &&
			aliot_data.Change_Water.One_Change_Water_Time > 0){
			switch(ChangeWater_state){
				case 0:{						//排水开始：关循环泵（pump1内部自动关回水阀）
					rt_kprintf("ChangeWater_state = %d [Saltwater - Drain Start]\r\n",ChangeWater_state);
					start_flag = 1;
					WaterTiming_BuildChangePlan(aliot_data.Change_Water.One_Change_Water_Time, &change_plan);
					rt_kprintf("[Change plan] received=%u corrected=%u quality=%u%%\r\n",
						(unsigned)aliot_data.Change_Water.One_Change_Water_Time,
						(unsigned)change_plan.total_sec, (unsigned)change_plan.quality_percent);
					timeout = 0;
					if(change_plan.short_mode != 0U){
						DRAIN_VALVE_ON();
						Sewage_pump_ON;
						Back_water_UP;
						Circulating_pump(700); /* pump1 保留阀门先开 5 秒的硬件保护 */
						ChangeWater_state = 7;
						rt_kprintf("[Change short] four actuators ON, target=%u seconds\r\n",
							(unsigned)change_plan.total_sec);
					}else{
						Circulating_pump(0);		//关主循环泵（pump1内部自动关回水阀）
						ChangeWater_state = 1;
					}
				}break;
				case 1:{						//等待5秒后开强排阀
					rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state);
					timeout++;
					if(timeout >= CW()->change_valve_wait_sec){
						timeout = 0;
						DRAIN_VALVE_ON();			//打开强排电子球阀
						ChangeWater_state = 2;
					}
				}break;
				case 2:{						//等待5秒后开排污泵
					rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state);
					timeout++;
					if(timeout >= CW()->change_valve_wait_sec){
						timeout = 0;
						Sewage_pump_ON;				//打开排污泵
						ChangeWater_state = 3;
					}
				}break;
				case 3:{						//执行排水（通过时间计量）
					rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state);
					timeout++;
					if(timeout >= change_plan.total_sec){
						timeout = 0;
						Sewage_pump_OFF;			//关闭排污泵
						DRAIN_VALVE_OFF();			//关闭强排电子球阀
						/* 回水阀由 pump1() 统一管理，此处无需再开 */
						ChangeWater_state = 4;
					}
				}break;
				case 4:{						//等待5秒后开循环泵，进入补水阶段
					rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state);
					timeout++;
					if(timeout >= CW()->change_valve_wait_sec){
						timeout = 0;
						Circulating_pump(sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION) * 100 + (sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION) > 0 ? 300 : 0));
						ChangeWater_state = 5;
					}
				}break;
				case 5:{						//补水阶段：检测清水仓水位
					rt_kprintf("ChangeWater_state = %d [Saltwater - Refill]\r\n",ChangeWater_state);
					if(SENSOR_CLEAN_WATER == 0){		//清水仓不在高水位
						Water_replenish_Valve_ON;
						ChangeWater_state = 6;
					}
				}break;
				case 6:{						//等待补水到高水位
					if(SENSOR_CLEAN_WATER == 1){		//检测到高水位
						Water_replenish_Valve_OFF;
						start_flag = 0;
						aliot_data.Change_Water.ChangeWater = 0;
						Aliyun_Property_Reported("{\"ChangeWater\":0}");
						rt_kprintf("Change water completed [Saltwater]\r\n");
						ChangeWater_state = 0;
					}
				}break;
				case 7:{						//短时模式：四执行器持续运行，到时统一关断
					timeout++;
					if(timeout >= change_plan.total_sec){
						Sewage_pump_OFF;
						DRAIN_VALVE_OFF();
						Circulating_pump(0);
						Water_replenish_Valve_OFF;
						start_flag = 0;
						aliot_data.Change_Water.ChangeWater = 0;
						ChangeWater_state = 0;
						timeout = 0;
						Aliyun_Property_Reported("{\"ChangeWater\":0}");
						rt_kprintf("[Change short] completed, all actuators OFF [Saltwater]\r\n");
					}
				}break;
			}
		}else{
			// 日常蒸发补水
			if(SENSOR_CLEAN_WATER == 0 && start_flag == 0){
				Water_replenish_Valve_ON;
			}else if(SENSOR_CLEAN_WATER == 1){
				Water_replenish_Valve_OFF;
			}
			
			ChangeWater_state = 0;
			timeout = 0;
			if(start_flag == 1){
				start_flag = 0;
				DRAIN_VALVE_OFF();
				Sewage_pump_OFF;
				/* 回水阀由 pump1() 统一管理，此处无需再开 */
				Water_replenish_Valve_OFF;
				Circulating_pump(0);
				Aliyun_Property_Reported("{\"ChangeWater\":0}");
			}
		}
#endif
		
		/* 排污泵"抽一下停一下"检测(2026-11-06)
		 *   阶段 2/3(纯排水): 检出 = 抽干了 -> 提前进入下一步;
		 *   阶段 5(边进边排): 检出 = 补水跟不上 -> 循环泵提一档(70%->80%->...->100%)。
		 *   ★ 两个阶段的动作不同, 不能混用。 */
		if ((ChangeWater_state == 2U) || (ChangeWater_state == 3U)) {
			if (s_drain.started == 0U) {
				sewage_drain_begin(HAL_GetTick());
			}
			if (sewage_drain_update(HAL_GetTick(),
				SEWAGE_CURRENT_A(), 1U) != 0U) {
				g_change_water_drained = 1U;
				rt_kprintf("[Drain] DRAINED -> advance to next stage\r\n");
			}
		} else if (ChangeWater_state == 4U) {
			/* 阶段 5: 补水跟不上(排污泵又开始抽停) -> 循环泵逐级提档 */
			if (s_drain.started == 0U) {
				sewage_drain_begin(HAL_GetTick());
			}
			if (sewage_drain_update(HAL_GetTick(),
				SEWAGE_CURRENT_A(), 1U) != 0U) {
				if (g_stage5_circ_power < STAGE5_POWER_MAX) {
					g_stage5_circ_power = (uint16_t)(g_stage5_circ_power + STAGE5_POWER_STEP);
					if (g_stage5_circ_power > STAGE5_POWER_MAX) {
						g_stage5_circ_power = STAGE5_POWER_MAX;
					}
					Circulating_pump(g_stage5_circ_power);
					rt_kprintf("[Drain] refill lagging -> circulation %u%%\r\n",
						(unsigned)(g_stage5_circ_power / 10U));
				}
				sewage_drain_begin(HAL_GetTick());   /* 提档后重新观察一轮 */
			}
		} else {
			sewage_drain_end();
			g_change_water_drained = 0U;
		}

		/* 阶段上报(纯上报): 进行中报 state+1, 空闲报 0 */
		work_stage_update(WORK_TASK_CHANGE_WATER,
			((start_flag != 0U) || (aliot_data.Change_Water.ChangeWater != 0U))
				? (uint8_t)(ChangeWater_state + 1U) : 0U);

		rt_thread_mdelay(1000);
	}
}

int ChangeWater_APP_init(void){
	rt_thread_t ChangeWater_APPID;
	
	ChangeWater_APPID = rt_thread_create("ChangeWater_APP",                  
                           &ChangeWater_entry, RT_NULL,
                           CHANGEWATER_APP_STACK_SIZE,
                           CHANGEWATER_APP_PRIORITY,
                           CHANGEWATER_APP_TIMESLICE);
    if (ChangeWater_APPID != RT_NULL)
        rt_thread_startup(ChangeWater_APPID);

    return RT_EOK;
}
INIT_APP_EXPORT(ChangeWater_APP_init);
