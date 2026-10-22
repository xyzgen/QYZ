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

#define Filter_Sensor		CGQ2			//清水仓水位
#define Sediment_Sensor		CGQ3			//沉淀仓水位

/* DC1~DC6 业务宏统一来自 sys_config.h（通过 aiot_mqtt_data.h 包含） */

#define Circulating_pump 		pump1		//循环泵

//#define CLOSE_Miry_pump 			Colse_pump2()		//排污泵
//#define OPEN_Miry_pump 				Open_pump2

/* 保存循环泵状态 */
static uint8_t saved_cir_pump_enabled = 0;
static uint8_t saved_cir_pump_gear = 0;
volatile uint8_t g_change_water_active = 0U;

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
#define MANUAL_CHANGE_WATER_PROCESS() \
do { \
	switch(ChangeWater_state){ \
		case 0:{						/* 关循环泵(自动关回水阀)，开强排阀 */ \
			/* 检查触发标志与互斥锁 */ \
			if((aliot_data.Change_Water.ChangeWater == 0) || \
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
			timeout = 0; \
			if(change_plan.short_mode != 0U){ \
				Filter_Valve_ON; \
				Sewage_pump_ON; \
				Back_water_UP; \
				Circulating_pump(700); /* pump1 保留阀门先开 5 秒的硬件保护 */ \
				pump2(700);	\
				ChangeWater_state = 6; \
				rt_kprintf("[Change short] four actuators ON, target=%u seconds\r\n", (unsigned)change_plan.total_sec); \
			}else{ \
				Circulating_pump(0);	/* 关主循环泵（pump1内部自动关回水阀） */ \
				pump2(0);	\
				Filter_Valve_ON;		/* 打开排污电子球阀 */ \
				ChangeWater_state = 1; \
			} \
		}break; \
		case 1:{						/* 等待5秒后开启排污泵 */ \
			rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state); \
			timeout++; \
			if(timeout >= 5){ \
				timeout = 0; \
				Sewage_pump_ON;				/* 打开排污泵 */ \
				ChangeWater_state = 2; \
			} \
		}break; \
		case 2:{						/* 排水 */ \
			rt_kprintf("ChangeWater_state = %d, timeout = %d\r\n",ChangeWater_state,timeout); \
			timeout++; \
			if((timeout > 0) && ((timeout - 55) % 60 == 0)){ \
				rt_kprintf("pumpoff\r\n"); \
				Sewage_pump_OFF; \
			} \
			if(timeout % 60 == 0){ \
				rt_kprintf("pumpon\r\n"); \
				Sewage_pump_ON; \
			} \
			if(timeout >= change_plan.backwater_sec){ \
				Back_water_UP;			/* 单独开回水阀(DC4) */ \
				rt_kprintf("ChangeWater_state = %d [Manual timeout=%d backwater UP]\r\n",ChangeWater_state,timeout); \
				ChangeWater_state = 3; \
			} \
		}break; \
		case 3:{						/* 开启循环泵前准备 */ \
			rt_kprintf("ChangeWater_state = %d, timeout = %d\r\n",ChangeWater_state,timeout); \
			timeout++; \
			if((timeout > 0) && ((timeout - 55) % 60 == 0)){ \
				rt_kprintf("pumpoff\r\n"); \
				Sewage_pump_OFF; \
			} \
			if(timeout % 60 == 0){ \
				rt_kprintf("pumpon\r\n"); \
				Sewage_pump_ON; \
			} \
			if(timeout >= change_plan.circulation_sec){ \
				Circulating_pump(700);	/* 启循环泵 */ \
				pump2(700); \
				rt_kprintf("ChangeWater_state = %d [Manual timeout=%d pump1(500)]\r\n",ChangeWater_state,timeout); \
				ChangeWater_state = 4; \
			} \
		}break; \
		case 4:{						/* 组合抽水与冲洗阶段 */ \
			rt_kprintf("ChangeWater_state = %d, timeout = %d\r\n",ChangeWater_state,timeout); \
			timeout++; \
			if((timeout > 0) && ((timeout - 55) % 60 == 0)){ \
				rt_kprintf("pumpoff\r\n"); \
				Sewage_pump_OFF; \
			} \
			if(timeout % 60 == 0){ \
				rt_kprintf("pumpon\r\n"); \
				Sewage_pump_ON; \
			} \
			if((timeout > 0) && ((timeout - 150) % 100 <= 50)){ \
				Wash_pump_UP; \
			} else { \
				Wash_pump_Down; \
			} \
			if(timeout >= change_plan.total_sec){ \
				Sewage_pump_OFF;		/* 关排污泵 */ \
				Wash_pump_UP;			/* 强制开反冲洗泵，收尾 30s */ \
				Circulating_pump(0);	/* 关循环泵 */ \
				pump2(0);	\
				Filter_Valve_OFF;		/* 关排污电子球阀 */ \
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
				if(CGQ1 == 0||timeout>=300){			/* 检测到高水位 */ \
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
				Filter_Valve_OFF; \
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
		if(PH_Value > 0.0f && PH_Value <= 14.0f &&
			aliot_data.TargetPH > 0.0f && aliot_data.TargetPH <= 14.0f &&
			PH_Value <= aliot_data.TargetPH && aliot_data.WorkMode == 0 &&
			aliot_data.Change_Water.ChangeWater == 0 &&
			aliot_data.Change_Water.One_Change_Water_Time > 0){
			PH_OutTime++;
			if(PH_OutTime > 30){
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
				Filter_Valve_OFF;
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
				Filter_Valve_OFF;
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
						Filter_Valve_ON;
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
					if(timeout >= 5){
						timeout = 0;
						Filter_Valve_ON;			//打开强排电子球阀
						ChangeWater_state = 2;
					}
				}break;
				case 2:{						//等待5秒后开排污泵
					rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state);
					timeout++;
					if(timeout >= 5){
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
						Filter_Valve_OFF;			//关闭强排电子球阀
						/* 回水阀由 pump1() 统一管理，此处无需再开 */
						ChangeWater_state = 4;
					}
				}break;
				case 4:{						//等待5秒后开循环泵，进入补水阶段
					rt_kprintf("ChangeWater_state = %d\r\n",ChangeWater_state);
					timeout++;
					if(timeout >= 5){
						timeout = 0;
						Circulating_pump(sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION) * 100 + (sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION) > 0 ? 300 : 0));
						ChangeWater_state = 5;
					}
				}break;
				case 5:{						//补水阶段：检测清水仓水位
					rt_kprintf("ChangeWater_state = %d [Saltwater - Refill]\r\n",ChangeWater_state);
					if(CGQ1 == 0){		//清水仓不在高水位
						Water_replenish_Valve_ON;
						ChangeWater_state = 6;
					}
				}break;
				case 6:{						//等待补水到高水位
					if(CGQ1 == 1){		//检测到高水位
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
						Filter_Valve_OFF;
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
			if(CGQ1 == 0 && start_flag == 0){
				Water_replenish_Valve_ON;
			}else if(CGQ1 == 1){
				Water_replenish_Valve_OFF;
			}
			
			ChangeWater_state = 0;
			timeout = 0;
			if(start_flag == 1){
				start_flag = 0;
				Filter_Valve_OFF;
				Sewage_pump_OFF;
				/* 回水阀由 pump1() 统一管理，此处无需再开 */
				Water_replenish_Valve_OFF;
				Circulating_pump(0);
				Aliyun_Property_Reported("{\"ChangeWater\":0}");
			}
		}
#endif
		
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
