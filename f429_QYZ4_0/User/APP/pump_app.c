#include "pump_app.h"
#include "aiot_mqtt_data.h"
#include "board_init.h"
#include "input_output.h"
#include "main.h"
#include "pump.h"
#include "rtc_ctrl.h"
#include "rtthread.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define Circulating_pump pump1 // 循环泵宏定义

#define Wave_pump pump2 // 造浪泵宏定义

rt_thread_t PUMP_APPID;
extern uint32_t CGQ1_duration, CGQ2_duration;
/* 反冲洗/换水持锁标志：持锁时(1) PUMP_APP 不要动循环泵,避免跟动作冲突 */
extern volatile uint8_t g_action_lock;
static uint8_t Week[8] = {0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40};
//  0     1    2    3    4    5    6     日
static int isTimeInRange(int currentHour, int currentMinute, const SchedModule *module) {
int now = currentHour * 60 + currentMinute;
uint8_t i;
/* 5 段任一命中即动作: 同一执行器的多段时间窗, 段与段之间没有优先级,
   重叠也只是"开"这一个动作. 某段 start==end 表示空窗口(未下发/已清除), 跳过. */
for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
if (module->start_min[i] == module->end_min[i]) {
continue;
}
if (now >= (int)module->start_min[i] && now <= (int)module->end_min[i]) {
return 1;
}
}
return 0;
}/*
*	函数名称:Pump_gear_app
*	用途:设置水泵档位
*		参数:
                Pump_type  水泵控制函数指针，宏定义
                power      水泵档位
*/
void Pump_gear_app(void (*Pump_type)(uint16_t), uint8_t power)
{
	//rt_kprintf("%s pump %d\r\n",Pump_type==pump1?"循环":"造浪",power);
    switch (power)
    {
    case 0: {
        Pump_type(0);
    }
    break;
    case 1: {
        Pump_type(400);
    }
    break;
    case 2: {
        Pump_type(500);
    }
    break;
    case 3: {
        Pump_type(600);
    }
    break;
    case 4: {
        Pump_type(700);
    }
    break;
    case 5: {
        Pump_type(800);
    }
    break;
    case 6: {
        Pump_type(900);
    }
    break;
    case 7: {
        Pump_type(1000);
    }
    break;
    }
}

void PUMP_APP_entry(void *parameter)
{
    //	RTC_ctrl.GetDate.WeekDay;
    while (1)
    {
        // 循环泵的档位控制逻辑
        if (SCHED_ON(aliot_data.CirculationPump) == 1 && aliot_data.Change_Water.ChangeWater !=1 &&
            aliot_data.Rinse.RinsePump !=1 && g_action_lock == 0)
        { // 判断日期匹配
            if (aliot_data.CirculationPump.days_mask & Week[RTC_ctrl.GetDate.WeekDay])
            { // 判断时间
                if (isTimeInRange(RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes,
                                  &aliot_data.CirculationPump))
                { // 判断是否在规定时间
										if (aliot_data.Lack_water && CGQ1_duration > 5)
										{
			//								rt_kprintf("1111111r\n");
												Pump_gear_app(Circulating_pump, 0); // 缺水时关闭循环泵
										}
										else
										{
			//								rt_kprintf("2222222\n");
												Pump_gear_app(Circulating_pump, SCHED_GEAR(aliot_data.CirculationPump)); // 开循环泵
										}
                }
                else
                {
			//						rt_kprintf("3333333\n");
                    Pump_gear_app(Circulating_pump, 0); // 关闭循环泵
                }
            }
            else
            {
			//					rt_kprintf("4444444\n");
									Pump_gear_app(Circulating_pump, 0); // 关闭循环泵
            }
        }
        else
        {
            /* 持锁(反冲洗/换水进行中)时,PUMP_APP 完全不碰循环泵,交给动作自己控制 */
            if (aliot_data.Change_Water.ChangeWater !=1 && aliot_data.Rinse.RinsePump !=1
                && g_action_lock == 0)
            {
			//				rt_kprintf("5555555\n");
                Pump_gear_app(Circulating_pump, 0); // 关闭循环泵
            }
        }
        // 造浪泵的档位控制逻辑
        if (SCHED_ON(aliot_data.WavePump) == 1 && aliot_data.Change_Water.ChangeWater !=1 &&
            aliot_data.Rinse.RinsePump !=1
#ifdef SYS_TYPE_FRESH_CUBE
				&& g_action_lock == 0
#endif
				)
        { // 判断日期匹配
            if (aliot_data.WavePump.days_mask & Week[RTC_ctrl.GetDate.WeekDay])
            { // 判断时间
                if (isTimeInRange(RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes, 
																	&aliot_data.WavePump))
                { // 判断是否在规定时间 //aliot_data.Filter_water
                    if (aliot_data.Filter_water && CGQ1_duration > 5)
										{
								//		rt_kprintf("66666666\n");
                        Pump_gear_app(Wave_pump, 0); // 缺水时关闭造浪泵
						
										}
                    else
										{
							//		rt_kprintf("7777777\n");		
                        Pump_gear_app(Wave_pump, SCHED_GEAR(aliot_data.WavePump)); // 开造浪泵
						
										}
                }
                else
                {
	//				rt_kprintf("8888888\n");
                    Pump_gear_app(Wave_pump, 0); // 关闭造浪泵
					
                }
            }
            else
            {
	//			rt_kprintf("999999\n");
                Pump_gear_app(Wave_pump, 0); // 关闭造浪泵
				
            }
        }
        else
        {
            if (aliot_data.Change_Water.ChangeWater !=1 && aliot_data.Rinse.RinsePump !=1
#ifdef SYS_TYPE_FRESH_CUBE
				&& g_action_lock == 0
#endif	
						)
            {
	//			rt_kprintf("101010101\n");
                Pump_gear_app(Wave_pump, 0); // 关闭造浪泵
				
            }
        }
        rt_thread_mdelay(1000);
    }
}

int PUMP_APP_init(void)
{
    PUMP_APPID = RT_NULL;

    PUMP_APPID = rt_thread_create("PUMP_APP", &PUMP_APP_entry, RT_NULL, PUMP_APP_STACK_SIZE, PUMP_APP_PRIORITY,
                                  PUMP_APP_TIMESLICE);
    if (PUMP_APPID != RT_NULL)
        rt_thread_startup(PUMP_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(PUMP_APP_init);
