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
/*
*	函数名称:Pump_gear_app
*	用途:设置水泵档位
*		参数:
                Pump_type  水泵控制函数指针，宏定义
                power      水泵档位
*	★ 2026-11: 原来的 switch 表(1->400 ... 7->1000)换成统一换算
*	   pump_gear_to_power(), 斜率/截距来自设备配置(pump.gear_offset/step),
*	   默认值与原表逐档一致, 所以行为不变。
*/
void Pump_gear_app(void (*Pump_type)(uint16_t), uint8_t power)
{
    if (power == 0U) {
        Pump_type(0);
        return;
    }
    Pump_type(pump_gear_to_power(power));
}

/* 当前命中窗口的档位: 段级 gear 非 0 用段级, 为 0 继承模块级档位.
 * 老格式下发里没有段级档位, 5 段的 gear 全是 0 -> 全部继承模块级,
 * 行为与"只有模块级档位"的量产固件完全一致. */
static uint8_t cur_hit_gear(uint8_t mod)
{
return sched_module_gear(&aliot_data, mod, RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes,
Week[RTC_ctrl.GetDate.WeekDay]);
}

void PUMP_APP_entry(void *parameter)
{
    //	RTC_ctrl.GetDate.WeekDay;
    while (1)
    {
        // 循环泵的档位控制逻辑
        if (sched_module_should_run(&aliot_data, SCHED_MOD_CIRCULATION,
                RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes,
                Week[RTC_ctrl.GetDate.WeekDay])
            && aliot_data.Change_Water.ChangeWater !=1 &&
            aliot_data.Rinse.RinsePump !=1 && g_action_lock == 0)
        { // 判断是否在规定时间
            if (aliot_data.Lack_water && dev_cfg_feat(DEV_FEAT_LACK_WATER_GUARD) != 0U && CGQ1_duration > (uint32_t)dev_cfg()->pump_lack_guard_sec)
            {
                Pump_gear_app(Circulating_pump, 0); // 缺水时关闭循环泵
            }
            else
            {
                Pump_gear_app(Circulating_pump, cur_hit_gear(SCHED_MOD_CIRCULATION)); // 开循环泵
            }
        }
        // 造浪泵的档位控制逻辑
        if (dev_cfg_feat(DEV_FEAT_WAVE_PUMP) != 0U &&
            sched_module_should_run(&aliot_data, SCHED_MOD_WAVEPUMP,
                RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes,
                Week[RTC_ctrl.GetDate.WeekDay])
            && aliot_data.Change_Water.ChangeWater !=1 &&
            aliot_data.Rinse.RinsePump !=1
#ifdef SYS_TYPE_FRESH_CUBE
				&& g_action_lock == 0
#endif
				)
        { // 判断是否在规定时间
            if (aliot_data.Filter_water && dev_cfg_feat(DEV_FEAT_LACK_WATER_GUARD) != 0U && CGQ1_duration > (uint32_t)dev_cfg()->pump_lack_guard_sec)
            {
                Pump_gear_app(Wave_pump, 0); // 缺水时关闭造浪泵
            }
            else
            {
                Pump_gear_app(Wave_pump, cur_hit_gear(SCHED_MOD_WAVEPUMP)); // 开造浪泵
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
