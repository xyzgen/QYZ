#include "Feed.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"
#include "pump.h"
#include "input_output.h"

#define CLOSE_Feed 		FEED_OFF
#define OPEN_Feed 		FEED_ON

static uint8_t Week[8] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40};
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
}void Feed_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	while(1){
		static uint8_t last_Feed_state = 0;  // 0: 上次关闭, 1: 上次开启
		if(SCHED_ON(aliot_data.Feed) == 1){			//判断总开关
			if(aliot_data.Feed.days_mask & Week[RTC_ctrl.GetDate.WeekDay]){		//判断星期
				if(isTimeInRange(RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,&aliot_data.Feed)){	//判断是否在规定时间
					OPEN_Feed;		//打开喂食器
				}else{
					CLOSE_Feed;		//关闭喂食器
				}
			}else{
				CLOSE_Feed;		//关闭喂食器
			}
		}else{
			CLOSE_Feed;		//关闭喂食器
		}        // ========= 喂食器开启触发循环泵保护 10 分钟 =========
        // 当前喂食器总开关状态（只看开关位，不看时间掩码）
        uint8_t current_Feed_state = SCHED_ON(aliot_data.Feed) ? 1 : 0;

        // 从“关”变为“开”的瞬间触发
        if (last_Feed_state == 0 && current_Feed_state == 1)
        {
            // 停止循环泵 600 秒（10 分钟），到时自动恢复
            CirPump_StartProtect(600);
        }

        // 记录本次状态，供下次比较
        last_Feed_state = current_Feed_state;
		rt_thread_mdelay(1000);
	}
}



int Feed_APP_init(void){
	rt_thread_t Feed_APPID;
	
	Feed_APPID = rt_thread_create("Feed_APP",                  
                           &Feed_entry, RT_NULL,
                           GERM_APP_STACK_SIZE,
                           GERM_APP_PRIORITY,
                           GERM_APP_TIMESLICE);
    if (Feed_APPID != RT_NULL)
        rt_thread_startup(Feed_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Feed_APP_init);
