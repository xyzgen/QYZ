#include "Germicidal.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"
#include "pump.h"
#include "input_output.h"

#define CLOSE_Germicidal 		Germicidal_OFF
#define OPEN_Germicidal 		Germicidal_ON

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
}
void Germicidal_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	while(1){
		if(SCHED_ON(aliot_data.Germicidal) == 1){			//判断总开关
			if(aliot_data.Germicidal.days_mask & Week[RTC_ctrl.GetDate.WeekDay]){		//判断星期
				if(isTimeInRange(RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,&aliot_data.Germicidal)){	//判断是否在规定时间
					OPEN_Germicidal;		//打开杀菌灯
				}else{
					CLOSE_Germicidal;		//关闭杀菌灯
				}
			}else{
				CLOSE_Germicidal;		//关闭杀菌灯
			}
		}else{
			CLOSE_Germicidal;		//关闭杀菌灯
		}
		rt_thread_mdelay(1000);
	}
}



int Germicidal_APP_init(void){
	rt_thread_t Germicidal_APPID;
	
	Germicidal_APPID = rt_thread_create("Germicidal_APP",                  
                           &Germicidal_entry, RT_NULL,
                           GERM_APP_STACK_SIZE,
                           GERM_APP_PRIORITY,
                           GERM_APP_TIMESLICE);
    if (Germicidal_APPID != RT_NULL)
        rt_thread_startup(Germicidal_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Germicidal_APP_init);
