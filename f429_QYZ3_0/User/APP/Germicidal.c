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

static int isTimeInRange(int currentHour, int currentMinute,
    uint32_t time_param) {
uint16_t Star_Minute = time_param & 0xfff;
uint16_t End_Minute = time_param >> 12 & 0xfff;
if (currentHour*60+currentMinute >= Star_Minute && currentHour*60+currentMinute <= End_Minute) {
return 1;
} else {
return 0;
}
}


void Germicidal_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	while(1){
		if(aliot_data.Germicidal.Germicidal_lamp == 1){			//判断总开关
			if(aliot_data.Germicidal.days_mask & Week[RTC_ctrl.GetDate.WeekDay]){		//判断星期
				if(isTimeInRange(RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,aliot_data.Germicidal.time_param_1)){	//判断是否在规定时间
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
