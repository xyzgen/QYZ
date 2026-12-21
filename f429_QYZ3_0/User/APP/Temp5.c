#include "Temp5.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"
#include "pump.h"
#include "input_output.h"

#define CLOSE_Temp5 	DC8_OFF
#define OPEN_Temp5 		DC8_ON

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

void Temp5_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	while(1){
		if(aliot_data.Temp5.Temp5 == 1){			//判断总开关
			if(aliot_data.Temp5.days_mask & Week[RTC_ctrl.GetDate.WeekDay]){		//判断星期
				if(isTimeInRange(RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,aliot_data.Temp5.time_param_1)){	//判断是否在规定时间
					OPEN_Temp5;		//打开Temp5
				}else{
					CLOSE_Temp5;		//关闭Temp5
				}
			}else{
				CLOSE_Temp5;		//关闭Temp5
			}
		}else{
			CLOSE_Temp5;		//关闭Temp5
		}
		rt_thread_mdelay(1000);
	}
}



int Temp5_APP_init(void){
	rt_thread_t Temp5_APPID;
	
	Temp5_APPID = rt_thread_create("Temp5_APP",                  
                           &Temp5_entry, RT_NULL,
                           GERM_APP_STACK_SIZE,
                           GERM_APP_PRIORITY,
                           GERM_APP_TIMESLICE);
    if (Temp5_APPID != RT_NULL)
        rt_thread_startup(Temp5_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Temp5_APP_init);
