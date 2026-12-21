#include "Temp6.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"
#include "pump.h"
#include "input_output.h"

/* 2026-11: 走角色层, 第几路由设备配置 io.temp6 决定(默认 DC7) */
#define CLOSE_Temp6 	io_dc_write(DEV_DC_ROLE_TEMP6, 0U)
#define OPEN_Temp6 		io_dc_write(DEV_DC_ROLE_TEMP6, 1U)

static uint8_t Week[8] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40};
						//  0     1    2    3    4    5    6     日

void Temp6_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	while(1){
		if(sched_module_should_run(&aliot_data, SCHED_MOD_TEMP6,
				RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes,
				Week[RTC_ctrl.GetDate.WeekDay])){
				OPEN_Temp6;		//打开Temp6
			}else{
				CLOSE_Temp6;		//关闭Temp6
			}
		rt_thread_mdelay(1000);
	}
}



int Temp6_APP_init(void){
	rt_thread_t Temp6_APPID;
	
	Temp6_APPID = rt_thread_create("Temp6_APP",                  
                           &Temp6_entry, RT_NULL,
                           GERM_APP_STACK_SIZE,
                           GERM_APP_PRIORITY,
                           GERM_APP_TIMESLICE);
    if (Temp6_APPID != RT_NULL)
        rt_thread_startup(Temp6_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Temp6_APP_init);
