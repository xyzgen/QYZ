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

/* 2026-11: 走角色层, 第几路由设备配置 io.temp5 决定(默认 DC8) */
#define CLOSE_Temp5 	io_dc_write(DEV_DC_ROLE_TEMP5, 0U)
#define OPEN_Temp5 		io_dc_write(DEV_DC_ROLE_TEMP5, 1U)

static uint8_t Week[8] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40};
						//  0     1    2    3    4    5    6     日

void Temp5_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	while(1){
		if(sched_module_should_run(&aliot_data, SCHED_MOD_TEMP5,
				RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes,
				Week[RTC_ctrl.GetDate.WeekDay])){
				OPEN_Temp5;		//打开Temp5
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
