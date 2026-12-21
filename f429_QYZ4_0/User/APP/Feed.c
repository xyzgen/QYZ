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

void Feed_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	while(1){
		static uint8_t last_Feed_state = 0;  // 0: 上次关闭, 1: 上次开启
		if((dev_cfg_feat(DEV_FEAT_FEED) != 0U) && sched_module_should_run(&aliot_data, SCHED_MOD_FEED,
				RTC_ctrl.GetTime.Hours, RTC_ctrl.GetTime.Minutes,
				Week[RTC_ctrl.GetDate.WeekDay])){
				OPEN_Feed;		//打开喂食器
			}else{
				CLOSE_Feed;		//关闭喂食器
			}        // ========= 喂食器开启触发循环泵保护 10 分钟 =========
        // 当前喂食器总开关状态（只看开关位，不看时间掩码）
        uint8_t current_Feed_state = sched_mod_on(&aliot_data, SCHED_MOD_FEED) ? 1 : 0;

        // 从“关”变为“开”的瞬间触发
        if (last_Feed_state == 0 && current_Feed_state == 1)
        {
            // 停止循环泵 600 秒（10 分钟），到时自动恢复
            CirPump_StartProtect(dev_cfg()->feed_pump_protect_sec);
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
