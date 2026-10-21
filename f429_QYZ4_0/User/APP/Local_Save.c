#include "Local_Save.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"


#include "Local_Save.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"


void Local_Save_entry(void *parameter){
	rt_thread_mdelay(3000);
	while(1){
		/* 变化检测与快照都在 aiot_mqtt_data.c 里: 解析线程回执前同步落盘后,
		 * 这里就不会把同一次变化重复写一遍 */
		if (aliot_data_is_changed() != 0U) {
			aliot_data_save_now(&aliot_data);
		}
		rt_thread_mdelay(1000);
	}
}


int Local_Save_APP_init(void){
	rt_thread_t Local_Save_APPID;
	
	Local_Save_APPID = rt_thread_create("Local_Save_APP",                  
                           &Local_Save_entry, RT_NULL,
                           LOCAL_SAVE_APP_STACK_SIZE,
                           LOCAL_SAVE_APP_PRIORITY,
                           LOCAL_SAVE_APP_TIMESLICE);
    if (Local_Save_APPID != RT_NULL)
        rt_thread_startup(Local_Save_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Local_Save_APP_init);
