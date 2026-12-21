#include "Local_Save.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"


struct Aliot_data aliot_data_old;

void Local_Save_entry(void *parameter){
	rt_thread_mdelay(3000);
	aliot_data_old = aliot_data;
	void *old_p = &(aliot_data_old);
	void *current_p = &(aliot_data);
	old_p = (void *)((char *)old_p + sizeof(long long));
	current_p = (void *)((char *)current_p + sizeof(long long));
	/* 注: 喂食开关/停泵时间在 g_feed 里, 不在 Aliot_data 中,
	 * 所以开关变化不会触发 Flash 写(写 Flash 期间 CPU 取指会卡住, 容易顶掉 MQTT)。 */
	while(1){
		if(memcmp(old_p,current_p,sizeof(struct Aliot_data) - sizeof(long long)) != 0){	//有变化
			aliot_data_old = aliot_data;
			save_aiot_data(&aliot_data_old);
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
