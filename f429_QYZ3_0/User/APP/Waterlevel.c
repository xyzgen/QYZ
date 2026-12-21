#include "Waterlevel.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "input_output.h"
#include "net_work.h"
#include "OTA.h"

rt_mq_t WL_SENSOR_DATA_MQ;
uint32_t CGQ1_duration = 0, CGQ2_duration = 0, CGQ3_duration = 0, IN_duration = 0;      // 连续缺水时长（秒）
static rt_mutex_t data_mutex = RT_NULL; // 互斥锁

void water_lacks(int wl_sensor)
{
	
	
}

void Waterlevel_entry(void *parameter) {
    uint32_t last_report_time = 0;
    int CGQ1_stable_state = 0,CGQ2_stable_state = 0,CGQ3_stable_state = 0;
    rt_thread_mdelay(200); // 初始化延迟
		char send_data[100];
    // 初始化互斥锁
    if (data_mutex == RT_NULL) {
        data_mutex = rt_mutex_create("water_mutex", RT_IPC_FLAG_FIFO);
    }

    while (1) {

        // 处理缺水状态
        if (CGQ1 == 1) { // 缺水
            rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
             CGQ1_duration++;
            rt_mutex_release(data_mutex);
						//rt_kprintf("[Waterlevel] 已经缺水: %u秒\r\n", lack_duration);
        } else { // 恢复供水
            if (CGQ1_duration > 0) {
                rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
                CGQ1_duration = 0;
                rt_mutex_release(data_mutex);

            }
        }
        // 处理缺水状态
        if (CGQ2 == 1) { // 缺水
            rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
            CGQ2_duration++;
            rt_mutex_release(data_mutex);
						//rt_kprintf("[Waterlevel] 已经缺水: %u秒\r\n", lack_duration);
        } else { // 恢复供水
            if (CGQ2_duration > 0) {
                rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
                CGQ2_duration = 0;
                rt_mutex_release(data_mutex);

            }
        }		
        // 处理缺水状态
        if (CGQ3 == 1) { // 缺水
            rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
            CGQ3_duration++;
            rt_mutex_release(data_mutex);
						//rt_kprintf("[Waterlevel] 已经缺水: %u秒\r\n", lack_duration);
        } else { // 恢复供水
            if (CGQ3_duration > 0) {
                rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
                CGQ3_duration = 0;
                rt_mutex_release(data_mutex);

            }
        }
				// 处理缺水状态
        if (IN == 0) { // 漏水
            rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
            IN_duration++;
            rt_mutex_release(data_mutex);
        } else { // 恢复供水
            if (IN_duration > 0) {
                rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
                IN_duration = 0;
                rt_mutex_release(data_mutex);

            }
        }
				if(last_report_time==30)
				{
					last_report_time=0;
					memset(send_data,0,sizeof(send_data));							
					snprintf(send_data, sizeof(send_data), "{\"Lack_of_water\":%u,\"Filter_of_water\":%u,\"Sediment_of_water\":%u,\"Leak_water\":%u}", CGQ1_duration,CGQ2_duration,CGQ3_duration,0);
					Aliyun_Property_Reported(send_data);
				}
				last_report_time++;
        rt_thread_mdelay(1000); // 检测间隔1秒
    }
}

int Waterlevel_APP_init(void) {
	rt_thread_t Waterlevel_APPID;
	
	WL_SENSOR_DATA_MQ =  rt_mq_create("WL_SENSOR_DATA_MQ",8,10, RT_IPC_FLAG_FIFO);
	
	if (WL_SENSOR_DATA_MQ == RT_NULL){
		rt_kprintf("create SENSOR_DATA_MQ failed.\n");
		return -1;
	}
	
	Waterlevel_APPID = rt_thread_create("Waterlevel_APP",
													&Waterlevel_entry, RT_NULL,
													WATERLEVEL_STACK_SIZE,  // 建议堆栈大小500字节
													WATERLEVEL_PRIORITY,    // 中等优先级
													WATERLEVEL_TIMESLICE     // 时间片10 ticks
	);

	if (Waterlevel_APPID != RT_NULL) {
			rt_thread_startup(Waterlevel_APPID);
			return RT_EOK;
	}
	return -RT_ERROR;
}

INIT_APP_EXPORT(Waterlevel_APP_init);