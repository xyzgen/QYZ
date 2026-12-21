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
uint32_t CGQ1_duration = 0, CGQ2_duration = 0, CGQ3_duration = 0, CGQ4_duration = 0;      // ����ȱˮʱ�����룩
static rt_mutex_t data_mutex = RT_NULL; // ������

/* 上报周期(秒). ★ 2026-10-31 用户反馈"上报太频繁" -> 30 s -> **120 s**.
 *   水位/缺水泥沙是"持续时长"计数, 1 分钟级的刷新完全够用。 */
#define WATERLEVEL_REPORT_SEC (dev_cfg()->waterlevel_report_sec)

void water_lacks(int wl_sensor)
{
	
	
}

void Waterlevel_entry(void *parameter) {
    uint32_t last_report_time = 0;
    int CGQ1_stable_state = 0,CGQ2_stable_state = 0,CGQ3_stable_state = 0;
    rt_thread_mdelay(200); // ��ʼ���ӳ�
		char send_data[160];
    // ��ʼ��������
    if (data_mutex == RT_NULL) {
        data_mutex = rt_mutex_create("water_mutex", RT_IPC_FLAG_FIFO);
    }

    while (1) {

        // ����ȱˮ״̬
        if (SENSOR_CLEAN_WATER == 1) { // ȱˮ
            rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
             CGQ1_duration++;
            rt_mutex_release(data_mutex);
						//rt_kprintf("[Waterlevel] �Ѿ�ȱˮ: %u��\r\n", lack_duration);
        } else { // �ָ���ˮ
            if (CGQ1_duration > 0) {
                rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
                CGQ1_duration = 0;
                rt_mutex_release(data_mutex);

            }
        }
        // ����ȱˮ״̬
        if (SENSOR_FILTER == 1) { // ȱˮ
            rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
            CGQ2_duration++;
            rt_mutex_release(data_mutex);
						//rt_kprintf("[Waterlevel] �Ѿ�ȱˮ: %u��\r\n", lack_duration);
        } else { // �ָ���ˮ
            if (CGQ2_duration > 0) {
                rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
                CGQ2_duration = 0;
                rt_mutex_release(data_mutex);

            }
        }		
        // ����ȱˮ״̬
        if (SENSOR_SEDIMENT == 1) { // ȱˮ
            rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
            CGQ3_duration++;
            rt_mutex_release(data_mutex);
						//rt_kprintf("[Waterlevel] �Ѿ�ȱˮ: %u��\r\n", lack_duration);
        } else { // �ָ���ˮ
            if (CGQ3_duration > 0) {
                rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
                CGQ3_duration = 0;
                rt_mutex_release(data_mutex);

            }
        }
				/* salt tank (saltwater model): only count/report when a channel is configured */
				if (io_cgq_role_valid(DEV_CGQ_ROLE_SALT_TANK) != 0U) {
					if (SENSOR_SALT_TANK == 1) {
						rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
						CGQ4_duration++;
						rt_mutex_release(data_mutex);
					} else if (CGQ4_duration > 0) {
						rt_mutex_take(data_mutex, RT_WAITING_FOREVER);
						CGQ4_duration = 0;
						rt_mutex_release(data_mutex);
					}
				}
				if(last_report_time==WATERLEVEL_REPORT_SEC)
				{
					last_report_time=0;
					memset(send_data,0,sizeof(send_data));							
					/* ★ 云端物模型的老字段名一个都不动(契约): Lack_of_water / Filter_of_water /
					 *   Sediment_of_water 仍是这三个名字, 语义改由"角色"决定(清水仓/过滤仓/沉淀仓)。
					 *   盐箱是新增能力: 只有配了 sensor.salt_tank 才追加 Salt_of_water,
					 *   没配就不带该字段(否则云端没建模 -> 整条上报被 5092 拒收, 会连累前三个)。 */
					if (io_cgq_role_valid(DEV_CGQ_ROLE_SALT_TANK) != 0U) {
						snprintf(send_data, sizeof(send_data),
							"{\"Lack_of_water\":%u,\"Filter_of_water\":%u,\"Sediment_of_water\":%u,\"Salt_of_water\":%u}",
							CGQ1_duration, CGQ2_duration, CGQ3_duration, CGQ4_duration);
					} else {
						snprintf(send_data, sizeof(send_data),
							"{\"Lack_of_water\":%u,\"Filter_of_water\":%u,\"Sediment_of_water\":%u}",
							CGQ1_duration, CGQ2_duration, CGQ3_duration);
					}
					Aliyun_Property_Reported(send_data);
				}
				last_report_time++;
        rt_thread_mdelay(1000); // �����1��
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
													WATERLEVEL_STACK_SIZE,  // �����ջ��С500�ֽ�
													WATERLEVEL_PRIORITY,    // �е����ȼ�
													WATERLEVEL_TIMESLICE     // ʱ��Ƭ10 ticks
	);

	if (Waterlevel_APPID != RT_NULL) {
			rt_thread_startup(Waterlevel_APPID);
			return RT_EOK;
	}
	return -RT_ERROR;
}

INIT_APP_EXPORT(Waterlevel_APP_init);