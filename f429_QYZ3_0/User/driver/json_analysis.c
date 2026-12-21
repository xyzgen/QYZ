#include "rtthread.h"
#include "cJSON.h"
#include "json_analysis.h"
#include "aiot_mqtt_data.h"
#include <stdio.h>
#include <stdlib.h>
#include "net_work.h"
#include "OTA.h"
#include "rtc_ctrl.h"

#define DBG_TAG "app.cjson.tools.example1"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define CHANGE_WATER_TIME_MAX_SEC    (24U * 60U * 60U)
#define RINSE_TIME_MAX_SEC           (60U * 60U)
#define RINSE_INTERVAL_MAX_SEC       (7U * 24U * 60U * 60U)

static uint32_t get_bounded_seconds(cJSON *item, uint32_t maximum, const char *name)
{
	double value;

	if (item == RT_NULL || !cJSON_IsNumber(item)) {
		rt_kprintf("[JSON] %s rejected: not a number\r\n", name);
		return 0U;
	}
	value = item->valuedouble;
	if (value <= 0.0) {
		if (value < 0.0) {
			rt_kprintf("[JSON] %s rejected: negative value\r\n", name);
		}
		return 0U;
	}
	if (value > (double)maximum) {
		rt_kprintf("[JSON] %s limited to %u seconds\r\n", name, (unsigned)maximum);
		return maximum;
	}
	return (uint32_t)value;
}



struct rt_event json_analysis_event;

//#define HELLO_JSON_DATA 		"{\"type\":\"api\",\"api\":\"hello\"}"


void rt_cjson_tools_example1_entry(void *p)
{
	rt_err_t result; 
	rt_uint32_t recved;
	while(1){
		cJSON *json;
		result = rt_event_recv(&json_analysis_event, (EVENT_JSON_ANNLAYSIS|EVENT_JSON_OTA|EVENT_JSON_OTA_DOWNLOAD),						
							  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
							  RT_WAITING_FOREVER, &recved);
		if(result == RT_EOK){//接收到JSON任务
			accepted_flag = 1;
			if(recved == EVENT_JSON_ANNLAYSIS){		//物模型
				json = cJSON_Parse(aliot_mqtt_reception.data);		//分析json数据
				if(cJSON_HasObjectItem(json,"serverSendTime")){			//时间戳获取
					cJSON *object = cJSON_GetObjectItem(json, "serverSendTime");
					aliot_data.serverSendTime = atoll(object->valuestring);
//					rt_kprintf("serverSendTime: %lld\r\n",aliot_data.serverSendTime);
					timestampToDateTime(aliot_data.serverSendTime);
				}
				if(cJSON_HasObjectItem(json,"params")){					//属性值设置
					char reply_data[400] = {'\0'};
					rt_kprintf("params: -------------------\r\n");
					cJSON *object = cJSON_GetObjectItem(json, "params");
					if(cJSON_HasObjectItem(object,"Germicidal_lamp")){					//杀菌灯总开关
						aliot_data.Germicidal.Germicidal_lamp = cJSON_GetObjectItem(object, "Germicidal_lamp")->valueint;
						rt_kprintf("Germicidal_lamp = %d\r\n",aliot_data.Germicidal.Germicidal_lamp);
						if(aliot_data.Germicidal.Germicidal_lamp){
							Aliyun_Property_Reported("{\"Germicidal_lamp\":1}");
						}else{
							Aliyun_Property_Reported("{\"Germicidal_lamp\":0}");
						}
					}
          if (cJSON_HasObjectItem(object, "Feed"))
          { // 喂食器总开关
               g_feed.Feed.Feed = cJSON_GetObjectItem(object, "Feed")->valueint;
               rt_kprintf("Feed = %d\r\n", g_feed.Feed.Feed);
              if (g_feed.Feed.Feed)
							{
									Aliyun_Property_Reported("{\"Feed\":1}");
							}
							else
							{
									Aliyun_Property_Reported("{\"Feed\":0}");
							}
					}
					if(cJSON_HasObjectItem(object,"FeedPauseTime")){			//喂食停泵时间(秒)
						g_feed.FeedPauseTime = get_bounded_seconds(
							cJSON_GetObjectItem(object, "FeedPauseTime"),
							FEED_PAUSE_TIME_MAX_SEC, "FeedPauseTime");
						rt_kprintf("FeedPauseTime = %u\r\n",(unsigned)g_feed.FeedPauseTime);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"FeedPauseTime\":%u}"
																,(unsigned)g_feed.FeedPauseTime);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"Temp5")){					//Temp5总开关
						aliot_data.Temp5.Temp5 = cJSON_GetObjectItem(object, "Temp5")->valueint;
						rt_kprintf("Temp5 = %d\r\n",aliot_data.Temp5.Temp5);
						if(aliot_data.Temp5.Temp5){
							Aliyun_Property_Reported("{\"Temp5\":1}");
						}else{
							Aliyun_Property_Reported("{\"Temp5\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"Temp6")){					//Temp6总开关
						aliot_data.Temp6.Temp6 = cJSON_GetObjectItem(object, "Temp6")->valueint;
						rt_kprintf("Temp6 = %d\r\n",aliot_data.Temp6.Temp6);
						if(aliot_data.Temp6.Temp6){
							Aliyun_Property_Reported("{\"Temp6\":1}");
						}else{
							Aliyun_Property_Reported("{\"Temp6\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"WorkMode")){							//工作模式
						aliot_data.WorkMode = cJSON_GetObjectItem(object, "WorkMode")->valueint;
						rt_kprintf("WorkMode = %d\r\n",aliot_data.WorkMode);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"WorkMode\":%d}",aliot_data.WorkMode);
						Aliyun_Property_Reported(reply_data);		
					}
					if(cJSON_HasObjectItem(object,"FishType")){							//鱼种
						aliot_data.FishType = cJSON_GetObjectItem(object, "FishType")->valueint;
						rt_kprintf("FishType = %d\r\n",aliot_data.FishType);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"FishType\":%d}",aliot_data.FishType);
						Aliyun_Property_Reported(reply_data);		
					}
					if(cJSON_HasObjectItem(object,"TargetPH")){							//目标PH值
						aliot_data.TargetPH = cJSON_GetObjectItem(object, "TargetPH")->valuedouble;
						rt_kprintf("TargetPH = %f\r\n",aliot_data.TargetPH);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"TargetPH\":%f}",aliot_data.TargetPH);
						Aliyun_Property_Reported(reply_data);		
					}
					if(cJSON_HasObjectItem(object,"GermicidallampStrategy")){			//杀菌灯策略
						cJSON *GermicidallampStrategy = cJSON_GetObjectItem(object, "GermicidallampStrategy");
						if(cJSON_HasObjectItem(GermicidallampStrategy,"days_mask")){
							aliot_data.Germicidal.days_mask = cJSON_GetObjectItem(GermicidallampStrategy, "days_mask")->valueint;
							rt_kprintf("Germicidall_days_mask = %d\r\n",aliot_data.Germicidal.days_mask);
						}
						if(cJSON_HasObjectItem(GermicidallampStrategy,"time_param_1")){
							aliot_data.Germicidal.time_param_1 = cJSON_GetObjectItem(GermicidallampStrategy, "time_param_1")->valuedouble;
							rt_kprintf("Germicidall_time_param_1 = %ld\r\n",aliot_data.Germicidal.time_param_1);
						}
						if(cJSON_HasObjectItem(GermicidallampStrategy,"time_param_2")){
							aliot_data.Germicidal.time_param_2 = cJSON_GetObjectItem(GermicidallampStrategy, "time_param_2")->valuedouble;
							rt_kprintf("Germicidall_time_param_2 = %ld\r\n",aliot_data.Germicidal.time_param_2);
						}
						if(cJSON_HasObjectItem(GermicidallampStrategy,"time_param_3")){
							aliot_data.Germicidal.time_param_3 = cJSON_GetObjectItem(GermicidallampStrategy, "time_param_3")->valuedouble;
							rt_kprintf("Germicidall_time_param_3 = %ld\r\n",aliot_data.Germicidal.time_param_3);
						}
						if(cJSON_HasObjectItem(GermicidallampStrategy,"time_param_4")){
							aliot_data.Germicidal.time_param_4 = cJSON_GetObjectItem(GermicidallampStrategy, "time_param_4")->valuedouble;
							rt_kprintf("Germicidall_time_param_4 = %ld\r\n",aliot_data.Germicidal.time_param_4);
						}
						if(cJSON_HasObjectItem(GermicidallampStrategy,"time_param_5")){
							aliot_data.Germicidal.time_param_5 = cJSON_GetObjectItem(GermicidallampStrategy, "time_param_5")->valuedouble;
							rt_kprintf("Germicidall_time_param_5 = %ld\r\n",aliot_data.Germicidal.time_param_5);
						}
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"GermicidallampStrategy\":{\"days_mask\":%d,\"time_param_1\":%d,\"time_param_2\":%d,\"time_param_3\":%d,\"time_param_4\":%d,\"time_param_5\":%d}}"
																,aliot_data.Germicidal.days_mask,aliot_data.Germicidal.time_param_1\
																,aliot_data.Germicidal.time_param_2,aliot_data.Germicidal.time_param_3\
																,aliot_data.Germicidal.time_param_4,aliot_data.Germicidal.time_param_5);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"Temp5Strategy")){			//Temp5策略
						cJSON *Temp5Strategy = cJSON_GetObjectItem(object, "Temp5Strategy");
						if(cJSON_HasObjectItem(Temp5Strategy,"days_mask")){
							aliot_data.Temp5.days_mask = cJSON_GetObjectItem(Temp5Strategy, "days_mask")->valueint;
							rt_kprintf("Temp5_days_mask = %d\r\n",aliot_data.Temp5.days_mask);
						}
						if(cJSON_HasObjectItem(Temp5Strategy,"time_param_1")){
							aliot_data.Temp5.time_param_1 = cJSON_GetObjectItem(Temp5Strategy, "time_param_1")->valuedouble;
							rt_kprintf("Temp5_time_param_1 = %ld\r\n",aliot_data.Temp5.time_param_1);
						}
						if(cJSON_HasObjectItem(Temp5Strategy,"time_param_2")){
							aliot_data.Temp5.time_param_2 = cJSON_GetObjectItem(Temp5Strategy, "time_param_2")->valuedouble;
							rt_kprintf("Temp5_time_param_2 = %ld\r\n",aliot_data.Temp5.time_param_2);
						}
						if(cJSON_HasObjectItem(Temp5Strategy,"time_param_3")){
							aliot_data.Temp5.time_param_3 = cJSON_GetObjectItem(Temp5Strategy, "time_param_3")->valuedouble;
							rt_kprintf("Temp5_time_param_3 = %ld\r\n",aliot_data.Temp5.time_param_3);
						}
						if(cJSON_HasObjectItem(Temp5Strategy,"time_param_4")){
							aliot_data.Temp5.time_param_4 = cJSON_GetObjectItem(Temp5Strategy, "time_param_4")->valuedouble;
							rt_kprintf("Temp5_time_param_4 = %ld\r\n",aliot_data.Temp5.time_param_4);
						}
						if(cJSON_HasObjectItem(Temp5Strategy,"time_param_5")){
							aliot_data.Temp5.time_param_5 = cJSON_GetObjectItem(Temp5Strategy, "time_param_5")->valuedouble;
							rt_kprintf("Temp5_time_param_5 = %ld\r\n",aliot_data.Temp5.time_param_5);
						}
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"Temp5Strategy\":{\"days_mask\":%d,\"time_param_1\":%d,\"time_param_2\":%d,\"time_param_3\":%d,\"time_param_4\":%d,\"time_param_5\":%d}}"
																,aliot_data.Temp5.days_mask,aliot_data.Temp5.time_param_1\
																,aliot_data.Temp5.time_param_2,aliot_data.Temp5.time_param_3\
																,aliot_data.Temp5.time_param_4,aliot_data.Temp5.time_param_5);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"Temp6Strategy")){			//Temp6策略
						cJSON *Temp6Strategy = cJSON_GetObjectItem(object, "Temp6Strategy");
						if(cJSON_HasObjectItem(Temp6Strategy,"days_mask")){
							aliot_data.Temp6.days_mask = cJSON_GetObjectItem(Temp6Strategy, "days_mask")->valueint;
							rt_kprintf("Temp6_days_mask = %d\r\n",aliot_data.Temp6.days_mask);
						}
						if(cJSON_HasObjectItem(Temp6Strategy,"time_param_1")){
							aliot_data.Temp6.time_param_1 = cJSON_GetObjectItem(Temp6Strategy, "time_param_1")->valuedouble;
							rt_kprintf("Temp6_time_param_1 = %ld\r\n",aliot_data.Temp6.time_param_1);
						}
						if(cJSON_HasObjectItem(Temp6Strategy,"time_param_2")){
							aliot_data.Temp6.time_param_2 = cJSON_GetObjectItem(Temp6Strategy, "time_param_2")->valuedouble;
							rt_kprintf("Temp6_time_param_2 = %ld\r\n",aliot_data.Temp6.time_param_2);
						}
						if(cJSON_HasObjectItem(Temp6Strategy,"time_param_3")){
							aliot_data.Temp6.time_param_3 = cJSON_GetObjectItem(Temp6Strategy, "time_param_3")->valuedouble;
							rt_kprintf("Temp6_time_param_3 = %ld\r\n",aliot_data.Temp6.time_param_3);
						}
						if(cJSON_HasObjectItem(Temp6Strategy,"time_param_4")){
							aliot_data.Temp6.time_param_4 = cJSON_GetObjectItem(Temp6Strategy, "time_param_4")->valuedouble;
							rt_kprintf("Temp6_time_param_4 = %ld\r\n",aliot_data.Temp6.time_param_4);
						}
						if(cJSON_HasObjectItem(Temp6Strategy,"time_param_5")){
							aliot_data.Temp6.time_param_5 = cJSON_GetObjectItem(Temp6Strategy, "time_param_5")->valuedouble;
							rt_kprintf("Temp6_time_param_5 = %ld\r\n",aliot_data.Temp6.time_param_5);
						}
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"Temp6Strategy\":{\"days_mask\":%d,\"time_param_1\":%d,\"time_param_2\":%d,\"time_param_3\":%d,\"time_param_4\":%d,\"time_param_5\":%d}}"
																,aliot_data.Temp6.days_mask,aliot_data.Temp6.time_param_1\
																,aliot_data.Temp6.time_param_2,aliot_data.Temp6.time_param_3\
																,aliot_data.Temp6.time_param_4,aliot_data.Temp6.time_param_5);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"One_Change_Water_Time")){			//单次换水时间
						aliot_data.Change_Water.One_Change_Water_Time = get_bounded_seconds(
							cJSON_GetObjectItem(object, "One_Change_Water_Time"),
							CHANGE_WATER_TIME_MAX_SEC, "One_Change_Water_Time");
						rt_kprintf("One_Change_Water_Time = %d\r\n",aliot_data.Change_Water.One_Change_Water_Time);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"One_Change_Water_Time\":%d}"
																,aliot_data.Change_Water.One_Change_Water_Time);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"ChangeWater")){						//换水总开关
						aliot_data.Change_Water.ChangeWater = cJSON_GetObjectItem(object, "ChangeWater")->valueint;
						rt_kprintf("ChangeWater = %d\r\n",aliot_data.Change_Water.ChangeWater);
						if(aliot_data.Change_Water.ChangeWater){
							Aliyun_Property_Reported("{\"ChangeWater\":1}");
						}else{
							Aliyun_Property_Reported("{\"ChangeWater\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"RinsePump")){						//反冲总开关
						aliot_data.Rinse.RinsePump = cJSON_GetObjectItem(object, "RinsePump")->valueint;
						rt_kprintf("RinsePump = %d\r\n",aliot_data.Rinse.RinsePump);
						if(aliot_data.Rinse.RinsePump){
							Aliyun_Property_Reported("{\"RinsePump\":1}");
						}else{
							Aliyun_Property_Reported("{\"RinsePump\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"Once_Rinse")){					//一次性冲洗(只开冲洗泵)
						aliot_data.Once_Rinse = cJSON_GetObjectItem(object, "Once_Rinse")->valueint;
						rt_kprintf("Once_Rinse = %d\r\n",aliot_data.Once_Rinse);
						Aliyun_Property_Reported("{\"Once_Rinse\":0}");	// 设备立即回 0,告知 App 已收到
					}
					if(cJSON_HasObjectItem(object,"One_Rinse_Time")){					//单次反冲时间
						aliot_data.Rinse.One_Rinse_Time = get_bounded_seconds(
							cJSON_GetObjectItem(object, "One_Rinse_Time"),
							RINSE_TIME_MAX_SEC, "One_Rinse_Time");
						rt_kprintf("One_Rinse_Time = %d\r\n",aliot_data.Rinse.One_Rinse_Time);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"One_Rinse_Time\":%d}"
																,aliot_data.Rinse.One_Rinse_Time);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"interval_Time")){					//自动反冲洗间隔时间（B/C分支）
						aliot_data.Rinse.interval_Time = get_bounded_seconds(
							cJSON_GetObjectItem(object, "interval_Time"),
							RINSE_INTERVAL_MAX_SEC, "interval_Time");
						rt_kprintf("interval_Time = %d\r\n",aliot_data.Rinse.interval_Time);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"interval_Time\":%d}"
																,aliot_data.Rinse.interval_Time);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"Rinse_Time")){						//手动反冲洗运行时间（B/C分支）
						aliot_data.Rinse.Rinse_Time = get_bounded_seconds(
							cJSON_GetObjectItem(object, "Rinse_Time"),
							RINSE_TIME_MAX_SEC, "Rinse_Time");
						rt_kprintf("Rinse_Time = %d\r\n",aliot_data.Rinse.Rinse_Time);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"Rinse_Time\":%d}"
																,aliot_data.Rinse.Rinse_Time);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"LED2")){								//LED2总开关
						aliot_data.LED2.LED2 = cJSON_GetObjectItem(object, "LED2")->valueint;
						rt_kprintf("LED2 = %d\r\n",aliot_data.LED2.LED2);
						if(aliot_data.LED2.LED2){
							Aliyun_Property_Reported("{\"LED2\":1}");
						}else{
							Aliyun_Property_Reported("{\"LED2\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"pwm_light_data")){					//LED2自定义数据
						aliot_data.LED2.pwm_light_data = cJSON_GetObjectItem(object, "pwm_light_data")->valueint;
						rt_kprintf("pwm_light_data = %d\r\n",aliot_data.LED2.pwm_light_data);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"pwm_light_data\":%d}"
																,aliot_data.LED2.pwm_light_data);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"pwm_light_coordinate")){				//LED2自定义颜色坐标
						aliot_data.LED2.pwm_light_coordinate = cJSON_GetObjectItem(object, "pwm_light_coordinate")->valueint;
						rt_kprintf("pwm_light_coordinate = %d\r\n",aliot_data.LED2.pwm_light_coordinate);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"pwm_light_coordinate\":%d}"
																,aliot_data.LED2.pwm_light_coordinate);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"LED2Strategy")){						//LED2策略
						cJSON *LED2Strategy = cJSON_GetObjectItem(object, "LED2Strategy");
						if(cJSON_HasObjectItem(LED2Strategy,"days_mask")){
							aliot_data.LED2.days_mask = cJSON_GetObjectItem(LED2Strategy, "days_mask")->valueint;
							rt_kprintf("LED2_days_mask = %d\r\n",aliot_data.LED2.days_mask);
						}
						if(cJSON_HasObjectItem(LED2Strategy,"time_param_1")){
							aliot_data.LED2.time_param_1 = cJSON_GetObjectItem(LED2Strategy, "time_param_1")->valuedouble;
							rt_kprintf("LED2_time_param_1 = %ld\r\n",aliot_data.LED2.time_param_1);
						}
						if(cJSON_HasObjectItem(LED2Strategy,"time_param_2")){
							aliot_data.LED2.time_param_2 = cJSON_GetObjectItem(LED2Strategy, "time_param_2")->valuedouble;
							rt_kprintf("LED2_time_param_2 = %ld\r\n",aliot_data.LED2.time_param_2);
						}
						if(cJSON_HasObjectItem(LED2Strategy,"time_param_3")){
							aliot_data.LED2.time_param_3 = cJSON_GetObjectItem(LED2Strategy, "time_param_3")->valuedouble;
							rt_kprintf("LED2_time_param_3 = %ld\r\n",aliot_data.LED2.time_param_3);
						}
						if(cJSON_HasObjectItem(LED2Strategy,"time_param_4")){
							aliot_data.LED2.time_param_4 = cJSON_GetObjectItem(LED2Strategy, "time_param_4")->valuedouble;
							rt_kprintf("LED2_time_param_4 = %ld\r\n",aliot_data.LED2.time_param_4);
						}
						if(cJSON_HasObjectItem(LED2Strategy,"time_param_5")){
							aliot_data.LED2.time_param_5 = cJSON_GetObjectItem(LED2Strategy, "time_param_5")->valuedouble;
							rt_kprintf("LED2_time_param_5 = %ld\r\n",aliot_data.LED2.time_param_5);
						}
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"LED2Strategy\":{\"days_mask\":%d,\"time_param_1\":%d,\"time_param_2\":%d,\"time_param_3\":%d,\"time_param_4\":%d,\"time_param_5\":%d}}"
																,aliot_data.LED2.days_mask,aliot_data.LED2.time_param_1\
																,aliot_data.LED2.time_param_2,aliot_data.LED2.time_param_3\
																,aliot_data.LED2.time_param_4,aliot_data.LED2.time_param_5);
						Aliyun_Property_Reported(reply_data);
					}
				
					if(cJSON_HasObjectItem(object,"LED1")){								//LED1总开关
						aliot_data.LED1.LED1 = cJSON_GetObjectItem(object, "LED1")->valueint;
						rt_kprintf("LED1 = %d\r\n",aliot_data.LED1.LED1);
						if(aliot_data.LED1.LED1){
							Aliyun_Property_Reported("{\"LED1\":1}");
						}else{
							Aliyun_Property_Reported("{\"LED1\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"LED1Strategy")){						//LED2策略
						cJSON *LED1Strategy = cJSON_GetObjectItem(object, "LED1Strategy");
						if(cJSON_HasObjectItem(LED1Strategy,"days_mask")){
							aliot_data.LED1.days_mask = cJSON_GetObjectItem(LED1Strategy, "days_mask")->valueint;
							rt_kprintf("LED1_days_mask = %d\r\n",aliot_data.LED1.days_mask);
						}
						if(cJSON_HasObjectItem(LED1Strategy,"time_param_1")){
							aliot_data.LED1.time_param_1 = cJSON_GetObjectItem(LED1Strategy, "time_param_1")->valuedouble;
							rt_kprintf("LED1_time_param_1 = %ld\r\n",aliot_data.LED1.time_param_1);
						}
						if(cJSON_HasObjectItem(LED1Strategy,"time_param_2")){
							aliot_data.LED1.time_param_2 = cJSON_GetObjectItem(LED1Strategy, "time_param_2")->valuedouble;
							rt_kprintf("LED1_time_param_2 = %ld\r\n",aliot_data.LED1.time_param_2);
						}
						if(cJSON_HasObjectItem(LED1Strategy,"time_param_3")){
							aliot_data.LED1.time_param_3 = cJSON_GetObjectItem(LED1Strategy, "time_param_3")->valuedouble;
							rt_kprintf("LED1_time_param_3 = %ld\r\n",aliot_data.LED1.time_param_3);
						}
						if(cJSON_HasObjectItem(LED1Strategy,"time_param_4")){
							aliot_data.LED1.time_param_4 = cJSON_GetObjectItem(LED1Strategy, "time_param_4")->valuedouble;
							rt_kprintf("LED1_time_param_4 = %ld\r\n",aliot_data.LED1.time_param_4);
						}
						if(cJSON_HasObjectItem(LED1Strategy,"time_param_5")){
							aliot_data.LED1.time_param_5 = cJSON_GetObjectItem(LED1Strategy, "time_param_5")->valuedouble;
							rt_kprintf("LED1_time_param_5 = %ld\r\n",aliot_data.LED1.time_param_5);
						}
						snprintf(reply_data,sizeof(reply_data),"{\"LED1Strategy\":{\"days_mask\":%d,\"time_param_1\":%d,\"time_param_2\":%d,\"time_param_3\":%d,\"time_param_4\":%d,\"time_param_5\":%d}}"
																,aliot_data.LED1.days_mask,aliot_data.LED1.time_param_1\
																,aliot_data.LED1.time_param_2,aliot_data.LED1.time_param_3\
																,aliot_data.LED1.time_param_4,aliot_data.LED1.time_param_5);
						Aliyun_Property_Reported(reply_data);
					}
					
					if(cJSON_HasObjectItem(object,"CirculationPump")){					//循环泵总开关
						aliot_data.CirculationPump.CirculationPump = cJSON_GetObjectItem(object, "CirculationPump")->valueint;
						rt_kprintf("CirculationPump = %d\r\n",aliot_data.CirculationPump.CirculationPump);
						if(aliot_data.CirculationPump.CirculationPump){
							Aliyun_Property_Reported("{\"CirculationPump\":1}");
						}else{
							Aliyun_Property_Reported("{\"CirculationPump\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"Pump_gear")){						//循环泵挡位
						aliot_data.CirculationPump.Pump_gear = cJSON_GetObjectItem(object, "Pump_gear")->valueint;
						rt_kprintf("Pump_gear = %d\r\n",aliot_data.CirculationPump.Pump_gear);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"Pump_gear\":%d}"
																,aliot_data.CirculationPump.Pump_gear);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"CirculationPumpStrategy")){			//循环泵策略
						cJSON *CirculationPumpStrategy = cJSON_GetObjectItem(object, "CirculationPumpStrategy");
						if(cJSON_HasObjectItem(CirculationPumpStrategy,"days_mask")){
							aliot_data.CirculationPump.days_mask = cJSON_GetObjectItem(CirculationPumpStrategy, "days_mask")->valueint;
							rt_kprintf("CirculationPump_days_mask = %d\r\n",aliot_data.CirculationPump.days_mask);
						}
						if(cJSON_HasObjectItem(CirculationPumpStrategy,"time_param_1")){
							aliot_data.CirculationPump.time_param_1 = cJSON_GetObjectItem(CirculationPumpStrategy, "time_param_1")->valuedouble;
							rt_kprintf("CirculationPump_time_param_1 = %ld\r\n",aliot_data.CirculationPump.time_param_1);
						}
						if(cJSON_HasObjectItem(CirculationPumpStrategy,"time_param_2")){
							aliot_data.CirculationPump.time_param_2 = cJSON_GetObjectItem(CirculationPumpStrategy, "time_param_2")->valuedouble;
							rt_kprintf("CirculationPump_time_param_2 = %ld\r\n",aliot_data.CirculationPump.time_param_2);
						}
						if(cJSON_HasObjectItem(CirculationPumpStrategy,"time_param_3")){
							aliot_data.CirculationPump.time_param_3 = cJSON_GetObjectItem(CirculationPumpStrategy, "time_param_3")->valuedouble;
							rt_kprintf("CirculationPump_time_param_3 = %ld\r\n",aliot_data.CirculationPump.time_param_3);
						}
						if(cJSON_HasObjectItem(CirculationPumpStrategy,"time_param_4")){
							aliot_data.CirculationPump.time_param_4 = cJSON_GetObjectItem(CirculationPumpStrategy, "time_param_4")->valuedouble;
							rt_kprintf("CirculationPump_time_param_4 = %ld\r\n",aliot_data.CirculationPump.time_param_4);
						}
						if(cJSON_HasObjectItem(CirculationPumpStrategy,"time_param_5")){
							aliot_data.CirculationPump.time_param_5 = cJSON_GetObjectItem(CirculationPumpStrategy, "time_param_5")->valuedouble;
							rt_kprintf("CirculationPump_time_param_5 = %ld\r\n",aliot_data.CirculationPump.time_param_5);
						}
						snprintf(reply_data,sizeof(reply_data),"{\"CirculationPumpStrategy\":{\"days_mask\":%d,\"time_param_1\":%d,\"time_param_2\":%d,\"time_param_3\":%d,\"time_param_4\":%d,\"time_param_5\":%d}}"
																,aliot_data.CirculationPump.days_mask,aliot_data.CirculationPump.time_param_1\
																,aliot_data.CirculationPump.time_param_2,aliot_data.CirculationPump.time_param_3\
																,aliot_data.CirculationPump.time_param_4,aliot_data.CirculationPump.time_param_5);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"WavePump")){					//造浪泵总开关
						aliot_data.WavePump.WavePump = cJSON_GetObjectItem(object, "WavePump")->valueint;
						rt_kprintf("WavePump = %d\r\n",aliot_data.WavePump.WavePump);
						if(aliot_data.WavePump.WavePump){
							Aliyun_Property_Reported("{\"WavePump\":1}");
						}else{
							Aliyun_Property_Reported("{\"WavePump\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"wave_gear")){						//造浪泵挡位
						aliot_data.WavePump.wave_gear = cJSON_GetObjectItem(object, "wave_gear")->valueint;
						rt_kprintf("wave_gear = %d\r\n",aliot_data.WavePump.wave_gear);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"wave_gear\":%d}"
																,aliot_data.WavePump.wave_gear);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"WavePumpStrategy")){			//造浪泵策略
						cJSON *WavePumpStrategy = cJSON_GetObjectItem(object, "WavePumpStrategy");
						if(cJSON_HasObjectItem(WavePumpStrategy,"days_mask")){
							aliot_data.WavePump.days_mask = cJSON_GetObjectItem(WavePumpStrategy, "days_mask")->valueint;
							rt_kprintf("WavePump_days_mask = %d\r\n",aliot_data.WavePump.days_mask);
						}
						if(cJSON_HasObjectItem(WavePumpStrategy,"time_param_1")){
							aliot_data.WavePump.time_param_1 = cJSON_GetObjectItem(WavePumpStrategy, "time_param_1")->valuedouble;
							rt_kprintf("WavePump_time_param_1 = %ld\r\n",aliot_data.WavePump.time_param_1);
						}
						if(cJSON_HasObjectItem(WavePumpStrategy,"time_param_2")){
							aliot_data.WavePump.time_param_2 = cJSON_GetObjectItem(WavePumpStrategy, "time_param_2")->valuedouble;
							rt_kprintf("WavePump_time_param_2 = %ld\r\n",aliot_data.WavePump.time_param_2);
						}
						if(cJSON_HasObjectItem(WavePumpStrategy,"time_param_3")){
							aliot_data.WavePump.time_param_3 = cJSON_GetObjectItem(WavePumpStrategy, "time_param_3")->valuedouble;
							rt_kprintf("WavePump_time_param_3 = %ld\r\n",aliot_data.WavePump.time_param_3);
						}
						if(cJSON_HasObjectItem(WavePumpStrategy,"time_param_4")){
							aliot_data.WavePump.time_param_4 = cJSON_GetObjectItem(WavePumpStrategy, "time_param_4")->valuedouble;
							rt_kprintf("WavePump_time_param_4 = %ld\r\n",aliot_data.WavePump.time_param_4);
						}
						if(cJSON_HasObjectItem(WavePumpStrategy,"time_param_5")){
							aliot_data.WavePump.time_param_5 = cJSON_GetObjectItem(WavePumpStrategy, "time_param_5")->valuedouble;
							rt_kprintf("WavePump_time_param_5 = %ld\r\n",aliot_data.WavePump.time_param_5);
						}
						snprintf(reply_data,sizeof(reply_data),"{\"WavePumpStrategy\":{\"days_mask\":%d,\"time_param_1\":%d,\"time_param_2\":%d,\"time_param_3\":%d,\"time_param_4\":%d,\"time_param_5\":%d}}"
																,aliot_data.WavePump.days_mask,aliot_data.WavePump.time_param_1\
																,aliot_data.WavePump.time_param_2,aliot_data.WavePump.time_param_3\
																,aliot_data.WavePump.time_param_4,aliot_data.WavePump.time_param_5);
						Aliyun_Property_Reported(reply_data);
					}
					if(cJSON_HasObjectItem(object,"Filter_water")){					//是否根据过滤仓来开始造浪泵档位
						aliot_data.Filter_water = cJSON_GetObjectItem(object, "Filter_water")->valueint;
						rt_kprintf("Filter_water = %d\r\n",aliot_data.Filter_water);
						if(aliot_data.Filter_water){
							Aliyun_Property_Reported("{\"Filter_water\":1}");
						}else{
							Aliyun_Property_Reported("{\"Filter_water\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"Lack_water")){					//是否根据清水仓来开启水泵
						aliot_data.Lack_water = cJSON_GetObjectItem(object, "Lack_water")->valueint;
						rt_kprintf("Lack_water = %d\r\n",aliot_data.Lack_water);
						if(aliot_data.Lack_water){
							Aliyun_Property_Reported("{\"Lack_water\":1}");
						}else{
							Aliyun_Property_Reported("{\"Lack_water\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"DrainageCmd")){				//排污启动
						aliot_data.DrainageCmd = cJSON_GetObjectItem(object, "DrainageCmd")->valueint;
						rt_kprintf("DrainageCmd = %d\r\n",aliot_data.DrainageCmd);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"DrainageCmd\":%d}"
																,aliot_data.DrainageCmd);
						Aliyun_Property_Reported(reply_data);
					}
				}
				cJSON_Delete(json);	//释放Cjson的数据
			}
			else if(recved == EVENT_JSON_OTA){						//OTA数据分析
				json = cJSON_Parse(aliot_mqtt_reception.data);		//分析json数据
				if(cJSON_HasObjectItem(json,"data")){
					cJSON *data = cJSON_GetObjectItem(json, "data");
					if(cJSON_HasObjectItem(data,"size")){					//文件大小
						ota_data.size = cJSON_GetObjectItem(data, "size")->valuedouble;
						rt_kprintf("ota_data.size: %ld\r\n",ota_data.size);
					}
if(cJSON_HasObjectItem(data,"version")){				//固件版本
						memset(ota_data.version,0,sizeof(ota_data.version));
						strcpy(ota_data.version,cJSON_GetObjectItem(data, "version")->valuestring);
						rt_kprintf("ota_data.version: %s\r\n",ota_data.version);
					}
					if(cJSON_HasObjectItem(data,"md5")){					//文件大小
						memset(ota_data.md5,0,sizeof(ota_data.md5));
						strcpy(ota_data.md5,cJSON_GetObjectItem(data, "md5")->valuestring);
						rt_kprintf("ota_data.md5: %s\r\n",ota_data.md5);
					}
					if(cJSON_HasObjectItem(data,"streamId")){				//通过MQTT协议下载OTA升级包时的唯一标识
						ota_data.streamId = cJSON_GetObjectItem(data, "streamId")->valuedouble;
						rt_kprintf("ota_data.streamId: %ld\r\n",ota_data.streamId);
						ota_flag = 1;
						rt_thread_resume(OTA_APPID);				//启动OTA任务
					}
				}
				cJSON_Delete(json);	//释放Cjson的数据
			}
			else if(recved == EVENT_JSON_OTA_DOWNLOAD){				//OTA下载数据分析
				json = cJSON_Parse(ota_data.json);		//分析json数据
				if(cJSON_HasObjectItem(json,"data")){
					cJSON *data = cJSON_GetObjectItem(json, "data");
					if(cJSON_HasObjectItem(data,"bOffset")){					//当前文件分片对应字节的起始地址，与请求数据中的offset值相同。单位字节。			
						ota_data.bOffset = cJSON_GetObjectItem(data, "bOffset")->valueint;
						rt_kprintf("ota_data.bOffset: %ld\r\n",ota_data.bOffset);
					}
					if(cJSON_HasObjectItem(data,"bSize")){						//当前文件分片的大小，单位字节
						ota_data.bSize = cJSON_GetObjectItem(data, "bSize")->valueint;
						rt_kprintf("ota_data.bSize: %ld\r\n",ota_data.bSize);
					}
					if(cJSON_HasObjectItem(data,"fileLength")){					//文件的总大小，单位字节。
						ota_data.fileLength = cJSON_GetObjectItem(data, "fileLength")->valueint;
						rt_kprintf("ota_data.fileLength: %ld\r\n",ota_data.fileLength);
						rt_event_send(&ota_download_event,EVENT_OTA_DOWNLOAD);	
					}
				}
				cJSON_Delete(json);	//释放Cjson的数据
			}
		}
		rt_thread_mdelay(100);
	}
}

//  create thread
int rt_cjson_tools_example1_init(void)
{
    rt_thread_t thread = RT_NULL;
	rt_err_t result; 
	
	/* 初始化事件对象 */
    result = rt_event_init(&json_analysis_event, "json_analysis_event", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
    {
        rt_kprintf("init json_analysis_event failed.\n");
        return -1;
    }
    thread = rt_thread_create(
							"cjson_t_e1",
							rt_cjson_tools_example1_entry,
							RT_NULL,
							RT_CJSON_TOOLS_EXAMPLE_STACK_SZIE,
							RT_CJSON_TOOLS_EXAMPLE_PRIORITY,
							10);
    if (thread == RT_NULL)
    {
        LOG_E("Failed to create an example");
        return -RT_ERROR;
    }
    if (rt_thread_startup(thread) != RT_EOK)
    {
        LOG_E("Unable to start sample thread");
        return -RT_ERROR;
    }
    return RT_EOK;
}
INIT_APP_EXPORT(rt_cjson_tools_example1_init);
