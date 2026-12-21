#include "wh-ble105.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"

uint8_t HW_BLE105_buff[2048];
struct rt_event wh_ble_read_event;
rt_mq_t WH_BLE_DATA_MQ;

static uint8_t WH_BLE_ACK = 0;			//
static char response_data[50];			//
char MAC_DATA[20] ={0};				//

UART_HandleTypeDef *HW_BLE_uart = &huart3;

//
static uint8_t send_at_command(const char *command, const char *response, rt_uint32_t timeout){
	rt_err_t result;
	rt_thread_mdelay(50);
	rt_event_recv(&wh_ble_read_event, (EVENT_WH_BLE_ACK),						�ȴ��ظ��¼�

						  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
						  0, NULL);
	WH_BLE_ACK = 1;
	rt_thread_mdelay(100);
	memset(response_data, '\0', sizeof(response_data));
	memcpy(response_data,response,strlen(response));
	HAL_UART_Transmit(HW_BLE_uart,(uint8_t*)command,strlen(command),2000);		//
	rt_thread_mdelay(50);
	result = rt_event_recv(&wh_ble_read_event, (EVENT_WH_BLE_ACK),				//
						  RT_EVENT_FLAG_OR |RT_EVENT_FLAG_CLEAR,
						  timeout, NULL);
	if(result != RT_EOK){
		WH_BLE_ACK = 0;
		return 0;
	}
	return 1;
}

//
static void send_at_command_N(const char *command){
	HAL_UART_Transmit(HW_BLE_uart,(uint8_t*)command,strlen(command),2000);		//
}

int Get_AP_Data_Time(uint8_t *DataAddr,int len)
{
	int i,num;
	char Buffer[len];
	for(i = 0; i < len; i++)
	{
		Buffer[i] = DataAddr[i];
	}
	num = atoi(Buffer);
	return num;
}
//
void ProcessStrategy(char *pStr,char *Process_str)
{
	char *str_tmp2;
	char *str_tmp;
	str_tmp2 = pStr;
	if(strstr(Process_str,"LED1Strategy")){
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.LED1.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.LED1.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.LED1.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.LED1.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.LED1.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.LED1.days_mask));
		}
	}
	if(strstr(Process_str,"LED2Strategy")){
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.LED2.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.LED2.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.LED2.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.LED2.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.LED2.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.LED2.days_mask));
		}
	}
	if(strstr(Process_str,"GermicidallampStrategy")){
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.Germicidal.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.Germicidal.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.Germicidal.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.Germicidal.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.Germicidal.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.Germicidal.days_mask));
		}
	}
	if(strstr(Process_str,"Temp5Strategy")){																	//Temp5
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.Temp5.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.Temp5.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.Temp5.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.Temp5.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.Temp5.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.Temp5.days_mask));
		}
	}
	if(strstr(Process_str,"Temp6Strategy")){																	//Temp6
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.Temp6.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.Temp6.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.Temp6.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.Temp6.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.Temp6.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.Temp6.days_mask));
		}
	}
	if(strstr(Process_str,"Temp7Strategy")){																	//Temp7
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.Temp7.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.Temp7.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.Temp7.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.Temp7.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.Temp7.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.Temp7.days_mask));
		}
	}
	if(strstr(Process_str,"CirculationPumpStrategy")){
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.CirculationPump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.CirculationPump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.CirculationPump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.CirculationPump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.CirculationPump.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.CirculationPump.days_mask));
		}
	}
	if(strstr(Process_str,"WavePumpStrategy")){
		if(strstr(str_tmp2,"time_param_1\":")){
			str_tmp =strstr(str_tmp2,"time_param_1\":");
			sscanf(str_tmp,"time_param_1\":%d,",&(aliot_data.WavePump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_2\":")){
			str_tmp =strstr(str_tmp2,"time_param_2\":");
			sscanf(str_tmp,"time_param_2\":%d,",&(aliot_data.WavePump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_3\":")){
			str_tmp =strstr(str_tmp2,"time_param_3\":");
			sscanf(str_tmp,"time_param_3\":%d,",&(aliot_data.WavePump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_4\":")){
			str_tmp =strstr(str_tmp2,"time_param_4\":");
			sscanf(str_tmp,"time_param_4\":%d,",&(aliot_data.WavePump.time_param_1));
		}
		if(strstr(str_tmp2,"time_param_5\":")){
			str_tmp =strstr(str_tmp2,"time_param_5\":");
			sscanf(str_tmp,"time_param_5\":%d,",&(aliot_data.WavePump.time_param_1));
		}
		if(strstr(str_tmp2,"\"days_mask\":")){
			str_tmp =strstr(str_tmp2,"\"days_mask\":");
			sscanf(str_tmp,"\"days_mask\":%d,",(int*)&(aliot_data.WavePump.days_mask));
		}
	}
}

void wh_ble_setup(void){
	char cmd[100];
	send_at_command_N("+++a");
	rt_thread_mdelay(1000);
	if(send_at_command("AT+MAC?\r\n","+MAC:",2000)){
		snprintf(cmd,sizeof(cmd),"AT+NAME=Fish_%s\r\n",MAC_DATA);
		send_at_command_N(cmd);
	}
	rt_thread_mdelay(100);
	send_at_command_N("AT+Z\r\n");
}

void wh_ble_entry(void *parameter){
	rt_err_t result;
	uint32_t data[2];
	void *data_P;
	uint32_t Size;
	
	__HAL_UART_ENABLE_IT(HW_BLE_uart,UART_IT_IDLE);											//
	HAL_UARTEx_ReceiveToIdle_IT(HW_BLE_uart,HW_BLE105_buff,sizeof(HW_BLE105_buff)); 		//
	
	
	HAL_GPIO_WritePin(BL_RESET_GPIO_Port,BL_RESET_Pin,GPIO_PIN_SET);		 				//
	rt_thread_delay(100);
	HAL_GPIO_WritePin(BL_RESET_GPIO_Port,BL_RESET_Pin,GPIO_PIN_RESET);
	rt_thread_mdelay(100);
	
	HAL_GPIO_WritePin(BL_RELOAD_GPIO_Port,BL_RELOAD_Pin,GPIO_PIN_RESET); 					//
	rt_thread_delay(100);
	HAL_GPIO_WritePin(BL_WAKE_GPIO_Port,BL_WAKE_Pin,GPIO_PIN_SET);
	while(1){
		rt_thread_delay(10);
		result = rt_mq_recv(WH_BLE_DATA_MQ,data,8,RT_WAITING_FOREVER);			//
		if(result != RT_EOK){
			continue;
		}
		data_P = (void *)data[0];
		Size = data[1];
//		rt_kprintf("\r\n\r\n******************ble******************\r\n");
//		rt_kprintf("%s\r\n",data_P);
//		rt_kprintf("\r\n******************ble******************\r\n\r\n");
		if(WH_BLE_ACK == 1){				�ж�ָ��ظ��Ƿ����

			if (strstr(data_P,response_data) != NULL) {
				WH_BLE_ACK = 0;
				if(strstr((char *)data_P,"+MAC:")){
					char *colon_ptr = strchr(data_P, ':');
					if (colon_ptr != NULL) {
						
						//
						strncpy(MAC_DATA, colon_ptr + 1, 12);
						
						//
						rt_kprintf("��ȡMAC: %s\n", MAC_DATA);

					} else {
						rt_kprintf("MAC':'����\n");
					}
				}
				rt_event_send(&wh_ble_read_event,EVENT_WH_BLE_ACK);
			}
		}else{		//
			if(strstr((char *)data_P,"Year:")){										//��������Ĳ����ַ���
				uint8_t *Year_data = NULL;
				uint8_t *Mon_data = NULL;
				uint8_t *Day_data = NULL;
				uint8_t *Hour_data = NULL;
				uint8_t *Min_data = NULL;
				uint8_t *Sec_data = NULL;
				int Year = 0;
				int Mon = 0;
				int Day = 0;
				int Hour = 0;
				int Min = 0;
				int Sec = 0;

				��ȡʱ�������ڴ��еĵ�ַ

				Year_data = (uint8_t *)(uint32_t)strstr((char *)data_P,"Year:");Year_data ָ��ָ�� Year_data ���ݵ��ڴ��ַ

				Mon_data = (uint8_t *)(uint32_t)strstr((char *)data_P,"Mon:");
				Day_data = (uint8_t *)(uint32_t)strstr((char *)data_P,"Day:");
				Hour_data = (uint8_t *)(uint32_t)strstr((char *)data_P,"Hour:");
				Min_data = (uint8_t *)(uint32_t)strstr((char *)data_P,"Min:");
				Sec_data = (uint8_t *)(uint32_t)strstr((char *)data_P,"Sec:");

				Year = Get_AP_Data_Time(Year_data+5,4);
				Mon = Get_AP_Data_Time(Mon_data+4,2);
				Day = Get_AP_Data_Time(Day_data+4,2);
				Hour = Get_AP_Data_Time(Hour_data+5,2);
				Min = Get_AP_Data_Time(Min_data+4,2);
				Sec = Get_AP_Data_Time(Sec_data+4,2);

				RTC_ctrl.RTC_SetDate(Year-2000,Mon,Day);
				RTC_ctrl.RTC_SetTime(Hour,Min,Sec);
				rt_kprintf("\r\n%d-%d-%d,%d:%d:%d\r\n",Year,Mon,Day,Hour,Min,Sec);
				
			}
			
			if(strstr((char *)data_P,"SSID:")){										//
				char ssidlen,passlen,PRODUCT_KEY_len,DEVICE_NAME_len,DEVICE_SECRET_len;
				ssidlen = strstr((char *)data_P,"PASS:") - strstr((char *)data_P,"SSID:");
				passlen = strstr((char *)data_P,"PRODUCT_KEY:") - strstr((char *)data_P,"PASS:");
				PRODUCT_KEY_len = strstr((char *)data_P,"DEVICE_NAME:") - strstr((char *)data_P,"PRODUCT_KEY:");
				DEVICE_NAME_len = strstr((char *)data_P,"DEVICE_SECRET:") - strstr((char *)data_P,"DEVICE_NAME:");
				DEVICE_SECRET_len = strstr((char *)data_P,"END") - strstr((char *)data_P,"DEVICE_SECRET:");
				ssidlen = ssidlen - 5;
				passlen = passlen - 5;
				PRODUCT_KEY_len = PRODUCT_KEY_len - 12;
				DEVICE_NAME_len = DEVICE_NAME_len - 12;
				DEVICE_SECRET_len = DEVICE_SECRET_len - 14;
				//
				memset(user_data.WIFI_SSID,0,sizeof(user_data.WIFI_SSID));
				memset(user_data.WIFI_PASSWORD,0,sizeof(user_data.WIFI_PASSWORD));
				memset(user_data.EXAMPLE_PRODUCT_KEY,0,sizeof(user_data.EXAMPLE_PRODUCT_KEY));
				memset(user_data.EXAMPLE_DEVICE_NAME,0,sizeof(user_data.EXAMPLE_DEVICE_NAME));
				memset(user_data.EXAMPLE_DEVICE_SECRET,0,sizeof(user_data.EXAMPLE_DEVICE_SECRET));
				memcpy(user_data.WIFI_SSID,((uint8_t *)(uint32_t)strstr((char *)data_P,"SSID:")+5),ssidlen);
				memcpy(user_data.WIFI_PASSWORD,((uint8_t *)(uint32_t)strstr((char *)data_P,"PASS:")+5),passlen);

				//
				memcpy(user_data.EXAMPLE_PRODUCT_KEY,((uint8_t *)(uint32_t)strstr((char *)data_P,"PRODUCT_KEY:") + 12),PRODUCT_KEY_len);
				memcpy(user_data.EXAMPLE_DEVICE_NAME,((uint8_t *)(uint32_t)strstr((char *)data_P,"DEVICE_NAME:") + 12),DEVICE_NAME_len);
				memcpy(user_data.EXAMPLE_DEVICE_SECRET,((uint8_t *)(uint32_t)strstr((char *)data_P,"DEVICE_SECRET:") + 14),DEVICE_SECRET_len);
				
				save_connect_data(&user_data);
				read_connect_data(&user_data);

				rt_kprintf("\r\nWIFI_SSID : %s\r\n",user_data.WIFI_SSID);
				rt_kprintf("WIFI_PASSWORD : %s\r\n",user_data.WIFI_PASSWORD);
				rt_kprintf("EXAMPLE_PRODUCT_KEY : %s\r\n",user_data.EXAMPLE_PRODUCT_KEY);
				rt_kprintf("EXAMPLE_DEVICE_NAME : %s\r\n",user_data.EXAMPLE_DEVICE_NAME);
				rt_kprintf("EXAMPLE_DEVICE_SECRET : %s\r\n",user_data.EXAMPLE_DEVICE_SECRET);
				HAL_NVIC_SystemReset();
			}
			if(strstr((char *)data_P,"\"LED1\":")){									//LED1����
				if(strstr((char *)data_P,"\"LED1\":1"))
				{
					aliot_data.LED1.LED1 = 1;
				}else{
					aliot_data.LED1.LED1 = 0;
				}
			}
			if(strstr((char *)data_P,"\"LED1Strategy\":")){							//LED1����
				//��������Ĳ����ַ���
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"LED1Strategy\":");
				str_tmp2 = str_tmp + strlen("\"LED1Strategy\":");
				ProcessStrategy(str_tmp2,"LED1Strategy");
			}
			if(strstr((char *)data_P,"\"LED2\":")){									//
				if(strstr((char *)data_P,"\"LED2\":1"))
				{
					aliot_data.LED2.LED2 = 1;
				}else{
					aliot_data.LED2.LED2 = 0;
				}	
			}
			if(strstr((char *)data_P,"\"LED2Strategy\":")){							//
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"LED2Strategy\":");
				str_tmp2 = str_tmp + strlen("\"LED2Strategy\":");
				ProcessStrategy(str_tmp2,"LED2Strategy");
			}
			if(strstr((char *)data_P,"\"pwm_light_coordinate\":")){					//
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"pwm_light_coordinate\":");
				sscanf(str_tmp,"\"pwm_light_coordinate\":%d,",&(aliot_data.LED2.pwm_light_coordinate));
			}
			if(strstr((char *)data_P,"\"pwm_light_data\":")){						//
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"pwm_light_data\":");
				sscanf(str_tmp,"\"pwm_light_data\":%d,",&(aliot_data.LED2.pwm_light_data));
			}
			if(strstr((char *)data_P,"\"Germicidal_lamp\":")){						//
				if(strstr((char *)data_P,"\"Germicidal_lamp\":1")){
					aliot_data.Germicidal.Germicidal_lamp = 1;
				}else{
					aliot_data.Germicidal.Germicidal_lamp = 0;
				}
			}
			if(strstr((char *)data_P,"\"GermicidallampStrategy\":")){				//
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"GermicidallampStrategy\":");
				str_tmp2 = str_tmp + strlen("\"GermicidallampStrategy\":");
				ProcessStrategy(str_tmp2,"GermicidallampStrategy");
			}
			if(strstr((char *)data_P,"\"Temp5\":")){						//Temp5
				if(strstr((char *)data_P,"\"Temp5\":1")){
					aliot_data.Temp5.Temp5 = 1;
				}else{
					aliot_data.Temp5.Temp5 = 0;
				}
			}
			if(strstr((char *)data_P,"\"Temp5Strategy\":")){				//
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"Temp5Strategy\":");
				str_tmp2 = str_tmp + strlen("\"Temp5Strategy\":");
				ProcessStrategy(str_tmp2,"Temp5Strategy");
			}
			if(strstr((char *)data_P,"\"Temp6\":")){						//Temp6
				if(strstr((char *)data_P,"\"Temp6\":1")){
					aliot_data.Temp6.Temp6 = 1;
				}else{
					aliot_data.Temp6.Temp6 = 0;
				}
			}
			if(strstr((char *)data_P,"\"Temp6Strategy\":")){				//
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"Temp6Strategy\":");
				str_tmp2 = str_tmp + strlen("\"Temp6Strategy\":");
				ProcessStrategy(str_tmp2,"Temp6Strategy");
			}
			if(strstr((char *)data_P,"\"Temp7\":")){						//Temp7
				if(strstr((char *)data_P,"\"Temp7\":1")){
					aliot_data.Temp7.Temp7 = 1;
				}else{
					aliot_data.Temp7.Temp7 = 0;
				}
			}
			if(strstr((char *)data_P,"\"Temp7Strategy\":")){				//
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"Temp7Strategy\":");
				str_tmp2 = str_tmp + strlen("\"Temp7Strategy\":");
				ProcessStrategy(str_tmp2,"Temp7Strategy");
			}
			if(strstr((char *)data_P,"\"One_Rinse_Time\":")){						//��������Ĳ����ַ���
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"One_Rinse_Time\":");
				sscanf(str_tmp,"\"One_Rinse_Time\":%d,",&(aliot_data.Rinse.One_Rinse_Time));
			}
			if(strstr((char *)data_P,"\"interval_Time\":")){
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"interval_Time\":");
				sscanf(str_tmp,"\"interval_Time\":%d,",&(aliot_data.Rinse.interval_Time));
			}
			if(strstr((char *)data_P,"\"Rinse_Time\":")){
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"Rinse_Time\":");
				/* 排除 One_Rinse_Time 的子串干扰 */
				if (str_tmp == (char *)data_P || *(str_tmp - 1) != '_') {
					sscanf(str_tmp,"\"Rinse_Time\":%d,",&(aliot_data.Rinse.Rinse_Time));
				}
			}
			if(strstr((char *)data_P,"\"Once_Rinse\":")){
				char  *str_tmp =NULL;
				int v = 0;
				str_tmp = strstr((char *)data_P,"\"Once_Rinse\":");
				sscanf(str_tmp,"\"Once_Rinse\":%d,",&v);
				aliot_data.Once_Rinse = v;		/* 字段在 aliot_data 顶层(跟 json_analysis.c / ai-wb2-07s.c 一致) */
				Aliyun_Property_Reported("{\"Once_Rinse\":0}");
			}
			if(strstr((char *)data_P,"\"One_Change_Water_Time\":")){				//��������Ĳ����ַ���
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"One_Change_Water_Time\":");
				sscanf(str_tmp,"\"One_Change_Water_Time\":%d,",&(aliot_data.Change_Water.One_Change_Water_Time));
			}
	//��������Ĳ����ַ���
	//			char  *str_tmp =NULL;
	//			str_tmp = strstr((char *)data_P,"\"Water_Storage_Time\":");
	////			sscanf(str_tmp,"\"Water_Storage_Time\":%d,",&(aliot_data.));
	//		}
			if(strstr((char *)data_P,"\"Pump_gear\":")){							//
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"Pump_gear\":");
				sscanf(str_tmp,"\"Pump_gear\":%d,",(int*)&(aliot_data.CirculationPump.Pump_gear));
			}
			if(strstr((char *)data_P,"\"wave_gear\":")){							//
				char  *str_tmp =NULL;
				str_tmp = strstr((char *)data_P,"\"wave_gear\":");
				sscanf(str_tmp,"\"wave_gear\":%d,",(int*)&(aliot_data.WavePump.wave_gear));
			}
	//
	//			char  *str_tmp =NULL;
	//			str_tmp = strstr((char *)data_P,"\"Initialize_configuration_parameters\":");
	////			sscanf(str_tmp,"\"Initialize_configuration_parameters\":%d,",(int *)&Initialize_configuration_parameters);
	//		}
			if(strstr((char *)data_P,"\"CirculationPump\":")){						//
				if(strstr((char *)data_P,"\"CirculationPump\":1"))
				{
					aliot_data.CirculationPump.CirculationPump = 1;
				}else{
					aliot_data.CirculationPump.CirculationPump = 0;
				}
			}
			if(strstr((char *)data_P,"\"CirculationPumpStrategy\":")){				//
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"CirculationPumpStrategy\":");
				str_tmp2 = str_tmp + strlen("\"CirculationPumpStrategy\":");
				ProcessStrategy(str_tmp2, "CirculationPumpStrategy");
			}
			if(strstr((char *)data_P,"\"Lack_water\":")){						//
				if(strstr((char *)data_P,"\"Lack_water\":1"))
				{
					aliot_data.Lack_water = 1;
				}else{
					aliot_data.Lack_water = 0;
				}
			}
			if(strstr((char *)data_P,"\"WavePump\":")){						//
				if(strstr((char *)data_P,"\"WavePump\":1"))
				{
					aliot_data.WavePump.WavePump = 1;
				}else{
					aliot_data.WavePump.WavePump = 0;
				}
			}
			if(strstr((char *)data_P,"\"WavePumpStrategy\":")){				//
				char  *str_tmp =NULL;
				char  *str_tmp2 =NULL;
				str_tmp = strstr((char *)data_P,"\"WavePumpStrategy\":");
				str_tmp2 = str_tmp + strlen("\"WavePumpStrategy\":");
				ProcessStrategy(str_tmp2, "WavePumpStrategy");
			}
			if(strstr((char *)data_P,"\"Filter_water\":")){						//
				if(strstr((char *)data_P,"\"Filter_water\":1"))
				{
					aliot_data.Filter_water = 1;
				}else{
					aliot_data.Filter_water = 0;
				}
			}
			if(strstr((char *)data_P,"\"ChangeWater\":")){							//
				if(strstr((char *)data_P,"\"ChangeWater\":1"))
				{
					aliot_data.Change_Water.ChangeWater = 1;
				}else{
					aliot_data.Change_Water.ChangeWater = 0;
				}	
			}
			if(strstr((char *)data_P,"\"RinsePump\":")){							//
				if(strstr((char *)data_P,"\"RinsePump\":1"))
				{
					aliot_data.Rinse.RinsePump = 1;
				}else{
					aliot_data.Rinse.RinsePump = 0;
				}	
			}
			if(strstr((char *)data_P,"\"WorkMode\":")){								//
				if(strstr((char *)data_P,"\"WorkMode\":0")){
					aliot_data.WorkMode = 0;
				}else if(strstr((char *)data_P,"\"WorkMode\":1")){
					aliot_data.WorkMode = 1;
				}else if(strstr((char *)data_P,"\"WorkMode\":2")){
					aliot_data.WorkMode = 2;
				}else if(strstr((char *)data_P,"\"WorkMode\":3")){
					aliot_data.WorkMode = 3;
				}
			}
		}
		rt_free(data_P);//
	}
}
int wh_ble105_init(void){
	rt_thread_t tid = RT_NULL;
	rt_err_t result; 
	        
    /* ��ʼ���¼����� */
    result = rt_event_init(&wh_ble_read_event, "wh_ble_read_event", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
    {
        rt_kprintf("init wh_ble_read_event failed.\n");
        return -1;
    }
	WH_BLE_DATA_MQ =  rt_mq_create("WH_BLE_DATA_MQ",8,10, RT_IPC_FLAG_FIFO);
	
	if (WH_BLE_DATA_MQ == RT_NULL){
		rt_kprintf("create WH_BLE_DATA_MQ failed.\n");
		return -1;
	}
	
	tid = rt_thread_create("WH_BLE",                  
                           &wh_ble_entry, RT_NULL,
                           WH_BLE_STACK_SIZE,
                           WH_BLE_PRIORITY,
                           WH_BLE_TIMESLICE);
    if (tid != RT_NULL)
        rt_thread_startup(tid);

    return RT_EOK;
}
INIT_APP_EXPORT(wh_ble105_init);

void BLE(int argc, char**argv)
{
	char* str = argv[1];			
//    uint16_t action = atoi(argv[2]);
	if(strcmp(str, "res") == 0){
		HAL_GPIO_WritePin(BL_RESET_GPIO_Port,BL_RESET_Pin,GPIO_PIN_RESET);		 			//
		rt_thread_delay(100);
		HAL_GPIO_WritePin(BL_RESET_GPIO_Port,BL_RESET_Pin,GPIO_PIN_SET);
	}else if(strcmp(str, "1") == 0){
//
	}else if(strcmp(str, "2") == 0){
		
	}else if(strcmp(str, "3") == 0){
		
	}else if(strcmp(str, "4") == 0){
		
	}else if(strcmp(str, "5") == 0){
		
	}
}

MSH_CMD_EXPORT(BLE , test esp07s);

void aliset(int argc, char**argv)
{
	char* str1 = argv[1];	
	char* str2 = argv[2];
//    uint16_t action = atoi(argv[2]);
	if(strcmp(str1, "Name") == 0){
		memset(user_data.EXAMPLE_PRODUCT_KEY,0,sizeof(user_data.EXAMPLE_PRODUCT_KEY));
		memset(user_data.EXAMPLE_DEVICE_NAME,0,sizeof(user_data.EXAMPLE_DEVICE_NAME));
		memcpy(user_data.EXAMPLE_PRODUCT_KEY,"a1PTNk56P33",strlen("a1PTNk56P33"));
		memcpy(user_data.EXAMPLE_DEVICE_NAME,str2,strlen(str2));
		save_connect_data(&user_data);
		rt_kprintf("\r\nDEVICE_NAME Set OK\r\n");
		
	}else if(strcmp(str1, "Pass") == 0){
		memset(user_data.EXAMPLE_PRODUCT_KEY,0,sizeof(user_data.EXAMPLE_PRODUCT_KEY));
		memset(user_data.EXAMPLE_DEVICE_SECRET,0,sizeof(user_data.EXAMPLE_DEVICE_SECRET));
		memcpy(user_data.EXAMPLE_PRODUCT_KEY,"a1PTNk56P33",strlen("a1PTNk56P33"));
		memcpy(user_data.EXAMPLE_DEVICE_SECRET,str2,strlen(str2));
		save_connect_data(&user_data);
		rt_kprintf("\r\nDEVICE_SECRET Set OK\r\n");
	}
}

MSH_CMD_EXPORT(aliset , ali set);
