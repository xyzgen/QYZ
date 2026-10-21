#include "Shell_init.h"
#include "main.h"
#include "rtthread.h"
#include "esp32_s3_link.h"
#include <string.h>
#include "Sensor.h"

uint8_t cmd_buff[100];

uint8_t cmd_conut = 0;

int shell_init(void){

//	HAL_UART_Receive_IT(&huart1,cmd_buff,cmd_conut);
//	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
//	HAL_UARTEx_ReceiveToIdle_IT(&huart1,cmd_buff,100); 
	
	return RT_EOK;
}

INIT_BOARD_EXPORT(shell_init);

#ifdef RT_USING_CONSOLE


void rt_hw_console_output(const char *str)
{
    rt_size_t i = 0, size = 0;
    char a = '\r';

    size = rt_strlen(str);

    for (i = 0; i < size; i++)
    {
				ITM_SendChar((uint32_t )str[i]);
    }
}
#endif
#ifdef RT_USING_FINSH
char rt_hw_console_getchar(void)
{
    /* Note: the initial value of ch must < 0 */
    int ch = -1;
	static uint8_t conut = 0;
	if(cmd_conut > 0){
		ch = cmd_buff[conut];
		conut++;
		if(cmd_conut == conut){
			ch = -1;
			cmd_conut = 0;
			conut = 0;
		}
	}else{
		rt_thread_mdelay(100);
	}
    return ch;
}
#endif
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	void *Sensor_p;
	uint32_t Sensor_data[2];
	
	if(huart->Instance == UART7)
	{
		esp32_s3_link_uart_rx_event(Size);
		return;
	}

	/* Sensor (UART5) */
	if(huart->Instance == Sensor_uart->Instance)
	{
		
		Sensor_p = rt_malloc(Size+1);					//申请内存
		if(Sensor_p == NULL) {
			HAL_UARTEx_ReceiveToIdle_IT(Sensor_uart, Sensor_buff, sizeof(Sensor_buff));
			return;
		}
		Sensor_buff[Size] = '\0';
		memcpy(Sensor_p, Sensor_buff, Size);
		Sensor_data[0] = (uint32_t)Sensor_p;
		Sensor_data[1] = Size;
		rt_mq_send(SENSOR_DATA_MQ, Sensor_data, 8);	
		HAL_UARTEx_ReceiveToIdle_IT(Sensor_uart, Sensor_buff, sizeof(Sensor_buff));		//重新接收
	}
}
/* UART 错误处理回调 - 确保通信恢复 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == UART7)
	{
		esp32_s3_link_uart_error();
		return;
	}

	/* Sensor (UART5) */
	if(huart->Instance == Sensor_uart->Instance)
	{
		HAL_UART_AbortReceive(huart);
		HAL_UARTEx_ReceiveToIdle_IT(Sensor_uart, Sensor_buff, sizeof(Sensor_buff));
	}
}

