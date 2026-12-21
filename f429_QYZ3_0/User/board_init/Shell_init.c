#include "Shell_init.h"
#include "main.h"
#include "rtthread.h"
#include "ai-wb2-07s.h"
#include <string.h>
#include "Sensor.h"
#include "uart_rx_pool.h"

uint8_t cmd_buff[100];

uint8_t cmd_conut = 0;

/* ================= UART 接收缓冲池 =================
 * 中断里绝对不能 rt_malloc/rt_free: small heap 用信号量加锁,
 * 中断里申请会死等 -> 整机卡死 -> 看门狗复位 -> MQTT 断 + 上报队列满
 * + 喂食定时器不触发(水泵不恢复)。
 * 静态池: 中断只 memcpy + 投递, 消费线程用完归还。 */
#define UART_RX_POOL_N		8
#define UART_RX_POOL_ITEM	(AI_WB2_RX_BUF_SIZE + 1)	/* 2049: 兼容 ai-wb2(2048) 与 Sensor(512) */

static char uart_rx_pool_buf[UART_RX_POOL_N][UART_RX_POOL_ITEM];
static volatile rt_uint8_t uart_rx_pool_busy[UART_RX_POOL_N];

void *uart_rx_pool_get(rt_uint16_t size)
{
	rt_uint8_t i;

	if (size > UART_RX_POOL_ITEM) {
		return RT_NULL;
	}
	for (i = 0; i < UART_RX_POOL_N; i++) {
		if (uart_rx_pool_busy[i] == 0U) {
			uart_rx_pool_busy[i] = 1U;
			return (void *)uart_rx_pool_buf[i];
		}
	}
	return RT_NULL;		/* 池满: 丢这一包(与原来堆分配失败时丢包一致) */
}

void uart_rx_pool_put(void *p)
{
	rt_uint8_t i;

	if (p == RT_NULL) {
		return;
	}
	for (i = 0; i < UART_RX_POOL_N; i++) {
		if ((void *)uart_rx_pool_buf[i] == p) {
			uart_rx_pool_busy[i] = 0U;
			return;
		}
	}
}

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
	void *ai_wb2_p;
	void *Sensor_p;
	uint32_t ai_wb2_data[2];
	uint32_t Sensor_data[2];
	
	/* Ai-WB2-07S WiFi+BLE combo module (UART4) */
	if(huart->Instance == ai_wb2_uart->Instance)
	{
		/* 边界检查：防止缓冲区溢出 */
		if(Size >= AI_WB2_RX_BUF_SIZE) {
			Size = AI_WB2_RX_BUF_SIZE - 1;
		}
		
		ai_wb2_p = uart_rx_pool_get(Size+1);			//从静态池取块(中断里不能 malloc)
		if(ai_wb2_p == NULL) {
			/* 无可用块，跳过本次数据，重新启动接收 */
			HAL_UARTEx_ReceiveToIdle_IT(ai_wb2_uart, ai_wb2_rx_buff, sizeof(ai_wb2_rx_buff));
			return;
		}
		
		ai_wb2_rx_buff[Size] = '\0';
		memcpy(ai_wb2_p, ai_wb2_rx_buff, Size);
		((char*)ai_wb2_p)[Size] = '\0';				//确保字符串结尾
		ai_wb2_data[0] = (uint32_t)ai_wb2_p;
		ai_wb2_data[1] = Size;
		if(rt_mq_send(AI_WB2_DATA_MQ, ai_wb2_data, 8) != RT_EOK) {
			uart_rx_pool_put(ai_wb2_p);				//队列满: 归还块
		}
		HAL_UARTEx_ReceiveToIdle_IT(ai_wb2_uart, ai_wb2_rx_buff, sizeof(ai_wb2_rx_buff));
	}
	
	/* Sensor (UART5) */
	if(huart->Instance == Sensor_uart->Instance)
	{
		
		Sensor_p = uart_rx_pool_get(Size+1);			//从静态池取块(中断里不能 malloc)
		if(Sensor_p == NULL) {
			HAL_UARTEx_ReceiveToIdle_IT(Sensor_uart, Sensor_buff, sizeof(Sensor_buff));
			return;
		}
		Sensor_buff[Size] = '\0';
		memcpy(Sensor_p, Sensor_buff, Size);
		Sensor_data[0] = (uint32_t)Sensor_p;
		Sensor_data[1] = Size;
		if(rt_mq_send(SENSOR_DATA_MQ, Sensor_data, 8) != RT_EOK) {
			uart_rx_pool_put(Sensor_p);				//队列满: 归还块
		}
		HAL_UARTEx_ReceiveToIdle_IT(Sensor_uart, Sensor_buff, sizeof(Sensor_buff));		//重新接收
	}
}
/* UART 错误处理回调 - 确保通信恢复 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	/* Ai-WB2-07S WiFi+BLE combo module (UART4) */
	if(huart->Instance == ai_wb2_uart->Instance)
	{
		/* 清除错误标志，重新启动接收 */
		HAL_UART_AbortReceive(huart);
		HAL_UARTEx_ReceiveToIdle_IT(ai_wb2_uart, ai_wb2_rx_buff, sizeof(ai_wb2_rx_buff));
	}
	
	/* Sensor (UART5) */
	if(huart->Instance == Sensor_uart->Instance)
	{
		HAL_UART_AbortReceive(huart);
		HAL_UARTEx_ReceiveToIdle_IT(Sensor_uart, Sensor_buff, sizeof(Sensor_buff));
	}
}

