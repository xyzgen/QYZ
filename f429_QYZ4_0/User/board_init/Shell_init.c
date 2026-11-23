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
	
	if(huart->Instance == UART7)
	{
		esp32_s3_link_uart_rx_event(Size);
		return;
	}

}
/* UART 错误处理回调 - 确保通信恢复 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == UART7)
	{
		/* ★ 以前这里是**完全静默**的: UART7 出错(帧错误/溢出/噪声)时,
		 *   现场看不到任何提示, 只会表现为"链路一直没反应".
		 * ★★ 2026-10-30: 这里原来直接 rt_kprintf, 但本回调跑在 **UART7 中断上下文**,
		 *   控制台走 ITM_SendChar(自旋等调试器取字符) —— 在中断里打印,
		 *   调试器一掉线就整机卡死. 现在只让链路层记下错误码, 由链路线程打印. */
		esp32_s3_link_uart_error();
		return;
	}

}

