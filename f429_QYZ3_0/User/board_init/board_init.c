#include "board_init.h"
#include "main.h"
#include "rtthread.h"
#include "rtc_ctrl.h"
#include "aiot_mqtt_data.h"
#include "OTA.h"
#include "input_output.h"
#include <stdio.h>
IWDG_HandleTypeDef hiwdg;
uint8_t Hardware_Mode = 0x00;

/* IWDG init function */
void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
  hiwdg.Init.Reload = 3000;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_TIM;
  PeriphClkInitStruct.TIMPresSelection = RCC_TIMPRES_ACTIVATED;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}
/* 初始化PVD */
void PVD_Init(void)
{
    PWR_PVDTypeDef PvdStruct;
	HAL_PWREx_DisableFlashPowerDown();
    HAL_PWR_EnablePVD();                        /* 使能PVD */
 
    PvdStruct.PVDLevel = PWR_PVDLEVEL_6;        /* PVD阈值3.1V */
    PvdStruct.Mode = PWR_PVD_MODE_IT_RISING;    /* 检测掉电 */
    HAL_PWR_ConfigPVD(&PvdStruct);
 
    HAL_NVIC_SetPriority(PVD_IRQn, 0, 0);       /* 配置PVD中断优先级 */
    HAL_NVIC_EnableIRQ(PVD_IRQn);               /* 使能PVD中断 */
}
 
/* PVD中断处理
 * 注意: 中断里绝对不能写 Flash —— 擦写期间 CPU 无法从 Flash 取指, 连中断代码本身都跑不了,
 *       结果是整机死机 -> 看门狗复位 -> MQTT 断线。配置持久化交给 Local_Save 线程
 *       (配置一变 1 秒内就落盘), 掉电前的最后一次保存也由它保证。 */
void PVD_IRQHandler(void)
{
    if(__HAL_PWR_GET_FLAG( PWR_FLAG_PVDO ))    /* 1为VDD小于PVD阈值,掉电情况 */
    {
        /* 掉电前的紧急处理 */
//		HAL_GPIO_WritePin(ESP_EN_GPIO_Port,ESP_EN_Pin,GPIO_PIN_RESET); 
    }
}
int board_init(void){
	/* Configure the peripherals common clocks */
	PeriphCommonClock_Config();

	/* USER CODE BEGIN SysInit */

	/* USER CODE END SysInit */

	/* Initialize all configured peripherals */
	extern void SystemClock_Config(void);
	SystemClock_Config();
	MX_GPIO_Init();
	MX_DMA_Init();
	MX_RTC_Init();
	MX_TIM1_Init();
	MX_UART4_Init();
	MX_USART1_UART_Init();
	MX_USART2_UART_Init();
	MX_USART3_UART_Init();
	MX_ADC1_Init();
	MX_TIM4_Init();
	MX_TIM8_Init();
	MX_TIM9_Init();
	MX_TIM12_Init();
	MX_UART5_Init();
	MX_IWDG_Init();
	
//	PVD_Init();
	
	/* USER CODE BEGIN 2 */
	
	return RT_EOK;
}
INIT_BOARD_EXPORT(board_init);

extern uint8_t cmd_buff[100];
int main(void)
{ 	
	rt_thread_delay(200);
	read_connect_data(&user_data);			//从flash获取连接网络数据
	read_aiot_data(&aliot_data);			//从flash获取阿里云属性数据
	
	/* 喂食开关是运行态: 开机一律清 0, 不从 Flash 续上(Flash 里存的也永远是 0) */
	g_feed.Feed.Feed = 0U;
	rt_kprintf("Feed switch forced to 0 on boot\r\n");
	
	/* 每次重启都强制设置WorkMode为3（辅助协同模式） */
	//aliot_data.WorkMode = 3;
	/* 反冲洗开关是运行态: 开机一律清 0，不从 Flash 续上。
	 * 自动反冲洗期间会把 RinsePump 置 1（复用手动开关语义并上报），
	 * 若此时掉电，Flash 里会残留 1，开机后不应自动再跑一次反冲洗。 */
	aliot_data.Rinse.RinsePump = 0;
	save_aiot_data(&aliot_data);  /* 保存状态到Flash */
	rt_kprintf("WorkMode set to 3 on every boot\r\n");
	
	rt_kprintf("\r\nVERSIONS : %s\r\n",CURRENT_VERSIONS);
	rt_kprintf("\r\nWIFI_SSID : %s\r\n",user_data.WIFI_SSID);
	rt_kprintf("WIFI_PASSWORD : %s\r\n",user_data.WIFI_PASSWORD);
	rt_kprintf("EXAMPLE_PRODUCT_KEY : %s\r\n",user_data.EXAMPLE_PRODUCT_KEY);
	rt_kprintf("EXAMPLE_DEVICE_NAME : %s\r\n",user_data.EXAMPLE_DEVICE_NAME);
	rt_kprintf("EXAMPLE_DEVICE_SECRET : %s\r\n",user_data.EXAMPLE_DEVICE_SECRET);
	rt_kprintf("Hardware_Mode : %x\r\n",Hardware_Mode);
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY1_GPIO_Port,KEY1_Pin);
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY2_GPIO_Port,KEY2_Pin) << 1;
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY3_GPIO_Port,KEY3_Pin) << 2;
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY4_GPIO_Port,KEY4_Pin) << 3;
	rt_kprintf("Hardware_Mode : %x\r\n",Hardware_Mode);
	switch(Hardware_Mode){
		case 0x00:{
			rt_kprintf("标准低滤\r\n");		//标准缸底滤
		}break;
		case 0x01:{
			rt_kprintf("滴流低滤\r\n");		//葵英缸底滤
		}break;
		case 0x02:{
			rt_kprintf("珠海项目底滤\r\n");
		}break;
		case 0x03:{}break;
	}
	while(1){
		
		HAL_IWDG_Refresh(&hiwdg);			//喂狗
HAL_GPIO_TogglePin(LED1_GPIO_Port,LED1_Pin);		//板载系统灯
		RTC_ctrl.RTC_GetDate();
		rt_thread_delay(1000);
//		rt_kprintf("CGQ1 = %d\r\n",CGQ1);
//		rt_kprintf("CGQ2 = %d\r\n",CGQ2);
//		rt_kprintf("CGQ3 = %d\r\n",CGQ3);
//		rt_kprintf("%d : %d: %d\r\n",RTC_ctrl.GetDate.Year,RTC_ctrl.GetDate.Month,RTC_ctrl.GetDate.Date);
//		rt_kprintf("%d : %d: %d\r\n",RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,RTC_ctrl.GetTime.Seconds);
	}
}
