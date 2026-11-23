#include "board_init.h"
#include "main.h"
#include "rtthread.h"
#include "rtc_ctrl.h"
#include "aiot_mqtt_data.h"
#include "OTA.h"
#include "input_output.h"
#include "esp32_s3_link.h"
#include "ble_service.h"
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
 
/* PVD中断处理 */
void PVD_IRQHandler(void)
{
    if(__HAL_PWR_GET_FLAG( PWR_FLAG_PVDO ))    /* 1为VDD小于PVD阈值,掉电情况 */
    {
        /* 掉电前的紧急处理 */
//		HAL_GPIO_WritePin(ESP_EN_GPIO_Port,ESP_EN_Pin,GPIO_PIN_RESET); 
		save_aiot_data(&aliot_data);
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

	MX_I2C3_Init();
	MX_UART7_Init();
	MX_USART1_UART_Init();
	MX_USART2_UART_Init();
	MX_USART6_UART_Init();
	MX_USART3_UART_Init();
	MX_ADC1_Init();
	MX_ADC2_Init();		/* DC 口电流检测 (PB0/PB1/PC5) */
	MX_ADC3_Init();		/* DC 口电流检测 (PA0/PA1/PF7~PF10) */



	MX_UART5_Init();
	MX_IWDG_Init();
	/* 先注册蓝牙业务回调, 再启动链路, 避免首帧早于回调注册 */
	ble_service_init();
	/* ★ 链路**不在 board 级启动**(2026-10-30 实机故障):
	 *   RT-Thread 的 rtthread_startup() 顺序是
	 *       rt_hw_board_init()          <- board 级 init 在这里跑(就是现在这一行)
	 *       rt_system_scheduler_init()  <- rt_thread_priority_table[] 到这里才 rt_list_init
	 *   在 board 级调 rt_thread_startup() -> rt_schedule_insert_thread() ->
	 *   rt_list_insert_before(&rt_thread_priority_table[16], ...) -> **那时的链表还没初始化**
	 *   -> 紧接着 rt_system_scheduler_init() 的 rt_list_init() 把链表重置, 线程被彻底抹掉
	 *   -> **线程永远不会被调度**(实机证据: st=5(就绪) 但 link=0(线程没跑),
	 *      UART 收到字节 rx_bytes 在涨, 但一帧都解不出来 rx=0).
	 *   链路线程改到 APP 级启动(见 net_work.c 的 net_work_init), 和 NET_WORK 同级. */
	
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
	/* ★ 设备配置(时序/DC 映射/传感器取反/机型)从同一条策略记录里解出来.
	 *   必须在 read_aiot_data 之后: 它读的是 aliot_data.dev_cfg_blob。
	 *   在它之前, dev_cfg() 返回的是**出厂默认值**(= 旧固件写死的那份), 所以
	 *   即使业务线程起得比 main 早, 也不会拿到全 0 的时间参数。 */
	dev_cfg_load_from_aliot();
	
	/* 每次重启都强制设置WorkMode为3（辅助协同模式） */
	aliot_data.WorkMode = 3;
	save_aiot_data(&aliot_data);  /* 保存状态到Flash */
	rt_kprintf("WorkMode set to 3 on every boot\r\n");
	
	rt_kprintf("\r\nVERSIONS : %s\r\n",CURRENT_VERSIONS);
	rt_kprintf("\r\nWIFI_SSID : %s\r\n",user_data.WIFI_SSID);
	rt_kprintf("WIFI_PASSWORD : %s\r\n",user_data.WIFI_PASSWORD);
	rt_kprintf("EXAMPLE_PRODUCT_KEY : %s\r\n",user_data.EXAMPLE_PRODUCT_KEY);
	rt_kprintf("EXAMPLE_DEVICE_NAME : %s\r\n",user_data.EXAMPLE_DEVICE_NAME);
	/* ★ 2026-11-23: 机型配置(KEY1~KEY4 选型号)已**废弃并删除** —— 那是旧功能。
	 *   这四个键现在只做一件事: **产线 DC 零点标定**的触发。
	 *   任意一个键短接到 3V3(H1 奇数脚)即进入标定模式(见 dc_current.c)。 */
	Hardware_Mode = 0U;
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY1_GPIO_Port,KEY1_Pin);
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY2_GPIO_Port,KEY2_Pin) << 1;
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY3_GPIO_Port,KEY3_Pin) << 2;
	Hardware_Mode |= HAL_GPIO_ReadPin(KEY4_GPIO_Port,KEY4_Pin) << 3;
	rt_kprintf("CAL trigger keys : 0x%x (0=normal, non-0=DC calibration)\r\n",
	           Hardware_Mode);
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
