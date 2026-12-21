#include "pump.h"
#include "aiot_mqtt_data.h"
#include "board_init.h"
#include "input_output.h"
#include "main.h"
#include "rtthread.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PUMP_PROTECT 0 // 泵保护传感器 水位1

static uint16_t pump1_power = 0;
static uint8_t pump1_Enabled = 0;
static uint16_t pump2_power = 0;
static uint8_t pump2_Enabled = 0;
static uint8_t pump1_activate_state = 0;
static uint8_t pump2_activate_state = 0;

// 使能泵电源
void Ctrl_Pump_Power(uint8_t enabled)
{
    if (enabled == 1)
    {
        HAL_GPIO_WritePin(VM_CRT_GPIO_Port, VM_CRT_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(VM_CRT_GPIO_Port, VM_CRT_Pin, GPIO_PIN_RESET);
    }
}

// 水泵正反转
void Ctrl_Pump1_ZF(uint8_t ZF)
{
    if (ZF == 1)
    {
        HAL_GPIO_WritePin(ZF1_GPIO_Port, ZF1_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(ZF1_GPIO_Port, ZF1_Pin, GPIO_PIN_RESET);
    }
}

// 水泵正反转
void Ctrl_Pump2_ZF(uint8_t ZF)
{
    if (ZF == 1)
    {
        HAL_GPIO_WritePin(ZF2_GPIO_Port, ZF2_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(ZF2_GPIO_Port, ZF2_Pin, GPIO_PIN_RESET);
    }
}

// 水泵1初始化
void pump1_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2); // 启动力矩
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); // 转速控制
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    Ctrl_Pump1_ZF(1); // 正转
}

// 水泵2初始化
void pump2_init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // 启动力矩	PWM开始
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4); // 转速控制	PWM开始
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    Ctrl_Pump2_ZF(1); // 正转
}

void ctrl_pump1_power(uint16_t power)
{
    uint16_t i;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    rt_thread_mdelay(50);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, power);
    for (i = 0; i <= 400; i += 2)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, i); // 启动力矩1V
        rt_thread_mdelay(2);
    }
//    	rt_thread_mdelay(100);
//    	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 200);			//启动力矩1.8V
//    	rt_thread_mdelay(200);
//    	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 300);			//启动力矩1.8V
//    	rt_thread_mdelay(100);
//    	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 400);			//启动力矩1.8V
}

void ctrl_pump2_power(uint16_t power)
{
    uint16_t i;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    rt_thread_mdelay(100);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, power);
    for (i = 0; i <= 400; i += 2)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, i); // 启动力矩1V
        rt_thread_mdelay(2);
    }
//    	rt_thread_mdelay(100);
//    	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 200);			//启动力矩1V
//    	rt_thread_mdelay(200);
//    	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 300);			//启动力矩1.8V
//    	rt_thread_mdelay(100);
//    	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 400);			//启动力矩1.8V
}

void pump1(uint16_t power)
{
		//rt_kprintf("%d\r\n",power);
    if (power)
    {
        pump1_Enabled = 1;
        Back_water_UP;  /* 先打开回水电子球阀 */
        rt_thread_mdelay(5000);  /* 等待5秒 */
        pump1_power = power;
    }
    else
    {
		pump1_Enabled = 0;
		Back_water_Down;  /* 关闭回水电子球阀 */
    }
}
void pump2(uint16_t power)
{
    pump2_power = power;
		if (power)
    {
        pump2_Enabled = 1;
    }
    else
    {
				pump2_Enabled = 0;
    }
}

void PUMP_entry(void *parameter)
{
    uint16_t timeout1 = 0;
    uint16_t timeout2 = 0;
    Ctrl_Pump_Power(0); // 水泵总电源
    pump1_init();
    pump2_init();
    while (1)
    {
        if (pump1_Enabled == 0 && pump2_Enabled == 0)
        {
            Ctrl_Pump_Power(0);
        }
        else
        {
            Ctrl_Pump_Power(1);
        }
        if (pump1_Enabled == 1)
        { // 泵1打开状态
						if (PUMP_PROTECT == 1)
						{ // 水位过低
								pump1_activate_state = 10;
								__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0); // 启动力矩
								__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
						}
						else
						{
						}
            switch (pump1_activate_state)
            {
            case 0: {
                ctrl_pump1_power(650);
                pump1_activate_state = 1;
                timeout1 = 3000;
            }
            break;
            case 1: {
                uint8_t pump_cnt = 0;
                uint8_t pump_ok = 0;
                uint8_t old_FG1 = HAL_GPIO_ReadPin(FG1_GPIO_Port, FG1_Pin);
                while (timeout1--)
                {
                    if (HAL_GPIO_ReadPin(FG1_GPIO_Port, FG1_Pin) != old_FG1)
                    {
                        old_FG1 = HAL_GPIO_ReadPin(FG1_GPIO_Port, FG1_Pin);
                        pump_cnt++;
                        if (pump_cnt >= 20)
                        {
                            pump_ok = 1;
                            break;
                        }
                    }
                    rt_thread_mdelay(1);
                }
                if (pump_ok == 1)
                {
                    rt_kprintf("\r\n泵1启动成功\r\n");
                    pump1_activate_state = 2;
                }
                else
                {
                    rt_kprintf("\r\n泵1启动失败 正在尝试重启\r\n");
                    pump1_activate_state = 0;
                }
            }
            break;
            case 2: {
                __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pump1_power);
            }
            break;
case 10: { // 泵体水位低 保护状态
                rt_kprintf("水位过低!!!\r\n");
                rt_thread_mdelay(5000);
                if (Hardware_Mode == 0x02)
                { // 状态相反的水位
                    if (PUMP_PROTECT == 1)
                    {
                        pump1_activate_state = 0;
                    }
                }
                else if (Hardware_Mode == 0x05)
                {
                    if (PUMP_PROTECT == 1)
                    {
                        pump1_activate_state = 0;
                    }
                }
                else
                {
                    if (PUMP_PROTECT == 0)
                    {
                        pump1_activate_state = 0;
                    }
                }
            }
            break;
            }
        }
        else
        {
            pump1_activate_state = 0;
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0); // 关启动力矩(漏关会导致泵以最小力矩继续转)
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0); // 关闭转速
        }
        if (pump2_Enabled == 1)
        { // 泵2打开状态
						if (PUMP_PROTECT == 1)
						{
								// 水位过低
								pump2_activate_state = 10;
								__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0); // 启动力矩
								__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
						}
						else
						{
						}
						switch (pump2_activate_state)
						{
						case 0: {
								ctrl_pump2_power(650);
								pump2_activate_state = 1;
								timeout2 = 3000;
						}
						break;
						case 1: {
								uint8_t pump_cnt = 0;
								uint8_t pump_ok = 0;
								uint8_t old_FG2 = HAL_GPIO_ReadPin(FG2_GPIO_Port, FG2_Pin);
								while (timeout2--)
								{
										if (HAL_GPIO_ReadPin(FG2_GPIO_Port, FG2_Pin) != old_FG2)
										{
												old_FG2 = HAL_GPIO_ReadPin(FG2_GPIO_Port, FG2_Pin);
												pump_cnt++;
												if (pump_cnt >= 20)
												{
														pump_ok = 1;
														break;
												}
										}
										rt_thread_mdelay(1);
								}
								if (pump_ok == 1)
								{
										rt_kprintf("\r\n泵2启动成功\r\n");
										pump2_activate_state = 2;
								}
								else
								{
										rt_kprintf("\r\n泵2启动失败 正在尝试重启\r\n");
										pump2_activate_state = 0;
								}
						}
						break;
						case 2: {
								__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, pump2_power);
						}
						break;
case 10: { // 泵体水位低 保护状态
								rt_kprintf("水位过低!!!\r\n");
								rt_thread_mdelay(5000);
								if (Hardware_Mode == 0x02)
								{ // 状态相反的水位
										if (PUMP_PROTECT == 1)
										{
												pump2_activate_state = 0;
										}
								}
								else
								{
										if (PUMP_PROTECT == 0)
										{
												pump2_activate_state = 0;
										}
								}
						}
						break;
						}
        }
        else
        {
            pump2_activate_state = 0;
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0); // 关闭
        }
        rt_thread_mdelay(1000);
    }
}

int pump_init(void)
{
    rt_thread_t PUMP;

    PUMP = RT_NULL;

    PUMP = rt_thread_create("PUMP", &PUMP_entry, RT_NULL, PUMP_STACK_SIZE, PUMP_PRIORITY, PUMP_TIMESLICE);
    if (PUMP != RT_NULL)
        rt_thread_startup(PUMP);
    return RT_EOK;
}

INIT_APP_EXPORT(pump_init);

void pump(int argc, char **argv)
{
    char *str = argv[1];
    uint8_t num = atoi(argv[1]);
    uint16_t power = atoi(argv[2]);
    if (num == 1)
    {
        rt_kprintf("pump1 power = %d\r\n", power);
        pump1(power);
    }
    else if (num == 2)
    {
        rt_kprintf("pump2 power = %d\r\n", power);
				pump2(power);
    }
}

MSH_CMD_EXPORT(pump, test pump);
