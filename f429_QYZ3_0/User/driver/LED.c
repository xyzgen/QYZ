#include "LED.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* 
*	函数名：Ctrl_LED1_RGB
*	用途：控制LED1 RGB颜色
*		参数：R,G,B分别控制红绿蓝三种颜色亮度（参数范围0~255）
*/
void Ctrl_LED1_RGB(uint8_t R,uint8_t G,uint8_t B){
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, R);		//灯光1 红色
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, G);		//灯光1 绿色
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, B);		//灯光1 蓝色
}

/* 
*	函数名：Ctrl_LED2_RGB
*	用途：控制LED2 RGB颜色
*		参数：R,G,B分别控制红绿蓝三种颜色亮度（参数范围0~255）
*/
void Ctrl_LED2_RGB(uint8_t R,uint8_t G,uint8_t B){
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, R);		//灯光2 红色
	__HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, G);		//灯光2 绿色
	__HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, B);		//灯光2 蓝色
}

/* 
*	函数名：Ctrl_LED_RGB
*	用途：控制两个通道LED RGB颜色
*		参数：R,G,B分别控制红绿蓝三种颜色亮度（参数范围0~255）
*/
void Ctrl_LED_RGB(uint8_t R,uint8_t G,uint8_t B){
//	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, R);		//灯光1 红色
//	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, G);		//灯光1 绿色
//	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, B);		//灯光1 蓝色
//	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, R);		//灯光2 红色
//	__HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, G);		//灯光2 绿色
//	__HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, B);		//灯光2 蓝色
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, B);		//灯光1 红色
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, G);		//灯光1 绿色
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, R);		//灯光1 蓝色
}
/* 
*	函数名：Ctrl_LED_WY
*	用途：控制两个通道LED RGB颜色
*		参数：R,G,B分别控制红绿蓝三种颜色亮度（参数范围0~255）
*/
void Ctrl_LED_WY(uint8_t W,uint8_t Y){
	__HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, W);		//灯光2 白色
	__HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, Y);		//灯光2 黄色
	
}

int led_init(void){
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1);		//灯光1 红色
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_2);		//灯光1 绿色
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_3);		//灯光1 蓝色
	
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_1);		//灯光2 红色
	HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_2);		//灯光2 绿色
	HAL_TIM_PWM_Start(&htim12,TIM_CHANNEL_1);		//灯光2 蓝色
	
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 0);		//灯光1 红色	关
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 0);		//灯光1 绿色	关
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, 0);		//灯光1 蓝色	关
	
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);		//灯光2 红色	关	
	__HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, 0);		//灯光2 绿色	关	
	__HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, 0);		//灯光2 蓝色	关	
    return RT_EOK;
}

INIT_APP_EXPORT(led_init);

void LED1(int argc, char**argv)
{
	char* str = argv[1];	
	uint8_t R = atoi(argv[1]);
    uint8_t G = atoi(argv[2]);
	uint8_t B = atoi(argv[3]);
	Ctrl_LED1_RGB(R,G,B);
}

MSH_CMD_EXPORT(LED1 , test LED1);

void LED2(int argc, char**argv)
{
	char* str = argv[1];	
	uint8_t R = atoi(argv[1]);
    uint8_t G = atoi(argv[2]);
	uint8_t B = atoi(argv[3]);
	Ctrl_LED2_RGB(R,G,B);
}

MSH_CMD_EXPORT(LED2 , test LED2);
