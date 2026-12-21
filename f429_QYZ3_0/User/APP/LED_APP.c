#include "LED_APP.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"
#include "LED.h"
#include "input_output.h"
#include "voice_ctrl.h"

#define LED1_ON 	;
#define LED1_OFF 	;

static uint8_t Week[8] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40};
						//  0     1    2    3    4    5    6     ??	

static int isTimeInRange(int currentHour, int currentMinute,
    uint32_t time_param) {
uint16_t Star_Minute = time_param & 0xfff;
uint16_t End_Minute = time_param >> 12 & 0xfff;
if (currentHour*60+currentMinute >= Star_Minute && currentHour*60+currentMinute <= End_Minute) {
return 1;
} else {
return 0;
}
}

	void LED_entry(void *parameter){
	float LED2_POWER = 0;
	int R = 0, G = 0, B = 0;
	int W = 0, Y = 0;  /* 白光和黄光，也参与渐变 */
	
	/* 渐变数组定义 */
	static const uint32_t grad_seq_0[] = {13158655u, 6892255u};
	static const uint32_t grad_seq_1[] = {16757860u, 6584575u, 16742460u, 16777215u};
	static const uint32_t grad_seq_2[] = {10808307u, 661326u, 1935283u, 6958192u};
	static const uint32_t grad_seq_3[] = {11393254u, 16777215u, 8600244u, 16588061u, 16560197u, 16751165u, 667486u};
	static const uint32_t grad_seq_4[] = {52945u, 15132410u, 52945u, 15132410u};
	static const uint32_t grad_seq_5[] = {8388736u, 1710618u, 16766720u, 9109504u, 52479u};
	static const uint32_t grad_seq_6[] = {16711680u, 65280u, 255u, 8388736u, 16777215u, 65535u, 16753920u};
	static const uint32_t grad_seq_7[] = {16753920u, 16766720u, 16757575u, 16729344u, 16737095u};
	static const uint32_t *grad_seqs[] = {
		grad_seq_0, grad_seq_1, grad_seq_2, grad_seq_3,
		grad_seq_4, grad_seq_5, grad_seq_6, grad_seq_7
	};
	static const uint8_t grad_lens[] = {2, 4, 4, 7, 4, 5, 7, 5};
	
	/* 状态变量 */
	static uint8_t grad_sel = 0xFF;  /* 0xFF=未匹配渐变数组 */
	static uint8_t grad_idx = 0;     /* 当前渐变颜色索引 */
	uint32_t old_coordinate = 0;     /* 上次的颜色坐标 */
	uint8_t old_brightness = 0;      /* 上次的亮度值 */
	
	while(1){
		/* 判定灯光是否在运行时间内：如果在运行时间内，置零临时开关 */
		if(aliot_data.LED2.LED2 == 1){			//灯开启
			uint8_t in_time_range = 0;
			if(aliot_data.LED2.days_mask & Week[RTC_ctrl.GetDate.WeekDay]){		//日期匹配
				if(isTimeInRange(RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,aliot_data.LED2.time_param_1)){	//时间范围内
					in_time_range = 1;
				}
			}
			/* 在灯光运行时间时置零临时开关（因为此时不需要旁路） */
			if(in_time_range){
				voice_light_temp_override = 0;
			}
			
			/* 判定是否应该运行灯光：在时间范围内 或 临时开关为1 */
			if(in_time_range || voice_light_temp_override){
				__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 255);		//风扇开启
					
				uint32_t coord = aliot_data.LED2.pwm_light_coordinate;
				uint8_t brightness = (aliot_data.LED2.pwm_light_data >> 8) & 0xFF;
					
				/* 检测颜色或亮度变化 */
				if(coord != old_coordinate || brightness != old_brightness){
					old_coordinate = coord;
					old_brightness = brightness;
						
					/* 重新匹配渐变数组 */
					grad_sel = 0xFF;
					for(uint8_t si = 0; si < 8; si++){
						if(coord == grad_seqs[si][0]){
							grad_sel = si;
							grad_idx = 0;
							break;
						}
					}
				}
					
				/* 计算当前目标颜色 */
				uint32_t target_color;
				if(grad_sel != 0xFF){
					/* 渐变模式：按数组循环渐变 */
					target_color = grad_seqs[grad_sel][(uint8_t)(grad_idx % grad_lens[grad_sel])];
				}else{
					/* 单色模式：目标就是当前颜色坐标 */
					target_color = coord;
				}
					
				/* 计算目标RGB值（应用亮度） */
				LED2_POWER = brightness;
				int tr = (int)(((target_color >> 16) & 0xFF) * (LED2_POWER / 255.0f));
				int tg = (int)(((target_color >> 8) & 0xFF) * (LED2_POWER / 255.0f));
				int tb = (int)((target_color & 0xFF) * (LED2_POWER / 255.0f));
					
				/* 渐变到目标颜色 */
				if(R < tr) R++; else if(R > tr) R--;
				if(G < tg) G++; else if(G > tg) G--;
				if(B < tb) B++; else if(B > tb) B--;
					
				/* 计算目标W/Y值 */
				int tw, ty;
				if(grad_sel != 0xFF){
					/* 渐变模式：W为RGB均值，Y为0 */
					tw = (R + G + B) / 3;
				}else{
					/* 单色模式：W/Y从数据中提取 */
					tw = (int)(((aliot_data.LED2.pwm_light_data >> 16) & 0xFF) * (LED2_POWER / 255.0f));
				}
				ty = (int)(((aliot_data.LED2.pwm_light_data >> 24) & 0xFF) * (LED2_POWER / 255.0f));
					
				/* W/Y渐变 */
				if(W < tw) W++; else if(W > tw) W--;
				if(Y < ty) Y++; else if(Y > ty) Y--;
					
				Ctrl_LED_RGB(R, G, B);
				Ctrl_LED_WY(W, Y);
					
				/* 渐变模式下，到达目标颜色后切换到下一个 */
				if(grad_sel != 0xFF && R == tr && G == tg && B == tb){
					grad_idx++;
				}
			}else{
				/* 时间范围外且临时开关为0：关闭风扇，渐变熄灭 */
				__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
				if (R > 0x00){if(R > 2){R = R-2;}else{R=0;}}
				if (G > 0x00){if(G > 2){G = G-2;}else{G=0;}}
				if (B > 0x00){if(B > 2){B = B-2;}else{B=0;}}
				if (W > 0x00){if(W > 2){W = W-2;}else{W=0;}}
				if (Y > 0x00){if(Y > 2){Y = Y-2;}else{Y=0;}}
				Ctrl_LED_RGB(R,G,B);
				Ctrl_LED_WY(W,Y);
			}
		}else{
			/* 关闭：关闭风扇，渐变熄灭 */
			__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
			if (R > 0x00){if(R > 2){R = R-2;}else{R=0;}}
			if (G > 0x00){if(G > 2){G = G-2;}else{G=0;}}
			if (B > 0x00){if(B > 2){B = B-2;}else{B=0;}}
			if (W > 0x00){if(W > 2){W = W-2;}else{W=0;}}
			if (Y > 0x00){if(Y > 2){Y = Y-2;}else{Y=0;}}
			Ctrl_LED_RGB(R,G,B);
			Ctrl_LED_WY(W,Y);
		}
		
		if(aliot_data.LED1.LED1 == 1){			//LED1开启
			if(aliot_data.LED1.days_mask & Week[RTC_ctrl.GetDate.WeekDay]){		//日期匹配
				if(isTimeInRange(RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,aliot_data.LED1.time_param_1)){	//时间范围内
					LED1_ON;
				}else{
					LED1_OFF;
				}
			}else{
				LED1_OFF;
			}
		}else{
			LED1_OFF;
		}
		rt_thread_mdelay(60);
	}
}

int LED_APP_init(void){
	rt_thread_t LED_APPID;
	
	LED_APPID = rt_thread_create("LED_APP",                  
                           &LED_entry, RT_NULL,
                           LED_APP_STACK_SIZE,
                           LED_APP_PRIORITY,
                           LED_APP_TIMESLICE);
    if (LED_APPID != RT_NULL)
        rt_thread_startup(LED_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(LED_APP_init);