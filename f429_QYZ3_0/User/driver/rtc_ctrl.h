#ifndef __RTC_CTRL_H
#define __RTC_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
//#include "stm32f4xx_hal_rtc.h"
struct RTC_CTRL{
	RTC_TimeTypeDef GetTime;   //RTC Time
	RTC_DateTypeDef GetDate;   //RTC Time 
	void (*RTC_SetTime)(uint8_t ucHour, uint8_t ucMinute, uint8_t ucSecond);
	void (*RTC_SetDate)(uint8_t ucYear, uint8_t ucMonth, uint8_t ucDay);
	void (*RTC_GetDate)(void);
	void (*timestampToDateTime)(long long timestamp);
};

extern struct RTC_CTRL RTC_ctrl;

void RTC_SetTime(uint8_t ucHour, uint8_t ucMinute, uint8_t ucSecond);
void RTC_SetDate(uint8_t ucYear, uint8_t ucMonth, uint8_t ucDay);
void timestampToDateTime(long long timestamp);		//Ê±¼ä´Á×ª»»

#ifdef __cplusplus
}
#endif

#endif /* __RTC_CTRL_H */

