#include "rtc_ctrl.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

struct RTC_CTRL RTC_ctrl;

int getDayOfWeek(int year, int month, int day) {
    if (month < 3) {
        month += 12;
        year--;
    }
    int h = (day + 2 * month + 3 * (month + 1) / 5 + year + year / 4 - year / 100 + year / 400) % 7 + 1; // 星期一为1，星期日为7
    
    return h;
}

void RTC_SetTime(uint8_t ucHour, uint8_t ucMinute, uint8_t ucSecond)
{
  /*Configure the Time*/
  RTC_ctrl.GetTime.Hours = ucHour;
  RTC_ctrl.GetTime.Minutes = ucMinute;
  RTC_ctrl.GetTime.Seconds = ucSecond;
//  GetTime.TimeFormat = RTC_HOURFORMAT12_AM;
  RTC_ctrl.GetTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  RTC_ctrl.GetTime.StoreOperation = RTC_STOREOPERATION_RESET;

  if(HAL_RTC_SetTime(&hrtc, &RTC_ctrl.GetTime, RTC_FORMAT_BIN) != HAL_OK)
  {
		Error_Handler();
  }
}
void RTC_SetDate(uint8_t ucYear, uint8_t ucMonth, uint8_t ucDay)
{
  /*Configure the Date*/
	RTC_ctrl.GetDate.Year = ucYear;
	RTC_ctrl.GetDate.Month = ucMonth;
	RTC_ctrl.GetDate.Date = ucDay;
	switch(getDayOfWeek(2000 + ucYear,ucMonth,ucDay)){
		case 1:{
			RTC_ctrl.GetDate.WeekDay = RTC_WEEKDAY_MONDAY;
		}break;
		case 2:{
			RTC_ctrl.GetDate.WeekDay = RTC_WEEKDAY_TUESDAY;
		}break;
		case 3:{
			RTC_ctrl.GetDate.WeekDay = RTC_WEEKDAY_WEDNESDAY;
		}break;
		case 4:{
			RTC_ctrl.GetDate.WeekDay = RTC_WEEKDAY_THURSDAY;
		}break;
		case 5:{
			RTC_ctrl.GetDate.WeekDay = RTC_WEEKDAY_FRIDAY;
		}break;
		case 6:{
			RTC_ctrl.GetDate.WeekDay = RTC_WEEKDAY_SATURDAY;
		}break;
		case 7:{
			RTC_ctrl.GetDate.WeekDay = RTC_WEEKDAY_SUNDAY;
		}break;
	}
	if (HAL_RTC_SetDate(&hrtc, &RTC_ctrl.GetDate, RTC_FORMAT_BIN) != HAL_OK)
	{
	Error_Handler();
	}
}

void RTC_GetDate(void)
{
	HAL_RTC_GetTime(&hrtc, &RTC_ctrl.GetTime, RTC_FORMAT_BIN);
	HAL_RTC_GetDate(&hrtc,&RTC_ctrl.GetDate,RTC_FORMAT_BIN);
}

//时间戳转换
void timestampToDateTime(long long timestamp) {
    time_t rawTime = timestamp / 1000 + 1; 	//加1秒当补偿
    struct tm *timeInfo;
	rawTime += 8*60*60;		//北京时间补偿
    // 使用localtime将时间戳转换为本地时间的struct tm结构体
    timeInfo = localtime(&rawTime);

    // 使用strftime将struct tm结构体格式化为字符串并直接打印
    rt_kprintf("当前时间: %04d-%02d-%02d %02d:%02d:%02d\n",
           1900 + timeInfo->tm_year, 1 + timeInfo->tm_mon, timeInfo->tm_mday,
           timeInfo->tm_hour, timeInfo->tm_min, timeInfo->tm_sec);
	RTC_SetDate((1900 + timeInfo->tm_year - 2000),timeInfo->tm_mon + 1,timeInfo->tm_mday);		//设置 rtc 年月日
	RTC_SetTime(timeInfo->tm_hour,timeInfo->tm_min,timeInfo->tm_sec);						//设置 rtc 时分秒
}

int RTC_CLRT_init(void){
	
	RTC_ctrl.RTC_GetDate = RTC_GetDate;
	RTC_ctrl.RTC_SetDate = RTC_SetDate;
	RTC_ctrl.RTC_SetTime = RTC_SetTime;
	RTC_ctrl.timestampToDateTime = timestampToDateTime;
	return RT_EOK;
}
INIT_BOARD_EXPORT(RTC_CLRT_init);
