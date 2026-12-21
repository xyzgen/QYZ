#include "Feed.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "aiot_mqtt_data.h"
#include "rtc_ctrl.h"
#include "pump.h"
#include "Rinsepump.h"
#include "input_output.h"

#define CLOSE_Feed 		FEED_OFF
#define OPEN_Feed 		FEED_ON
#define CLOSE_Circulating_pump 		pump1(0)		//循环泵关

/* ==========================================================================
 * 喂食时停循环泵（以动作锁实现）
 *
 * 需求:
 *   1) 打开喂食 -> 停循环泵 FeedPauseTime 秒（云端可配, 默认 600 秒 = 10 分钟）
 *   2) 收到喂食开关=0 -> 立刻退出喂食, 循环泵马上恢复（不再等停泵时间到）
 *   3) 停泵时间到 -> 结束本轮喂食, 循环泵恢复, 并上报喂食开关=0 给云端
 *
 * 做法：复用换水/反冲洗/排污共用的动作锁 g_action_lock
 *   - 取锁后关循环泵并持锁：PUMP_APP 看到 g_action_lock != 0 就不再碰循环泵；
 *   - 放锁：PUMP_APP 下一拍按原时间策略自动恢复循环泵。
 *   - 锁被别的动作占用时先挂起请求，锁空闲后补取；等待超过一个停泵时长仍未取到
 *     则放弃本次请求，避免很久以后突然停泵。
 * ========================================================================== */
#define FEED_PAUSE_TIME_DEFAULT_SEC	600U		/* 默认停泵 10 分钟 */

static uint8_t Week[8] = {0x00,0x01,0x02,0x04,0x08,0x10,0x20,0x40};
						//  0     1    2    3    4    5    6     日

/* 喂食停泵锁状态 */
static uint8_t   feed_lock_held    = 0U;	/* 1=本模块持有动作锁，循环泵保持关 */
static uint8_t   feed_lock_pending = 0U;	/* 1=已请求停泵，等待动作锁空闲 */
static uint8_t   feed_session      = 0U;	/* 1=本轮喂食会话进行中（停泵窗口内） */
static rt_tick_t feed_lock_expire  = 0U;	/* 持锁到期时刻 */
static rt_tick_t feed_pending_tick = 0U;	/* 挂起请求的发起时刻 */
static uint32_t  feed_pause_sec    = FEED_PAUSE_TIME_DEFAULT_SEC;	/* 本轮停泵时长(秒) */

static int isTimeInRange(int currentHour, int currentMinute, uint32_t time_param) {
	uint8_t Star_Hour =  (time_param & 0xfff) /60;
	uint8_t Star_Minute = (time_param & 0xfff) % 60;
	uint8_t End_Hour =  ((time_param >> 12) & 0xfff) /60;
	uint8_t End_Minute =  ((time_param >> 12) & 0xfff) % 60;
    if (currentHour > Star_Hour && currentHour < End_Hour) {
        return 1; // 在小时范围内
    } else if (currentHour == Star_Hour && currentMinute >= Star_Minute) {
        return 1; // 在开始小时，并且在分钟范围内
    } else if (currentHour == End_Hour && currentMinute <= End_Minute) {
        return 1; // 在结束小时，并且在分钟范围内
    } else {
        return 0; // 不在范围内
    }
}

/* 取停泵时长：优先用云端 FeedPauseTime，0/非法用默认值，超过上限按上限 */
static uint32_t feed_get_pause_sec(void)
{
	uint32_t sec = g_feed.FeedPauseTime;

	if (sec == 0U) {
		sec = FEED_PAUSE_TIME_DEFAULT_SEC;
	}
	if (sec > FEED_PAUSE_TIME_MAX_SEC) {
		sec = FEED_PAUSE_TIME_MAX_SEC;
	}
	return sec;
}

/* 请求：喂食期间停循环泵
 * 已持锁 -> 把停泵窗口重新拉满
 * 未持锁 -> 挂起请求，等动作锁空闲再取锁
 */
static void feed_request_stop_pump(void)
{
	rt_tick_t now = rt_tick_get();

	feed_pause_sec = feed_get_pause_sec();
	if (feed_lock_held != 0U) {
		feed_lock_expire = now + rt_tick_from_millisecond((rt_int32_t)(feed_pause_sec * 1000U));
		return;
	}
	feed_pending_tick = now;		/* 记录请求时刻，停泵窗口从这一刻起算 */
	feed_lock_pending = 1U;
}

/* 结束本轮喂食：放锁让循环泵恢复
 * report_cloud=1 时把喂食开关清零并上报云端（停泵时间到时用）
 */
static void feed_session_end(uint8_t report_cloud)
{
	if (feed_lock_held != 0U) {
		feed_lock_held = 0U;
		g_action_lock = 0U;		/* 释放动作锁：PUMP_APP 恢复控制循环泵 */
		rt_kprintf("[Feed] circulation pump lock released, pump resumes\r\n");
	}
	feed_lock_pending = 0U;
	feed_session = 0U;
	if (report_cloud != 0U) {
		g_feed.Feed.Feed = 0U;	/* 设备侧同步清零，与云端保持一致 */
		Aliyun_Property_Reported("{\"Feed\":0}");
		rt_kprintf("[Feed] feed finished, reported Feed=0 to cloud\r\n");
	}
}

/* 动作锁管理：取锁 / 停泵时间到释放 */
static void feed_pump_lock_process(void)
{
	rt_tick_t now = rt_tick_get();

	if (feed_lock_held != 0U) {
		if ((rt_int32_t)(now - feed_lock_expire) >= 0) {
			/* 停泵时间到：结束本轮喂食，循环泵恢复，并上报喂食开关=0 */
			feed_session_end(1U);
		}
		return;
	}

	if (feed_lock_pending != 0U) {
		if ((rt_int32_t)(now - feed_pending_tick)
			>= (rt_int32_t)rt_tick_from_millisecond((rt_int32_t)(feed_pause_sec * 1000U))) {
			/* 等锁超时：动作锁一直被别的动作占着，放弃本次停泵请求 */
			feed_session_end(1U);
			rt_kprintf("[Feed] stop-pump request dropped, action lock busy over %u s\r\n",
				(unsigned)feed_pause_sec);
			return;
		}
		if (g_action_lock == 0U) {		/* 锁空闲才取，不抢别的动作 */
			g_action_lock = 1U;
			feed_lock_held = 1U;
			feed_lock_pending = 0U;
			feed_session = 1U;
			/* 从请求时刻起算停泵时长；等待期间已耗掉的时间自然扣掉 */
			feed_lock_expire = feed_pending_tick
				+ rt_tick_from_millisecond((rt_int32_t)(feed_pause_sec * 1000U));
			CLOSE_Circulating_pump;		/* 关循环泵 */
			rt_kprintf("[Feed] feeding: circulation pump stopped for %u s\r\n",
				(unsigned)feed_pause_sec);
		}
	}
}

void Feed_entry(void *parameter){
//	RTC_ctrl.GetDate.WeekDay;
	uint8_t last_feed_switch = 0xFFU;	/* 0xFF=未初始化，上电首轮不产生上升沿 */
	uint8_t last_feed_output = 0U;		/* 喂食输出上一拍状态 */
	while(1){
		uint8_t feed_switch_on = (g_feed.Feed.Feed != 0U) ? 1U : 0U;
		uint8_t feed_output_on = 0U;

		/* ---------- 喂食输出 ---------- */
		if(feed_switch_on != 0U){			//判断总开关
			if(g_feed.Feed.days_mask & Week[RTC_ctrl.GetDate.WeekDay]){		//判断星期
				if(isTimeInRange(RTC_ctrl.GetTime.Hours,RTC_ctrl.GetTime.Minutes,g_feed.Feed.time_param_1)){	//判断是否在规定时间
					feed_output_on = 1U;		//在喂食时间段内
				}
			}
		}
		if(feed_output_on != 0U){
			OPEN_Feed;		//打开喂食器
		}else{
			CLOSE_Feed;		//关闭喂食器
		}

		/* ---------- 喂食时停循环泵（动作锁） ---------- */
		/* 触发点1：喂食总开关由关变开 */
		if(last_feed_switch == 0xFFU){
			last_feed_switch = feed_switch_on;		/* 上电首轮只记录状态，不触发停泵 */
		}else{
			if((last_feed_switch == 0U) && (feed_switch_on != 0U)){
				feed_request_stop_pump();
				rt_kprintf("[Feed] feed switch on, request circulation pump stop\r\n");
			}else if((last_feed_switch != 0U) && (feed_switch_on == 0U)){
				/* 收到喂食开关=0：立刻退出喂食，循环泵马上恢复，不再等停泵时间到 */
				if((feed_session != 0U) || (feed_lock_pending != 0U)){
					feed_session_end(0U);
					rt_kprintf("[Feed] feed switch off, exit feed now\r\n");
				}
			}
			last_feed_switch = feed_switch_on;
		}
		/* 触发点2：喂食输出真正打开（到点开始投喂） */
		if((last_feed_output == 0U) && (feed_output_on != 0U)){
			feed_request_stop_pump();
			rt_kprintf("[Feed] feeding started, request circulation pump stop\r\n");
		}
		last_feed_output = feed_output_on;

		/* 锁管理：取锁 / 停泵时间到释放 */
		feed_pump_lock_process();

		rt_thread_mdelay(1000);
	}
}



int Feed_APP_init(void){
	rt_thread_t Feed_APPID;

	Feed_APPID = rt_thread_create("Feed_APP",
                           &Feed_entry, RT_NULL,
                           GERM_APP_STACK_SIZE,
                           GERM_APP_PRIORITY,
                           GERM_APP_TIMESLICE);
    if (Feed_APPID != RT_NULL)
        rt_thread_startup(Feed_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Feed_APP_init);
