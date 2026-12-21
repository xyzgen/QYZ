#include "rtthread.h"
#include "cJSON.h"
#include "json_analysis.h"
#include "aiot_mqtt_data.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "net_work.h"
#include "OTA.h"
#include "rtc_ctrl.h"

#define DBG_TAG "app.cjson.tools.example1"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define CHANGE_WATER_TIME_MAX_SEC    (24U * 60U * 60U)
#define RINSE_INTERVAL_MAX_SEC       (7U * 24U * 60U * 60U)

/* time_param 取值上限: 两套格式都要收得下, 所以取满 32 bit.
 * 老格式(12+12)的合法值恒 < 2^24, 新格式(days != 0)恒 >= 2^25,
 * 落在中间的由 sched_tp_classify 判成"死区"并拒绝(见 aliot_data_types.h). */
#define STRATEGY_TIME_PARAM_MAX      (0xFFFFFFFFUL)
/* days_mask 只用 bit0-6(Week[8] 掩码表), bit7 永远匹配不上任何一天.
 * 钳到 0x7F: 旧固件 valueint 截断会把 300 存成 44(周二/三/五), 新固件存 255
 * (每天) —— 同一个下发两版执行日不同, 而且 Flash 里的旧值和新下发会存的值长期不一致.
 * 统一钳到 0x7F 后, 设备现值与新下发存的值一致(都是"每天"). */
#define STRATEGY_DAYS_MASK_MAX       (0x7FUL)

/* 读取一个无符号整数字段.
 * 直接把 ->valuedouble 赋给 uint32_t 会有两个问题:
 *   1) 负数/超大值时越界转换是未定义行为;
 *   2) 带小数的值被静默截断, 线上无法定位.
 * 这里统一做类型/符号/范围校验, 非法值拒绝并打印日志.
 * 语义: 非法值一律拒绝(返回 0), 由调用方保留旧值, 不把非法下发静默写成 0. */
static uint8_t get_uint_field(cJSON *item, uint32_t maximum, const char *tag, const char *name, uint32_t *out)
{
	double value;

	if (item == RT_NULL || !cJSON_IsNumber(item)) {
		rt_kprintf("[JSON] %s.%s rejected: not a number\r\n", tag, name);
		return 0;
	}
	value = item->valuedouble;
	if (value < 0.0) {
		rt_kprintf("[JSON] %s.%s rejected: negative value\r\n", tag, name);
		return 0;
	}
	if (value > (double)maximum) {
		rt_kprintf("[JSON] %s.%s limited to %lu\r\n", tag, name, (unsigned long)maximum);
		*out = maximum;
		return 1;
	}
	if (value != (double)(uint32_t)value) {
		rt_kprintf("[JSON] %s.%s fractional value truncated\r\n", tag, name);
	}
	*out = (uint32_t)value;
	return 1;
}

/* 取一个有界秒数字段. 与 get_uint_field 同一套语义:
 * 非法值(非数字/负数)拒绝并返回 0, 调用方据此保留旧值; 超范围钳位到上限. */
static uint8_t get_bounded_seconds(cJSON *item, uint32_t maximum, const char *name, uint32_t *out)
{
	uint32_t value;

	if (get_uint_field(item, maximum, "param", name, &value) == 0U) {
		return 0U;
	}
	*out = value;
	return 1U;
}

/* 策略对象: days_mask + time_param_1..5
 * 云端格式不变: 一个 days_mask + 5 个 time_param.
 *  - time_param 支持两套格式, 设备按值域自动判别(判别/解包在 aliot_data_types.h):
 *      老格式: start(12) | end(12)<<12, 值恒 < 2^24
 *      新格式: start(11) | end(11)<<11 | gear(3)<<22 | days(7)<<25, 有效段恒 >= 2^25
 *  - 老格式: 段级星期用云端那一份 days_mask(复制到 5 段), 段级档位=0(继承模块级)
 *  - 新格式: 段级星期/档位用值里自带的, 不受云端那份 days_mask 影响
 *  - time_param == 0 -> 该段清成零长度窗口(start=end=0, 执行层跳过).
 *    星期掩码保留: 回执的 days_mask 是 5 段按位 AND, 保留才和云端下发值对得上
 *  - start > end(配错, 跨午夜请拆两段) / 分钟越界 / 落在判别死区:
 *    拒绝 + 保留旧值 + 告警 */
struct Strategy_Params {
	uint8_t  has_days_mask;
	uint8_t  has_window[SCHED_WINDOW_COUNT];
	uint8_t  days_mask;
	uint8_t  fmt[SCHED_WINDOW_COUNT];        /* SCHED_TP_FMT_OLD / _NEW */
	uint16_t start_min[SCHED_WINDOW_COUNT];
	uint16_t end_min[SCHED_WINDOW_COUNT];
	uint8_t  gear[SCHED_WINDOW_COUNT];       /* 只对新格式有意义 */
	uint8_t  days[SCHED_WINDOW_COUNT];       /* 只对新格式有意义 */
};

static const char *const g_strategy_time_name[SCHED_WINDOW_COUNT] = {
	"time_param_1", "time_param_2", "time_param_3", "time_param_4", "time_param_5"
};

/* 解析一个策略对象, 返回 1 表示至少有一个字段被成功解析 */
static uint8_t parse_strategy_object(cJSON *strategy, const char *tag, struct Strategy_Params *out)
{
	cJSON *item;
	uint32_t value;
	uint32_t disp_start;
	uint32_t disp_end;
	uint8_t  fmt;
	uint8_t  rc;
	uint8_t  i;
	uint8_t  parsed = 0;

	if (strategy == RT_NULL || !cJSON_IsObject(strategy)) {
		rt_kprintf("[JSON] %s rejected: not an object\r\n", tag);
		return 0;
	}
	memset(out, 0, sizeof(*out));

	item = cJSON_GetObjectItem(strategy, "days_mask");
	if (item != RT_NULL && get_uint_field(item, STRATEGY_DAYS_MASK_MAX, tag, "days_mask", &value) != 0U) {
		out->has_days_mask = 1;
		out->days_mask = (uint8_t)value;
		parsed = 1;
	}

	for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
		item = cJSON_GetObjectItem(strategy, g_strategy_time_name[i]);
		if (item == RT_NULL) {
			continue;
		}
		if (get_uint_field(item, STRATEGY_TIME_PARAM_MAX, tag, g_strategy_time_name[i], &value) == 0U) {
			continue;		/* 非法值: 保留旧值 */
		}
		fmt = sched_tp_classify(value);
		if (fmt == SCHED_TP_FMT_ILLEGAL) {
			/* 判别死区 [2^24, 2^25): 既不是合法老格式(老格式值恒 < 2^24),
			 * 也不满足新格式 days != 0(有效段恒 >= 2^25).
			 * 这类值多半是"新格式里 days=0 却带了档位"的坏值: 它落进老格式区间,
			 * 会被解成乱掉的 start/end, 变成一个看起来合法的错误时间窗. 直接拒绝. */
			rt_kprintf("[JSON] %s.%s rejected: value 0x%08X is in the format dead zone\r\n",
						tag, g_strategy_time_name[i], (unsigned)value);
			continue;
		}
		if (fmt == SCHED_TP_FMT_NEW) {
			disp_start = (value >> SCHED_WIN_START_SHIFT) & SCHED_WIN_START_MASK;
			disp_end = (value >> SCHED_WIN_END_SHIFT) & SCHED_WIN_END_MASK;
			rc = sched_tp_decode_new(value, &out->start_min[i], &out->end_min[i],
									 &out->gear[i], &out->days[i]);
			if (rc == SCHED_TP_ERR_RANGE) {
				/* 分钟字段越界(>1439). 例如 0x0FFFF000 解出来 start=0 end=2046,
				 * 执行器 current>=start && current<=end 恒真 = 全天开, 高危输入. */
				rt_kprintf("[JSON] %s.%s rejected: minute field out of range (start=%u end=%u)\r\n",
							tag, g_strategy_time_name[i], (unsigned)disp_start, (unsigned)disp_end);
				continue;
			}
			if (rc == SCHED_TP_ERR_ORDER) {
				rt_kprintf("[JSON] %s.%s rejected: start(%u) > end(%u), cross-midnight must be split into two windows\r\n",
							tag, g_strategy_time_name[i], (unsigned)disp_start, (unsigned)disp_end);
				continue;
			}
		} else {
			/* 老格式(含 tp == 0): 12 bit 分钟 -> 内部 11 bit.
			 * 段级星期用云端那一份 days_mask(apply 时刷到 5 段),
			 * 段级档位=0 = 继承模块级(老格式本来就没有段级档位). */
			disp_start = value & 0xfffU;
			disp_end = (value >> 12) & 0xfffU;
			rc = sched_tp_decode_old(value, &out->start_min[i], &out->end_min[i]);
			if (rc == SCHED_TP_ERR_RANGE) {
				rt_kprintf("[JSON] %s.%s rejected: minute field out of range (start=%u end=%u)\r\n",
							tag, g_strategy_time_name[i], (unsigned)disp_start, (unsigned)disp_end);
				continue;
			}
			if (rc == SCHED_TP_ERR_ORDER) {
				/* 起始 > 结束: 分钟区间恒不匹配, 属于配错.
				 * 明确拒绝 + 不回执, 让用户知道是配置问题(跨午夜请拆成两段:
				 * 22:00-23:59 + 00:00-06:00), 而不是"设置成功但设备不动". */
				rt_kprintf("[JSON] %s.%s rejected: start(%u) > end(%u), cross-midnight must be split into two windows\r\n",
							tag, g_strategy_time_name[i], (unsigned)disp_start, (unsigned)disp_end);
				continue;
			}
			out->gear[i] = 0U;
			out->days[i] = 0U;
		}
		/* value == 0 -> 该段清成零长度窗口(start=end=0), 执行层按空窗口跳过.
		 * 注意: 5 段必须能被单独清除, 所以这里接受 0 而不是拒绝.
		 * 星期掩码保留(不清零): 回执的 days_mask = 5 段按位 AND,
		 * 清掉的话回执会变成 0, 和云端下发的 days_mask 对不上. */
		out->fmt[i] = fmt;
		out->has_window[i] = 1;
		parsed = 1;
	}
	return parsed;
}

/* 把解析结果写进模块(只改本次下发的字段):
 *   - days_mask(若下发) -> 复制到 5 段(老格式语义: 云端只有一份星期, 对所有段统一生效)
 *   - time_param_N(若下发) -> 按它自己的格式改该段:
 *       老格式: start/end 用解出来的值, 星期沿用(上面已刷成云端那份), 段级档位=0(继承模块级)
 *       新格式: start/end/段级星期/段级档位都用值里自带的 */
static void sched_apply_strategy(struct Aliot_data *d, uint8_t mod, const struct Strategy_Params *sp)
{
	uint8_t i;

	if (d == 0 || mod >= SCHED_MOD_COUNT) {
		return;
	}
	if (sp->has_days_mask) {
		for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
			uint32_t w = d->modules[mod].win[i];
			d->modules[mod].win[i] = (w & ~(uint32_t)(SCHED_WIN_DAYS_MASK << SCHED_WIN_DAYS_SHIFT))
					| (((uint32_t)sp->days_mask & SCHED_WIN_DAYS_MASK) << SCHED_WIN_DAYS_SHIFT);
		}
	}
	for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
		uint32_t w;
		uint8_t days;
		uint8_t gear;

		if (!sp->has_window[i]) {
			continue;
		}
		w = d->modules[mod].win[i];
		days = sched_win_days(w);
		gear = 0U;
		if (sp->fmt[i] == SCHED_TP_FMT_NEW) {
			days = sp->days[i];		/* 新格式: 段级星期用它自己的 */
			gear = sp->gear[i];		/* 新格式: 段级档位用它自己的 */
		}
		d->modules[mod].win[i] = sched_win_make(sp->start_min[i], sp->end_min[i], gear, days);
	}
}

/* 策略回执: 字段顺序与格式跟原来完全一致(云端/App 不用改).
 * time_param_N 按外部 12 bit 打包重新拼; days_mask 取 5 段按位 AND
 * (云端那一份对所有段统一生效, 回出去的那份必须对所有段都成立). */
static void report_strategy(const char *tag, const struct Aliot_data *d, uint8_t mod)
{
	char reply_data[256];
	uint32_t packed[SCHED_WINDOW_COUNT];
	uint8_t days_and = SCHED_WIN_DAYS_MASK;
	uint8_t i;

	memset(packed, 0, sizeof(packed));
	for (i = 0; i < SCHED_WINDOW_COUNT; i++) {
		uint32_t w = d->modules[mod].win[i];
		packed[i] = ((uint32_t)sched_win_start(w) & 0xFFFU)
				| (((uint32_t)sched_win_end(w) & 0xFFFU) << 12);
		days_and &= sched_win_days(w);
	}
	memset(reply_data, 0, sizeof(reply_data));
	snprintf(reply_data, sizeof(reply_data),
			 "{\"%s\":{\"days_mask\":%d,\"time_param_1\":%u,\"time_param_2\":%u,\"time_param_3\":%u,\"time_param_4\":%u,\"time_param_5\":%u}}",
			 tag, (int)days_and, packed[0], packed[1], packed[2], packed[3], packed[4]);
	Aliyun_Property_Reported(reply_data);
}

/* 策略解析统一入口: 解析 -> 应用到临时变量 -> 落盘 -> 成功才写回全局并回执
 * 顺序很关键:
 *   - 变更只发生在局部临时变量上, 全局 aliot_data 在落盘期间一个字节都没动,
 *     所以执行器(1 秒轮询)绝对不会看到未持久化的值 -> 不会出现"先按新策略动了
 *     硬件, 落盘失败后又回滚"的时间差.
 *   - 落盘失败时全局没被改过, 不需要回滚, 只需要告警 + 不回执(云端超时让用户重试). */
#define HANDLE_STRATEGY(PROP, MOD)                                          \
	do {                                                                      \
		if (cJSON_HasObjectItem(object, PROP)) {                              \
			struct Strategy_Params strategy_parsed;                           \
			struct Aliot_data tmp_data;                                       \
			if (parse_strategy_object(cJSON_GetObjectItem(object, PROP), PROP,\
										  &strategy_parsed)) {                       \
				tmp_data = aliot_data;                                        \
				sched_apply_strategy(&tmp_data, MOD, &strategy_parsed);        \
				rt_kprintf("%s: days=%d w0=%d~%d w1=%d~%d w2=%d~%d w3=%d~%d w4=%d~%d\r\n", PROP, \
							(int)sched_win_days(tmp_data.modules[MOD].win[0]),    \
							(int)sched_win_start(tmp_data.modules[MOD].win[0]),   \
							(int)sched_win_end(tmp_data.modules[MOD].win[0]),     \
							(int)sched_win_start(tmp_data.modules[MOD].win[1]),   \
							(int)sched_win_end(tmp_data.modules[MOD].win[1]),     \
							(int)sched_win_start(tmp_data.modules[MOD].win[2]),   \
							(int)sched_win_end(tmp_data.modules[MOD].win[2]),     \
							(int)sched_win_start(tmp_data.modules[MOD].win[3]),   \
							(int)sched_win_end(tmp_data.modules[MOD].win[3]),     \
							(int)sched_win_start(tmp_data.modules[MOD].win[4]),   \
							(int)sched_win_end(tmp_data.modules[MOD].win[4]));     \
				if (aliot_data_save_now(&tmp_data) == RT_EOK) {                \
					aliot_data = tmp_data;                                   \
					report_strategy(PROP, &aliot_data, MOD);                  \
				} else {                                                     \
					rt_kprintf("[FLASH] %s persist FAILED, nothing applied\r\n",\
								PROP);                                         \
				}                                                             \
			}                                                                 \
		}                                                                     \
	} while (0)

/* 落盘成功才回执; 失败则全局一个字节都没动(变更只在 candidate 上), 告警且不回执.
 * 失败时云端收不到回执 -> App 超时并重试, 比拿到一个假的"已设置"强.
 * 开关类属性尤其重要: 落盘失败时如果 RAM 已经改了, 设备会按新状态动, 而 Flash
 * 还是旧值, 重启后行为又变回去. 先落盘再写回全局就没有这个窗口. */
static uint8_t persist_then_report(struct Aliot_data *candidate, const char *what, const char *reply)
{
	if (aliot_data_save_now(candidate) == RT_EOK) {
		aliot_data = *candidate;
		Aliyun_Property_Reported((char *)reply);
		return 1U;
	}
	rt_kprintf("[FLASH] %s persist FAILED, nothing applied\r\n", what);
	return 0U;
}

struct rt_event json_analysis_event;
/* 物模型解析线程是否已就绪.
 * 蓝牙模块 (User/driver/wh-ble105.c) 会把手机下发的属性设置转发到本模块,
 * 转发前必须确认事件对象已初始化, 否则 rt_event_send 会操作未初始化的对象. */
uint8_t json_analysis_ready = 0;

//#define HELLO_JSON_DATA 		"{\"type\":\"api\",\"api\":\"hello\"}"


void rt_cjson_tools_example1_entry(void *p)
{
	rt_err_t result; 
	rt_uint32_t recved;
	while(1){
		cJSON *json;
		result = rt_event_recv(&json_analysis_event, (EVENT_JSON_ANNLAYSIS|EVENT_JSON_OTA|EVENT_JSON_OTA_DOWNLOAD),						
							  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
							  RT_WAITING_FOREVER, &recved);
		if(result == RT_EOK){//接收到JSON任务
			accepted_flag = 1;
			if(recved == EVENT_JSON_ANNLAYSIS){		//物模型
				json = cJSON_Parse(aliot_mqtt_reception.data);		//分析json数据
				if(json == RT_NULL){
					//非法 JSON 直接丢弃: cJSON 内部有 NULL 保护不会崩, 但原来既没有日志也没有回执, 线上无法定位
					rt_kprintf("[JSON] parse failed, %d bytes dropped\r\n", aliot_mqtt_reception.dataLength);
				}
				else if(cJSON_HasObjectItem(json,"serverSendTime")){			//时间戳获取
					cJSON *object = cJSON_GetObjectItem(json, "serverSendTime");
					if(cJSON_IsString(object) && object->valuestring != RT_NULL){
						aliot_data.serverSendTime = atoll(object->valuestring);
					}else if(cJSON_IsNumber(object)){
						aliot_data.serverSendTime = (long long)object->valuedouble;
					}else{
						rt_kprintf("[JSON] serverSendTime ignored: unexpected type\r\n");
					}
//					rt_kprintf("serverSendTime: %lld\r\n",aliot_data.serverSendTime);
					timestampToDateTime(aliot_data.serverSendTime);
				}
				if(json != RT_NULL && cJSON_HasObjectItem(json,"params")){					//属性值设置
					char reply_data[400] = {'\0'};
					rt_kprintf("params: -------------------\r\n");
					cJSON *object = cJSON_GetObjectItem(json, "params");
					/* ★ 2026-11: 设备配置下发(先于业务属性处理, 这样同一条报文里
					 *   "先改冲洗时间再生效"的顺序是确定的).
					 *   DeviceConfig 既可以是对象(云端结构体/蓝牙裸 JSON),
					 *   也可以是字符串(云端把一个 string 属性当 JSON 文本用).
					 *   解析/校验/落盘/回执全在 dev_cfg_store.c, 这里只转发。 */
					if(cJSON_HasObjectItem(object,"DeviceConfig")){
						dev_cfg_handle_property(cJSON_GetObjectItem(object, "DeviceConfig"), 0U);
					}
if(cJSON_HasObjectItem(object,"Germicidal_lamp")){					//杀菌灯总开关
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_on(&tmp_data, SCHED_MOD_GERMICIDAL, cJSON_GetObjectItem(object, "Germicidal_lamp")->valueint);
						rt_kprintf("Germicidal_lamp = %d\r\n", sched_mod_on(&tmp_data, SCHED_MOD_GERMICIDAL));
						persist_then_report(&tmp_data, "Germicidal_lamp",
							sched_mod_on(&tmp_data, SCHED_MOD_GERMICIDAL) ? "{\"Germicidal_lamp\":1}" : "{\"Germicidal_lamp\":0}");
					}
if(cJSON_HasObjectItem(object,"aging_pump")){						//困水仓总闸(1=启用困水仓流程)
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						tmp_data.aging_pump = (uint8_t)((cJSON_GetObjectItem(object,"aging_pump")->valueint != 0) ? 1U : 0U);
						rt_kprintf("aging_pump = %d\r\n", tmp_data.aging_pump);
						persist_then_report(&tmp_data, "aging_pump",
							(tmp_data.aging_pump != 0U) ? "{\"aging_pump\":1}" : "{\"aging_pump\":0}");
					}
if(cJSON_HasObjectItem(object,"smart_force")){						//智能强排换水
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						tmp_data.smart_force = (uint8_t)((cJSON_GetObjectItem(object,"smart_force")->valueint != 0) ? 1U : 0U);
						rt_kprintf("smart_force = %d\r\n", tmp_data.smart_force);
						persist_then_report(&tmp_data, "smart_force",
							(tmp_data.smart_force != 0U) ? "{\"smart_force\":1}" : "{\"smart_force\":0}");
					}if (cJSON_HasObjectItem(object, "Feed")){							//喂食器总开关
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_on(&tmp_data, SCHED_MOD_FEED, cJSON_GetObjectItem(object, "Feed")->valueint);
						rt_kprintf("Feed = %d\r\n", sched_mod_on(&tmp_data, SCHED_MOD_FEED));
						persist_then_report(&tmp_data, "Feed",
							sched_mod_on(&tmp_data, SCHED_MOD_FEED) ? "{\"Feed\":1}" : "{\"Feed\":0}");
					}
if(cJSON_HasObjectItem(object,"Temp5")){					//Temp5总开关
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_on(&tmp_data, SCHED_MOD_TEMP5, cJSON_GetObjectItem(object, "Temp5")->valueint);
						rt_kprintf("Temp5 = %d\r\n", sched_mod_on(&tmp_data, SCHED_MOD_TEMP5));
						persist_then_report(&tmp_data, "Temp5",
							sched_mod_on(&tmp_data, SCHED_MOD_TEMP5) ? "{\"Temp5\":1}" : "{\"Temp5\":0}");
					}
if(cJSON_HasObjectItem(object,"Temp6")){					//Temp6总开关
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_on(&tmp_data, SCHED_MOD_TEMP6, cJSON_GetObjectItem(object, "Temp6")->valueint);
						rt_kprintf("Temp6 = %d\r\n", sched_mod_on(&tmp_data, SCHED_MOD_TEMP6));
						persist_then_report(&tmp_data, "Temp6",
							sched_mod_on(&tmp_data, SCHED_MOD_TEMP6) ? "{\"Temp6\":1}" : "{\"Temp6\":0}");
					}
					if(cJSON_HasObjectItem(object,"WorkMode")){							//工作模式
						aliot_data.WorkMode = cJSON_GetObjectItem(object, "WorkMode")->valueint;
						rt_kprintf("WorkMode = %d\r\n",aliot_data.WorkMode);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"WorkMode\":%d}",aliot_data.WorkMode);
						Aliyun_Property_Reported(reply_data);		
					}
					if(cJSON_HasObjectItem(object,"FishType")){							//鱼种
						aliot_data.FishType = cJSON_GetObjectItem(object, "FishType")->valueint;
						rt_kprintf("FishType = %d\r\n",aliot_data.FishType);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"FishType\":%d}",aliot_data.FishType);
						Aliyun_Property_Reported(reply_data);		
					}
					if(cJSON_HasObjectItem(object,"TargetPH")){							//目标PH值
						aliot_data.TargetPH = cJSON_GetObjectItem(object, "TargetPH")->valuedouble;
						/* ⚠ rt_kprintf **不支持 %f**(RT-Thread 的 rt_vsnprintf 只有整数分支,
						 *   遇到 'f' 走 default: 原样打印 "%f" 且不消费参数).
						 *   浮点先用 snprintf 转成字符串再打. */
						{
							char ph_text[24];
							snprintf(ph_text, sizeof(ph_text), "TargetPH = %.2f", aliot_data.TargetPH);
							rt_kprintf("%s\r\n", ph_text);
						}
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"TargetPH\":%f}",aliot_data.TargetPH);
						Aliyun_Property_Reported(reply_data);		
					}
					/* V4 物模型回执原则: 固件里存在执行者, 才允许解析并回执.
					 * V4 工程里只有 Feed.c 有喂食执行代码(其他 APP 的 .c 未参与编译);
					 * Temp7 / LED1 / LED2 在 V4 根本没有执行者, 所以不解析、不落库、不回执.
					 * 云端继续下发会超时 —— 这是正确的失败, 比回"已设置"但没有灯会动诚实. */
					HANDLE_STRATEGY("GermicidallampStrategy", SCHED_MOD_GERMICIDAL);
					HANDLE_STRATEGY("Temp5Strategy", SCHED_MOD_TEMP5);
					HANDLE_STRATEGY("Temp6Strategy", SCHED_MOD_TEMP6);
					HANDLE_STRATEGY("FeedStrategy", SCHED_MOD_FEED);
					if(cJSON_HasObjectItem(object,"One_Change_Water_Time")){			//单次换水时间
						uint32_t new_value = 0U;
						if(get_bounded_seconds(cJSON_GetObjectItem(object, "One_Change_Water_Time"),
									CHANGE_WATER_TIME_MAX_SEC, "One_Change_Water_Time", &new_value)){
							aliot_data.Change_Water.One_Change_Water_Time = new_value;
							rt_kprintf("One_Change_Water_Time = %d\r\n",aliot_data.Change_Water.One_Change_Water_Time);
							memset(reply_data,0,sizeof(reply_data));
							snprintf(reply_data,sizeof(reply_data),"{\"One_Change_Water_Time\":%d}"
																	,aliot_data.Change_Water.One_Change_Water_Time);
							Aliyun_Property_Reported(reply_data);
						}
						/* 非法值: 保留旧值(get_bounded_seconds 已打印告警), 不回执, 不制造假成功 */
					}
					if(cJSON_HasObjectItem(object,"ChangeWater")){						//换水总开关
						aliot_data.Change_Water.ChangeWater = cJSON_GetObjectItem(object, "ChangeWater")->valueint;
						rt_kprintf("ChangeWater = %d\r\n",aliot_data.Change_Water.ChangeWater);
						if(aliot_data.Change_Water.ChangeWater){
							Aliyun_Property_Reported("{\"ChangeWater\":1}");
						}else{
							Aliyun_Property_Reported("{\"ChangeWater\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"RinsePump")){						//反冲总开关
						aliot_data.Rinse.RinsePump = cJSON_GetObjectItem(object, "RinsePump")->valueint;
						rt_kprintf("RinsePump = %d\r\n",aliot_data.Rinse.RinsePump);
						if(aliot_data.Rinse.RinsePump){
							Aliyun_Property_Reported("{\"RinsePump\":1}");
						}else{
							Aliyun_Property_Reported("{\"RinsePump\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"Once_Rinse")){					//一次性冲洗(只开冲洗泵)
						aliot_data.Once_Rinse = cJSON_GetObjectItem(object, "Once_Rinse")->valueint;
						rt_kprintf("Once_Rinse = %d\r\n",aliot_data.Once_Rinse);
						Aliyun_Property_Reported("{\"Once_Rinse\":0}");	// 设备立即回 0,告知 App 已收到
					}
					if(cJSON_HasObjectItem(object,"One_Rinse_Time")){					//单次反冲时间
						uint32_t new_value = 0U;
						if(get_bounded_seconds(cJSON_GetObjectItem(object, "One_Rinse_Time"),
									dev_cfg()->rinse_time_max_sec, "One_Rinse_Time", &new_value)){
							aliot_data.Rinse.One_Rinse_Time = new_value;
							rt_kprintf("One_Rinse_Time = %d\r\n",aliot_data.Rinse.One_Rinse_Time);
							memset(reply_data,0,sizeof(reply_data));
							snprintf(reply_data,sizeof(reply_data),"{\"One_Rinse_Time\":%d}"
																	,aliot_data.Rinse.One_Rinse_Time);
							Aliyun_Property_Reported(reply_data);
						}
						/* 非法值: 保留旧值(get_bounded_seconds 已打印告警), 不回执, 不制造假成功 */
					}
					if(cJSON_HasObjectItem(object,"interval_Time")){					//自动反冲洗间隔时间（B/C分支）
						uint32_t new_value = 0U;
						if(get_bounded_seconds(cJSON_GetObjectItem(object, "interval_Time"),
									RINSE_INTERVAL_MAX_SEC, "interval_Time", &new_value)){
							aliot_data.Rinse.interval_Time = new_value;
							rt_kprintf("interval_Time = %d\r\n",aliot_data.Rinse.interval_Time);
							memset(reply_data,0,sizeof(reply_data));
							snprintf(reply_data,sizeof(reply_data),"{\"interval_Time\":%d}"
																	,aliot_data.Rinse.interval_Time);
							Aliyun_Property_Reported(reply_data);
						}
						/* 非法值: 保留旧值(get_bounded_seconds 已打印告警), 不回执, 不制造假成功 */
					}
					if(cJSON_HasObjectItem(object,"Rinse_Time")){						//手动反冲洗运行时间（B/C分支）
						uint32_t new_value = 0U;
						if(get_bounded_seconds(cJSON_GetObjectItem(object, "Rinse_Time"),
									dev_cfg()->rinse_time_max_sec, "Rinse_Time", &new_value)){
							aliot_data.Rinse.Rinse_Time = new_value;
							rt_kprintf("Rinse_Time = %d\r\n",aliot_data.Rinse.Rinse_Time);
							memset(reply_data,0,sizeof(reply_data));
							snprintf(reply_data,sizeof(reply_data),"{\"Rinse_Time\":%d}"
																	,aliot_data.Rinse.Rinse_Time);
							Aliyun_Property_Reported(reply_data);
						}
						/* 非法值: 保留旧值(get_bounded_seconds 已打印告警), 不回执, 不制造假成功 */
					}
					/* Lighting properties removed from V4 product; no state update or success report. */
if(cJSON_HasObjectItem(object,"CirculationPump")){					//循环泵总开关
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_on(&tmp_data, SCHED_MOD_CIRCULATION, cJSON_GetObjectItem(object, "CirculationPump")->valueint);
						rt_kprintf("CirculationPump = %d\r\n", sched_mod_on(&tmp_data, SCHED_MOD_CIRCULATION));
						persist_then_report(&tmp_data, "CirculationPump",
							sched_mod_on(&tmp_data, SCHED_MOD_CIRCULATION) ? "{\"CirculationPump\":1}" : "{\"CirculationPump\":0}");
					}
if(cJSON_HasObjectItem(object,"Pump_gear")){						//循环泵挡位
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_gear(&tmp_data, SCHED_MOD_CIRCULATION, cJSON_GetObjectItem(object, "Pump_gear")->valueint);
						rt_kprintf("Pump_gear = %d\r\n", sched_mod_gear(&tmp_data, SCHED_MOD_CIRCULATION));
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"Pump_gear\":%d}"
													,sched_mod_gear(&tmp_data, SCHED_MOD_CIRCULATION));
						persist_then_report(&tmp_data, "Pump_gear", reply_data);
					}
					HANDLE_STRATEGY("CirculationPumpStrategy", SCHED_MOD_CIRCULATION);
if(cJSON_HasObjectItem(object,"WavePump")){					//造浪泵总开关
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_on(&tmp_data, SCHED_MOD_WAVEPUMP, cJSON_GetObjectItem(object, "WavePump")->valueint);
						rt_kprintf("WavePump = %d\r\n", sched_mod_on(&tmp_data, SCHED_MOD_WAVEPUMP));
						persist_then_report(&tmp_data, "WavePump",
							sched_mod_on(&tmp_data, SCHED_MOD_WAVEPUMP) ? "{\"WavePump\":1}" : "{\"WavePump\":0}");
					}
if(cJSON_HasObjectItem(object,"wave_gear")){						//造浪泵挡位
						struct Aliot_data tmp_data;
						tmp_data = aliot_data;
						sched_mod_set_gear(&tmp_data, SCHED_MOD_WAVEPUMP, cJSON_GetObjectItem(object, "wave_gear")->valueint);
						rt_kprintf("wave_gear = %d\r\n", sched_mod_gear(&tmp_data, SCHED_MOD_WAVEPUMP));
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"wave_gear\":%d}"
													,sched_mod_gear(&tmp_data, SCHED_MOD_WAVEPUMP));
						persist_then_report(&tmp_data, "wave_gear", reply_data);
					}
					HANDLE_STRATEGY("WavePumpStrategy", SCHED_MOD_WAVEPUMP);
					if(cJSON_HasObjectItem(object,"Filter_water")){					//是否根据过滤仓来开始造浪泵档位
						aliot_data.Filter_water = cJSON_GetObjectItem(object, "Filter_water")->valueint;
						rt_kprintf("Filter_water = %d\r\n",aliot_data.Filter_water);
						if(aliot_data.Filter_water){
							Aliyun_Property_Reported("{\"Filter_water\":1}");
						}else{
							Aliyun_Property_Reported("{\"Filter_water\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"Lack_water")){					//是否根据清水仓来开启水泵
						aliot_data.Lack_water = cJSON_GetObjectItem(object, "Lack_water")->valueint;
						rt_kprintf("Lack_water = %d\r\n",aliot_data.Lack_water);
						if(aliot_data.Lack_water){
							Aliyun_Property_Reported("{\"Lack_water\":1}");
						}else{
							Aliyun_Property_Reported("{\"Lack_water\":0}");
						}
					}
					if(cJSON_HasObjectItem(object,"DrainageCmd")){				//排污启动
						aliot_data.DrainageCmd = cJSON_GetObjectItem(object, "DrainageCmd")->valueint;
						rt_kprintf("DrainageCmd = %d\r\n",aliot_data.DrainageCmd);
						memset(reply_data,0,sizeof(reply_data));
						snprintf(reply_data,sizeof(reply_data),"{\"DrainageCmd\":%d}"
																,aliot_data.DrainageCmd);
						Aliyun_Property_Reported(reply_data);
					}
				}
				cJSON_Delete(json);	//释放Cjson的数据
			}
			else if(recved == EVENT_JSON_OTA){						//OTA数据分析
				json = cJSON_Parse(aliot_mqtt_reception.data);		//分析json数据
				if(json == RT_NULL){
					rt_kprintf("[JSON] OTA payload parse failed, %d bytes dropped\r\n", aliot_mqtt_reception.dataLength);
				}
				else if(cJSON_HasObjectItem(json,"data")){
					cJSON *data = cJSON_GetObjectItem(json, "data");
					if(cJSON_HasObjectItem(data,"size")){					//文件大小
						ota_data.size = cJSON_GetObjectItem(data, "size")->valuedouble;
						rt_kprintf("ota_data.size: %ld\r\n",ota_data.size);
					}
if(cJSON_HasObjectItem(data,"version")){				//固件版本
						cJSON *version = cJSON_GetObjectItem(data, "version");
						if(cJSON_IsString(version) && version->valuestring != RT_NULL){
							memset(ota_data.version,0,sizeof(ota_data.version));
							strncpy(ota_data.version,version->valuestring,sizeof(ota_data.version)-1);
							rt_kprintf("ota_data.version: %s\r\n",ota_data.version);
						}
					}
					if(cJSON_HasObjectItem(data,"md5")){					//文件大小
						cJSON *md5 = cJSON_GetObjectItem(data, "md5");
						if(cJSON_IsString(md5) && md5->valuestring != RT_NULL){
							memset(ota_data.md5,0,sizeof(ota_data.md5));
							strncpy(ota_data.md5,md5->valuestring,sizeof(ota_data.md5)-1);
							rt_kprintf("ota_data.md5: %s\r\n",ota_data.md5);
						}
					}
					if(cJSON_HasObjectItem(data,"streamId")){				//通过MQTT协议下载OTA升级包时的唯一标识
						ota_data.streamId = cJSON_GetObjectItem(data, "streamId")->valuedouble;
						rt_kprintf("ota_data.streamId: %ld\r\n",ota_data.streamId);
						ota_flag = 1;
						rt_thread_resume(OTA_APPID);				//启动OTA任务
					}
				}
				cJSON_Delete(json);	//释放Cjson的数据
			}
			else if(recved == EVENT_JSON_OTA_DOWNLOAD){				//OTA下载数据分析
				json = cJSON_Parse(ota_data.json);		//分析json数据
				if(json == RT_NULL){
					rt_kprintf("[JSON] OTA chunk parse failed, chunk dropped\r\n");
				}
				else if(cJSON_HasObjectItem(json,"data")){
					cJSON *data = cJSON_GetObjectItem(json, "data");
					if(cJSON_HasObjectItem(data,"bOffset")){					//当前文件分片对应字节的起始地址，与请求数据中的offset值相同。单位字节。			
						ota_data.bOffset = cJSON_GetObjectItem(data, "bOffset")->valueint;
						rt_kprintf("ota_data.bOffset: %ld\r\n",ota_data.bOffset);
					}
					if(cJSON_HasObjectItem(data,"bSize")){						//当前文件分片的大小，单位字节
						ota_data.bSize = cJSON_GetObjectItem(data, "bSize")->valueint;
						rt_kprintf("ota_data.bSize: %ld\r\n",ota_data.bSize);
					}
					if(cJSON_HasObjectItem(data,"fileLength")){					//文件的总大小，单位字节。
						ota_data.fileLength = cJSON_GetObjectItem(data, "fileLength")->valueint;
						rt_kprintf("ota_data.fileLength: %ld\r\n",ota_data.fileLength);
						rt_event_send(&ota_download_event,EVENT_OTA_DOWNLOAD);	
					}
				}
				cJSON_Delete(json);	//释放Cjson的数据
			}
		}
		rt_thread_mdelay(100);
	}
}

//  create thread
int rt_cjson_tools_example1_init(void)
{
    rt_thread_t thread = RT_NULL;
	rt_err_t result; 
	
	/* 初始化事件对象 */
    result = rt_event_init(&json_analysis_event, "json_analysis_event", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
    {
        rt_kprintf("init json_analysis_event failed.\n");
        return -1;
    }
    json_analysis_ready = 1;
    thread = rt_thread_create(
							"cjson_t_e1",
							rt_cjson_tools_example1_entry,
							RT_NULL,
							RT_CJSON_TOOLS_EXAMPLE_STACK_SZIE,
							RT_CJSON_TOOLS_EXAMPLE_PRIORITY,
							10);
    if (thread == RT_NULL)
    {
        LOG_E("Failed to create an example");
        return -RT_ERROR;
    }
    if (rt_thread_startup(thread) != RT_EOK)
    {
        LOG_E("Unable to start sample thread");
        return -RT_ERROR;
    }
    return RT_EOK;
}
INIT_APP_EXPORT(rt_cjson_tools_example1_init);
