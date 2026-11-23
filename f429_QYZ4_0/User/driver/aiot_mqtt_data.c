#include "aiot_mqtt_data.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "esp32_s3_link.h"
#include "json_analysis.h"
#include "net_work.h"

/* OTA 标志:1=OTA 进行中,业务 publish 暂停
 * OTA 完系统重启,此值自动失效,无需主动清 */
volatile uint8_t g_ota_in_progress = 0;

/* ★ topic 里的产品键/设备名都是运行时值:
   网关(ESP32-S3)用 BLE 下发的三元组连阿里云, 并把**设备标识**同步过来;
   这里只拼 topic, 不再持有 secret. 第一个 %%s = product_key, 第二个 %%s = device_name */
/* ★ 2026-10-30: 云端 topic 模板**全部搬到网关(ESP32-S3)那边**了.
 *   这里原来有 6 个 topic 模板(property/版本/OTA进度/OTA请求/OTA分片/NTP),
 *   全部用 user_data 里的 product_key/device_name 拼 —— 而 Flash 那份记录
 *   可能是旧的甚至结构体布局不兼容, 实测拼出 214 字符的畸形 topic,
 *   snprintf 静默截断 -> 上报全被丢掉, 云端什么都没有.
 *   现在: STM32 只发内容(kind + payload), 网关拼 topic 和信封后发布.
 */

struct Aliot_mqtt_reception aliot_mqtt_reception;

/* ★ 连接数据(Flash 扇区 2)是否已经从 Flash 读进 RAM。
 *   read_connect_data() 读完置 1。往 User_data 里写东西并落盘的模块
 *   (如 DC 零点标定)必须先检查它 —— 否则会把没读出来的 user_data 写回 Flash,
 *   把 SSID/密码/product key 一起抹掉。 */
volatile uint8_t g_connect_data_ready = 0U;

struct Aliot_data aliot_data;

/* 上次成功落盘的快照.
 * 放在这里(而不是 Local_Save.c)是因为解析线程也要用它:
 * 解析线程同步落盘后必须同步更新快照, 否则 Local_Save 会把同一次变化再写一遍,
 * 白白多消耗一个 Flash 槽位(等于把擦除周期减半). */
static struct Aliot_data aliot_data_saved;

/* 写完读回校验用的缓冲(只在 Flash 互斥量保护下使用) */
static uint8_t s_flash_verify_buf[ALIOT_STORE_MAX_RECORD_SIZE];

/* Flash 写互斥: 解析线程(回执前落盘)与 Local_Save 线程可能同时写 */
static rt_mutex_t s_flash_lock = RT_NULL;



struct User_data user_data;

struct OTA_data ota_data;

rt_mq_t Aliot_DATA_MQ;

void aiot_mqtt_receive(const char *topic, const uint8_t *data, uint16_t data_length)
{
	uint16_t copy_length;

	if (topic == RT_NULL || data == RT_NULL || data_length == 0U) {
		return;
	}
	accepted_flag = 1U;
	strncpy(aliot_mqtt_reception.topic, topic, sizeof(aliot_mqtt_reception.topic) - 1U);
	aliot_mqtt_reception.topic[sizeof(aliot_mqtt_reception.topic) - 1U] = '\0';
	aliot_mqtt_reception.dataLength = data_length;

	if (strstr(topic, "/ota/device/upgrade") || strstr(topic, "/thing/ota/firmware/get_reply")) {
		copy_length = data_length < sizeof(aliot_mqtt_reception.data) - 1U ? data_length : sizeof(aliot_mqtt_reception.data) - 1U;
		memcpy(aliot_mqtt_reception.data, data, copy_length);
		aliot_mqtt_reception.data[copy_length] = '\0';
		rt_event_send(&json_analysis_event, EVENT_JSON_OTA);
		return;
	}
	if (strstr(topic, "/thing/service/property/set") || strstr(topic, "/ext/ntp/")) {
		copy_length = data_length < sizeof(aliot_mqtt_reception.data) - 1U ? data_length : sizeof(aliot_mqtt_reception.data) - 1U;
		memcpy(aliot_mqtt_reception.data, data, copy_length);
		aliot_mqtt_reception.data[copy_length] = '\0';
		rt_event_send(&json_analysis_event, EVENT_JSON_ANNLAYSIS);
		return;
	}
	if (strstr(topic, "/thing/file/download_reply") && data_length >= 2U) {
		uint16_t json_length = ((uint16_t)data[0] << 8) | data[1];
		if ((uint32_t)json_length + 2U > data_length || json_length >= sizeof(ota_data.json)) {
			rt_kprintf("[MQTT] OTA frame rejected\r\n");
			return;
		}
		copy_length = (uint16_t)(data_length - json_length - 2U);
		if (copy_length > sizeof(ota_data.data)) {
			rt_kprintf("[MQTT] OTA payload too large\r\n");
			return;
		}
		memset(ota_data.json, 0, sizeof(ota_data.json));
		memset(ota_data.data, 0, sizeof(ota_data.data));
		memcpy(ota_data.json, &data[2], json_length);
		memcpy(ota_data.data, &data[2U + json_length], copy_length);
		rt_event_send(&json_analysis_event, EVENT_JSON_OTA_DOWNLOAD);
	}
}

// 函数用于解析MQTT消息
uint8_t parseMqttMessage(char* mqttMessage) {

/* 尝试解析 Ai-WB2-07S 格式: +EVENT:MQTT_SUB,<topic>,<len>,<data> */
    char *topic_start = NULL;
    char *len_start = NULL;
    char *data_start = NULL;
    
    if (strstr(mqttMessage, "+EVENT:MQTT_SUB,")) {
/* 格式: +EVENT:MQTT_SUB,<topic>,<len>,<data> */
        topic_start = mqttMessage + strlen("+EVENT:MQTT_SUB,");
/* topic 后面是逗号 */
        char *topic_end = strchr(topic_start, ',');
        if (topic_end) {
            int topic_len = topic_end - topic_start;
            if (topic_len > 0 && topic_len < sizeof(aliot_mqtt_reception.topic)) {
                memcpy(aliot_mqtt_reception.topic, topic_start, topic_len);
                aliot_mqtt_reception.topic[topic_len] = '\0';
                
/* 跳过 topic 后的逗号,找 len */
                len_start = topic_end + 1;
                aliot_mqtt_reception.dataLength = atoi(len_start);
                
/* 找 len 后的逗号,后面是 data */
                char *len_end = strchr(len_start, ',');
                if (len_end) {
                    data_start = len_end + 1;
                }
            }
        }
        
        rt_kprintf("\r\n\r\naliot_mqtt_reception.topic = %s\r\n\r\n", aliot_mqtt_reception.topic);
        
/* 处理 OTA 相关消息 */
        if(strstr(aliot_mqtt_reception.topic,"/ota/device/upgrade") || strstr(aliot_mqtt_reception.topic,"/thing/ota/firmware/get_reply")){
            const char* dataStart = strchr(mqttMessage, '{');
            if (dataStart) {
                strncpy(aliot_mqtt_reception.data, dataStart, aliot_mqtt_reception.dataLength);
                aliot_mqtt_reception.data[aliot_mqtt_reception.dataLength] = '\0';
                rt_kprintf("\r\n\r\n\r\n^^^^^^^^^^^^^^^^^^^^^^^^\r\n\r\n\r\n");
                rt_kprintf("%s\r\n", aliot_mqtt_reception.data);
                rt_kprintf("^^^^^^^^^^^^^^^^^^^^^^^^\r\n\r\n\r\n");
                rt_event_send(&json_analysis_event, EVENT_JSON_OTA);
                return 1;
            }
        }
/* 处理物模型和时间消息 */
        else if(strstr(aliot_mqtt_reception.topic, "/thing/service/property/set") || strstr(aliot_mqtt_reception.topic, "/ext/ntp/")){
            const char* dataStart = strchr(mqttMessage, '{');
            if (dataStart) {
                strncpy(aliot_mqtt_reception.data, dataStart, aliot_mqtt_reception.dataLength);
                aliot_mqtt_reception.data[aliot_mqtt_reception.dataLength] = '\0';
//                rt_kprintf("\r\n\r\n\r\n@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@\r\n\r\n\r\n");
//                rt_kprintf("%s\r\n", aliot_mqtt_reception.data);
//                rt_kprintf("@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@\r\n\r\n\r\n");
                rt_event_send(&json_analysis_event, EVENT_JSON_ANNLAYSIS);
                return 1;
            }
        }
/* 处理 OTA 下载数据 */
        else if(strstr(aliot_mqtt_reception.topic, "/thing/file/download_reply")){
            if (data_start) {
                rt_kprintf("\r\n\r\n\r\n$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$\r\n\r\n\r\n");
                uint16_t json_len = data_start[0] << 8 | data_start[1];
                rt_kprintf("json_len = %d\r\n", json_len);
                rt_kprintf("data = %d\r\n", aliot_mqtt_reception.dataLength - (json_len+2));
                memset(ota_data.json, 0, sizeof(ota_data.json));
                memset(ota_data.data, 0, sizeof(ota_data.data));
                memcpy(ota_data.json, data_start+2, json_len);
                memcpy(ota_data.data, data_start+2+json_len, aliot_mqtt_reception.dataLength - (json_len+2));
                HAL_UART_Transmit(&huart1, (uint8_t *)ota_data.json, json_len, 2000);
                HAL_UART_Transmit(&huart1, "\r\n", 2, 1000);
                rt_kprintf("$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$$\r\n\r\n\r\n");
                rt_event_send(&json_analysis_event, EVENT_JSON_OTA_DOWNLOAD);
                return 1;
            }
        }
        return 0;
    }
    
    rt_kprintf("Invalid MQTT message format.\n");
    return 0;
}

void save_connect_data(struct User_data* user_data){
	STMFLASH_Write(FLASH_SEVE_CONNECT_DATA_ADDR,(uint8_t *)user_data,sizeof(*user_data));
//	STMFLASH_Write(FLASH_SEVE_USER_DATA_ADDR,(uint8_t *)&aliot_data,sizeof(aliot_data));
}

void read_connect_data(struct User_data* user_data){		//只有开机的时侯读用
	STMFLASH_Read(FLASH_SEVE_CONNECT_DATA_ADDR,(uint8_t *)user_data,sizeof(*user_data));
	/* ★ 连接数据已就绪标志: 其它模块(如 DC 零点标定)要往 User_data 里写东西
	 *   并落盘时, 必须先确认这里已经读过 —— 否则会把还没读出来的 user_data
	 *   (SSID/密码/product key 全是 0)写回 Flash, 把配网信息抹掉。 */
	g_connect_data_ready = 1U;
}

/* Flash 记录区读取回调: offset 相对记录区起点 */
static uint8_t aliot_flash_record_read(void *ctx, uint32_t offset, uint8_t *buf, uint32_t len)
{
	uint32_t base = (uint32_t)(uintptr_t)ctx;

	if (base + offset + len > FLASH_SEVE_USER_DATA_END_ADDR) {
		return 0U;
	}
	STMFLASH_Read(base + offset, buf, len);
	return 1U;
}

/* 写一个槽位: 先写 4 字节 CRC, 再写记录本体.
 * 中途掉电会留下"CRC 在 / 本体不完整"的半条记录, 读路径靠 CRC 识别并跳过. */
static void aliot_store_write_slot(uint32_t slot_addr, const struct Aliot_store_header *header,
								   const struct Aliot_data *data, uint32_t record_size)
{
	uint8_t crc_bytes[ALIOT_STORE_SLOT_OVERHEAD];
	uint32_t crc;

	crc = aliot_store_slot_crc(header, (const uint8_t *)data, (uint16_t)record_size);
	crc_bytes[0] = (uint8_t)(crc & 0xFFU);
	crc_bytes[1] = (uint8_t)((crc >> 8) & 0xFFU);
	crc_bytes[2] = (uint8_t)((crc >> 16) & 0xFFU);
	crc_bytes[3] = (uint8_t)((crc >> 24) & 0xFFU);
	STMFLASH_Write(slot_addr, crc_bytes, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD);
	STMFLASH_Write(slot_addr + (uint32_t)ALIOT_STORE_SLOT_OVERHEAD, (uint8_t *)data, record_size);
}

/* 写完把这条记录读回来核对 CRC: "已落盘"必须是可验证的事实, 不能只看写函数的返回值.
   擦除失败/编程失败时 Flash 上可能留半条记录, 回读校验能把它挡下来. */
static uint8_t aliot_store_verify_slot(uint32_t slot_addr, const struct Aliot_store_header *header,
									   const struct Aliot_data *data, uint32_t record_size)
{
	uint8_t crc_bytes[ALIOT_STORE_SLOT_OVERHEAD];
	uint32_t stored_crc;
	uint32_t expect_crc;

	STMFLASH_Read(slot_addr, crc_bytes, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD);
	stored_crc = (uint32_t)crc_bytes[0]
			   | ((uint32_t)crc_bytes[1] << 8)
			   | ((uint32_t)crc_bytes[2] << 16)
			   | ((uint32_t)crc_bytes[3] << 24);
	expect_crc = aliot_store_slot_crc(header, (const uint8_t *)data, (uint16_t)record_size);
	if (stored_crc != expect_crc) {
		return 0U;
	}
	STMFLASH_Read(slot_addr + (uint32_t)ALIOT_STORE_SLOT_OVERHEAD, s_flash_verify_buf, record_size);
	if (aliot_store_slot_crc(header, s_flash_verify_buf, (uint16_t)record_size) != stored_crc) {
		return 0U;
	}
	return 1U;
}

/* 写一条记录.
 * 记录区最前面是版本头(magic + version + sizeof(struct Aliot_data)),
 * 头不匹配(首升级 / 版本变更 / 结构体大小变化)说明里面是旧固件按旧步进写的记录,
 * 按新步进扫出来全是错位的垃圾 -> 整区作废重建, 不允许把错位记录当有效策略用. */
rt_err_t save_aiot_data(struct Aliot_data *data)
{
	rt_err_t result = RT_EOK;
	struct Aliot_store_header header;
	uint32_t record_size = (uint32_t)sizeof(struct Aliot_data);
	uint32_t slot_size = aliot_store_slot_size((uint16_t)record_size);
	uint32_t record_addr;
	uint32_t max_count;
	uint32_t i;
	uint8_t probe[ALIOT_STORE_SLOT_OVERHEAD];

	if (data == RT_NULL) {
		return -RT_ERROR;
	}
	if (s_flash_lock != RT_NULL) {
		rt_mutex_take(s_flash_lock, RT_WAITING_FOREVER);
	}
	STMFLASH_Read(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	if (aliot_store_header_valid(&header, (uint16_t)record_size) == 0U) {
		rt_kprintf("[FLASH] aliot data header mismatch, erasing sector 3 and rebuilding\r\n");
		STMFLASH_EraseSector(FLASH_SEVE_USER_DATA_ADDR);
		aliot_store_make_header(&header, (uint16_t)record_size);
		STMFLASH_Write(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	} else {
		max_count = aliot_store_max_records(FLASH_SEVE_USER_DATA_RECORD_SIZE, (uint16_t)record_size);
		for (i = 0; i < max_count; i++) {
			record_addr = FLASH_SEVE_USER_DATA_RECORD_ADDR + (slot_size * i);
			if (record_addr + slot_size > FLASH_SEVE_USER_DATA_END_ADDR) {
				break;
			}
			STMFLASH_Read(record_addr, probe, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD);
			if (aliot_store_slot_erased(probe, (uint32_t)ALIOT_STORE_SLOT_OVERHEAD) != 0U) {
				aliot_store_write_slot(record_addr, &header, data, record_size);
				if (aliot_store_verify_slot(record_addr, &header, data, record_size) == 0U) {
					rt_kprintf("[FLASH] aliot data write verify FAILED at 0x%08X\r\n", record_addr);
					result = -RT_ERROR;
				}
				aliot_data_saved = *data;
				if (s_flash_lock != RT_NULL) {
					rt_mutex_release(s_flash_lock);
				}
				return result;
			}
		}
		rt_kprintf("[FLASH] aliot data area full, erasing sector 3 and rebuilding\r\n");
		STMFLASH_EraseSector(FLASH_SEVE_USER_DATA_ADDR);
		aliot_store_make_header(&header, (uint16_t)record_size);
		STMFLASH_Write(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	}
	aliot_store_write_slot(FLASH_SEVE_USER_DATA_RECORD_ADDR, &header, data, record_size);
	if (aliot_store_verify_slot(FLASH_SEVE_USER_DATA_RECORD_ADDR, &header, data, record_size) == 0U) {
		rt_kprintf("[FLASH] aliot data write verify FAILED (rebuild)\r\n");
		result = -RT_ERROR;
	}
	aliot_data_saved = *data;
	if (s_flash_lock != RT_NULL) {
		rt_mutex_release(s_flash_lock);
	}
	return result;
}

/* v3 -> v4 升级: 设备配置(dev_cfg_blob)上线后 Aliot_data 从 192 变 448 字节.
 * 照原逻辑这里会"版本对不上 -> 整区作废 -> 走默认值", 用户现场调好的
 * 加热棒/杀菌灯/水泵策略会被一次 OTA 全清掉. 所以先按 v3 的布局读一条老记录
 * 搬过来(CRC 一样校验), 配置 blob 留空(= 出厂默认), 再让上层落成 v4。
 * 返回 1 = 迁移成功. */
static struct Aliot_data_v3 s_aliot_v3_buf;

static uint8_t aliot_store_try_migrate_v3(struct Aliot_data *data)
{
	struct Aliot_store_header old_header;
	uint32_t latest;

	STMFLASH_Read(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&old_header, sizeof(old_header));
	if ((old_header.magic != ALIOT_STORE_MAGIC)
		|| (old_header.version != (uint16_t)ALIOT_STORE_VERSION_V3)
		|| (old_header.record_size != (uint16_t)ALIOT_STORE_RECORD_SIZE_V3)) {
		return 0U;
	}
	latest = aliot_store_find_latest_valid(aliot_flash_record_read,
									(void *)(uintptr_t)FLASH_SEVE_USER_DATA_RECORD_ADDR,
									FLASH_SEVE_USER_DATA_RECORD_SIZE,
									(uint16_t)ALIOT_STORE_RECORD_SIZE_V3, &old_header,
									(uint8_t *)&s_aliot_v3_buf);
	if (latest == ALIOT_STORE_NOT_FOUND) {
		return 0U;
	}
	aliot_store_upgrade_v3_to_v4(&s_aliot_v3_buf, data);
	aliot_data_sanitize(data);
	return 1U;
}

/* 开机读回. 版本头不匹配 => 旧记录步进不同, 整区作废走干净默认值,
 * 绝不把错位垃圾(随机 days_mask / time_param)当成有效策略.
 * 头匹配 => 从最新槽往回找第一条 CRC 通过的记录: 写 Flash 掉电留下的半条记录
 * 会被跳过, 回退到上一条完整记录, 而不是把用户刚设的策略静默吞掉. */
void read_aiot_data(struct Aliot_data *data)
{
	struct Aliot_store_header header;
	uint32_t record_size = (uint32_t)sizeof(struct Aliot_data);
	uint32_t latest;

	if (data == RT_NULL) {
		return;
	}
	STMFLASH_Read(FLASH_SEVE_USER_DATA_ADDR, (uint8_t *)&header, sizeof(header));
	if (aliot_store_header_valid(&header, (uint16_t)record_size) == 0U) {
		if (aliot_store_try_migrate_v3(data) != 0U) {
			rt_kprintf("[FLASH] v3 -> v4 migrated: strategies kept, device config = factory default\r\n");
			/* ★ 故意**不**更新 aliot_data_saved: 让 Local_Save / main() 尽快把
			 *   这份数据写成 v4 记录. 掉电也不会丢(下次开机还能再迁一次). */
			return;
		}
		rt_kprintf("[FLASH] aliot data version/size mismatch (magic=%08X ver=%d size=%d), defaults applied\r\n",
					header.magic, (int)header.version, (int)header.record_size);
		aliot_data_apply_defaults(data);
		aliot_data_saved = *data;
		return;
	}
	latest = aliot_store_find_latest_valid(aliot_flash_record_read,
									(void *)(uintptr_t)FLASH_SEVE_USER_DATA_RECORD_ADDR,
									FLASH_SEVE_USER_DATA_RECORD_SIZE,
									(uint16_t)record_size, &header,
									(uint8_t *)data);
	if (latest == ALIOT_STORE_NOT_FOUND) {
		rt_kprintf("[FLASH] no valid aliot data record, defaults applied\r\n");
		aliot_data_apply_defaults(data);
		aliot_data_saved = *data;
		return;
	}
	aliot_data_sanitize(data);
	aliot_data_saved = *data;
}

/* 与上次落盘的快照比较(跳过开头的 serverSendTime, 它每次下发都会变) */
uint8_t aliot_data_is_changed(void)
{
	/* 比较区间是 [8, size): 跳过开头的 serverSendTime(每次下发都会变).
	 * 不能写成 [0, size-8) —— 那会漏掉末尾字段(Once_Rinse 永远不持久化),
	 * 同时纯时间戳变化又会误判成"有改动", 白白多写一条 Flash 记录. */
	if (memcmp((const uint8_t *)&aliot_data_saved + sizeof(long long),
			   (const uint8_t *)&aliot_data + sizeof(long long),
			   sizeof(struct Aliot_data) - sizeof(long long)) != 0) {
		return 1U;
	}
	return 0U;
}

/* 立即落盘. 解析线程在回执云端之前调用它:
 * 否则会出现"App 收到已设置 -> 落盘失败 -> 重启后策略丢失"的假成功. */
/* 落盘指定的内容. 调用方先在局部临时变量上改好, 落盘成功后再写回全局. */
rt_err_t aliot_data_save_now(struct Aliot_data *data)
{
	if (data == RT_NULL) {
		return -RT_ERROR;
	}
	return save_aiot_data(data);
}

/* ★ 云端上报入队(2026-10-30): 队列里只带 **kind + 内容**, 不再带 topic.
 *   凭据的权威副本在网关(ESP32-S3)那边, topic 与信封都由网关拼 ——
 *   STM32 这份 Flash 里的 pk/dn 可能是旧的甚至结构体布局不兼容,
 *   实测拼出 214 字符的畸形 topic, snprintf 静默截断 -> 上报全被丢掉. */
static rt_err_t mqtt_enqueue_report(uint8_t kind, const char *payload)
{
	uint32_t send_data[4];
	char *payload_P;
	uint16_t payload_size;
	rt_err_t result;

	if (Aliot_DATA_MQ == RT_NULL) {
		return -RT_ERROR;
	}
	if (payload == RT_NULL) {
		payload = "";
	}
	payload_size = (uint16_t)(strlen(payload) + 1U);
	payload_P = rt_malloc(payload_size);
	if (payload_P == RT_NULL) {
		rt_kprintf("[MQTT] payload allocation failed\r\n");
		return -RT_ENOMEM;
	}
	memcpy(payload_P, payload, payload_size);
	send_data[0] = (uint32_t)kind;
	send_data[1] = 0U;
	send_data[2] = (uint32_t)payload_P;
	send_data[3] = (uint32_t)payload_size;
	result = rt_mq_send(Aliot_DATA_MQ, send_data, sizeof(send_data));
	if (result != RT_EOK) {
		rt_free(payload_P);
		rt_kprintf("[MQTT] queue full, report dropped (%d)\r\n", result);
	}
	return result;
}

/* ★ 长文本分块打印(2026-10-30):
 *   控制台缓冲 RT_CONSOLEBUF_SIZE 已经是 512 字节, 但 rt_kprintf 一次只输出这么多,
 *   **超长 JSON 会被静默截断成半截** —— 现场看到的"日志断在半路 / 两行粘连"
 *   就是这个(不是抄日志抄漏的). 这里按块输出, 保证整条报文一个字符不缺.
 *   顺带: 一次只吐 95 个字符, 就算控制台缓冲以后被改回 128 也不会再截断. */
void aiot_print_long(const char *tag, const char *text)
{
	char chunk[96];
	uint16_t index;
	uint16_t length;
	uint16_t offset = 0U;

	if ((tag == RT_NULL) || (text == RT_NULL)) {
		return;
	}
	length = (uint16_t)strlen(text);
	rt_kprintf("%s", tag);
	while (offset < length) {
		uint16_t take = (uint16_t)(((length - offset) > (uint16_t)(sizeof(chunk) - 1U)) ?
								   (uint16_t)(sizeof(chunk) - 1U) : (length - offset));
		for (index = 0U; index < take; index++) {
			chunk[index] = text[offset + index];
		}
		chunk[take] = '\0';
		rt_kprintf("%s", chunk);
		offset = (uint16_t)(offset + take);
	}
	rt_kprintf("\r\n");
}

void Aliyun_Property_Reported(const char *data){
	/* ★ 诊断日志(2026-10-29): 以前没连上云时是**完全静默丢弃**, 现场只看到
	 *   "阿里云什么上报都没有", 根本分不清是"没发出去"还是"云端丢的".
	 *   现在限频打一条: 上报被丢 = STM32 还没收到 ESP32-S3 的 MQTT CONNECTED 事件,
	 *   也就是链路或 MQTT 会话已经断了(去看 [LINK] status 那行). */
	if(connect_status != 1){
		static uint32_t report_drop_count = 0U;
		report_drop_count++;
		if((report_drop_count == 1U) || ((report_drop_count % 10U) == 0U)){
			rt_kprintf("[MQTT] report dropped (%u): not connected (ESP32-S3 link/MQTT down)\r\n",
						(unsigned)report_drop_count);
		}
		return;
	}
	if(connect_status == 1){
		if(data == RT_NULL){
			rt_kprintf("[MQTT] report payload is NULL - dropped\r\n");
			return;
		}
		/* ★ 2026-10-30: 只把 **params 内容**交给网关, topic 和信封由网关拼.
		 *   以前这里用 user_data 的 pk/dn 拼 topic, 而 Flash 那份可能是坏的 ->
		 *   snprintf 静默截断成畸形 topic, 上报全被丢掉(日志里能看到
		 *   "report payload TOO LONG (topic=214 ...)"). */
		aiot_print_long("[MQTT] ", data);
		mqtt_enqueue_report(ESP32_S3_LINK_REPORT_PROPERTY, data);
	}
}

void Aliyun_version_Reported(char *data){
	if(connect_status == 1){
		/* ★ 只给版本号, 信封由网关拼 */
		mqtt_enqueue_report(ESP32_S3_LINK_REPORT_VERSION, data);
	}
}
/***
	OTA鍗囩骇杩涘害銆?
	鍙栧€艰寖鍥达細
	1~100鐨勬暣鏁帮細鍗囩骇杩涘害鐧惧垎姣斻€?
	-1锛氬崌绾уけ璐ャ€?
	-2锛氫笅杞藉け璐ャ€?
	-3锛氭牎楠屽け璐ャ€?
	-4锛氱儳鍐欏け璐ャ€?
**/
void Aliyun_Progress_Reported(int data){
	if(connect_status == 1){
		/* ★ 只给 step, 信封由网关拼 */
		char step[16] = {0};
		snprintf(step,sizeof(step),"%d",data);
		mqtt_enqueue_report(ESP32_S3_LINK_REPORT_OTA_PROGRESS, step);
	}
}

void Aliyun_GET_OTA_DATA(void){
	if(connect_status == 1){
		/* ★ 无载荷, topic/信封全由网关拼 */
		mqtt_enqueue_report(ESP32_S3_LINK_REPORT_OTA_GET, "");
	}
}

void Aliyun_OTA_Download_Reported(long streamId,long size,long offset){
	if(connect_status == 1){
		char file_info[256] = {0};
		/* ★ 只给 fileInfo 内容, 信封由网关拼 */
		snprintf(file_info,sizeof(file_info),
				 "{\"fileInfo\":{\"streamId\":%ld,\"fileId\":1},\"fileBlock\":{\"size\":%ld,\"offset\":%ld}}",
				 streamId,size,offset);
		mqtt_enqueue_report(ESP32_S3_LINK_REPORT_OTA_DOWNLOAD, file_info);
	}
}

void Aliyun_Subscribe_OTA(void){
	/* ★ 2026-10-30: **订阅全部由网关(ESP32-S3)负责**, 这里不再发订阅帧.
	 *   原因: product key / device name 的权威副本在网关那边; STM32 这份
	 *   Flash 记录可能是旧的甚至结构体布局不兼容 —— 实测拼出来的是
	 *   "/sys/" + 一堆空白, 订阅"成功"但永远收不到任何消息.
	 *   网关在 MQTT 连上后自己订阅全部下行 topic(见 gateway_main.c 的
	 *   mqtt_subscribe_downlink), 与本函数无关.
	 *   (这个函数还会被 30 秒一次的自愈路径调用, 所以只打一次, 别刷屏) */
	static uint8_t notified = 0U;
	if (notified == 0U) {
		notified = 1U;
		rt_kprintf("[MQTT] subscribe is handled by the ESP32-S3 gateway\r\n");
	}
}
/* ★ 只订阅、不退订(2026-10-30): 同上, 订阅已由网关负责, 这里不再发订阅帧. */
void Aliyun_Subscribe_Downlink(void){
	/* 周期重订阅的自愈动作也一并交给网关(网关在重连时会自己重新订阅). */
}
void Aliyun_GET_NTP(void){
	if(connect_status == 1){
		rt_thread_mdelay(50);
		/* ★ 无载荷, topic/信封全由网关拼 */
		mqtt_enqueue_report(ESP32_S3_LINK_REPORT_NTP, "");
	}
}
void Aliot_entry(void *parameter){
	rt_err_t result;
	uint32_t data[4];
	char *payload_P;

	while(1){
	result = rt_mq_recv(Aliot_DATA_MQ,data,16,RT_WAITING_FOREVER);			//从接收队列中获取数据
	if(result == RT_EOK){
		/* ★ 队列里只有 kind + 内容(2026-10-30): topic 和信封由网关拼 */
		uint8_t kind = (uint8_t)data[0];
		uint16_t payload_size = (uint16_t)data[3];
		payload_P = (char *)data[2];
		if(payload_size > 0U){
			payload_size--;	/* 去掉结尾的 0 */
		}
		if(esp32_s3_link_report(kind, payload_P, payload_size) != RT_EOK){
			rt_thread_mdelay(100);
			if(esp32_s3_link_report(kind, payload_P, payload_size) != RT_EOK ){
				rt_thread_mdelay(100);
				esp32_s3_link_report(kind, payload_P, payload_size);
			}
		}
		rt_free(payload_P);
	}
	}
}
int Aliot_APP_init(void){
	rt_thread_t Aliot_APPID;

	Aliot_DATA_MQ =  rt_mq_create("Aliot_DATA_MQ",16,20, RT_IPC_FLAG_FIFO);

	if (Aliot_DATA_MQ == RT_NULL){
		rt_kprintf("create Aliot_DATA_MQ failed.\n");
		return -1;
	}

	/* Flash 写互斥: 解析线程(回执前落盘)与 Local_Save 线程可能同时写.
	 * INIT_APP_EXPORT 的初始化都在调度器启动前跑完, 所以这里建好锁,
	 * 后面任何线程体开始执行时锁已经存在. */
	if (s_flash_lock == RT_NULL) {
		s_flash_lock = rt_mutex_create("aliot_flash", RT_IPC_FLAG_PRIO);
		if (s_flash_lock == RT_NULL) {
			rt_kprintf("create aliot_flash mutex failed.\n");
		}
	}

	Aliot_APPID = rt_thread_create("Aliot_APP",
                           &Aliot_entry, RT_NULL,
                           ALIOT_APP_STACK_SIZE,
                           ALIOT_APP_PRIORITY,
                           ALIOT_APP_TIMESLICE);
    if (Aliot_APPID != RT_NULL)
        rt_thread_startup(Aliot_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(Aliot_APP_init);



