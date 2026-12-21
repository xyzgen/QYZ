#include "OTA.h"
#include "main.h"
#include "rtthread.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "esp7s.h"
#include "aiot_mqtt_data.h"
#include "flsh_flash.h"
#include "net_work.h"
#include "aiot_mqtt_data.h"
#include "input_output.h"


rt_thread_t OTA_APPID;
uint8_t ota_flag = 0;

struct rt_event ota_download_event;

	/* CRC 校验模式选择 */
const uint16_t crc_ibm_table[256] = {
    0x0000, 0xc0c1, 0xc181, 0x0140, 0xc301, 0x03c0, 0x0280, 0xc241,
    0xc601, 0x06c0, 0x0780, 0xc741, 0x0500, 0xc5c1, 0xc481, 0x0440,
    0xcc01, 0x0cc0, 0x0d80, 0xcd41, 0x0f00, 0xcfc1, 0xce81, 0x0e40,
    0x0a00, 0xcac1, 0xcb81, 0x0b40, 0xc901, 0x09c0, 0x0880, 0xc841,
    0xd801, 0x18c0, 0x1980, 0xd941, 0x1b00, 0xdbc1, 0xda81, 0x1a40,
    0x1e00, 0xdec1, 0xdf81, 0x1f40, 0xdd01, 0x1dc0, 0x1c80, 0xdc41,
    0x1400, 0xd4c1, 0xd581, 0x1540, 0xd701, 0x17c0, 0x1680, 0xd641,
    0xd201, 0x12c0, 0x1380, 0xd341, 0x1100, 0xd1c1, 0xd081, 0x1040,
    0xf001, 0x30c0, 0x3180, 0xf141, 0x3300, 0xf3c1, 0xf281, 0x3240,
    0x3600, 0xf6c1, 0xf781, 0x3740, 0xf501, 0x35c0, 0x3480, 0xf441,
    0x3c00, 0xfcc1, 0xfd81, 0x3d40, 0xff01, 0x3fc0, 0x3e80, 0xfe41,
    0xfa01, 0x3ac0, 0x3b80, 0xfb41, 0x3900, 0xf9c1, 0xf881, 0x3840,
    0x2800, 0xe8c1, 0xe981, 0x2940, 0xeb01, 0x2bc0, 0x2a80, 0xea41,
    0xee01, 0x2ec0, 0x2f80, 0xef41, 0x2d00, 0xedc1, 0xec81, 0x2c40,
    0xe401, 0x24c0, 0x2580, 0xe541, 0x2700, 0xe7c1, 0xe681, 0x2640,
    0x2200, 0xe2c1, 0xe381, 0x2340, 0xe101, 0x21c0, 0x2080, 0xe041,
    0xa001, 0x60c0, 0x6180, 0xa141, 0x6300, 0xa3c1, 0xa281, 0x6240,
    0x6600, 0xa6c1, 0xa781, 0x6740, 0xa501, 0x65c0, 0x6480, 0xa441,
    0x6c00, 0xacc1, 0xad81, 0x6d40, 0xaf01, 0x6fc0, 0x6e80, 0xae41,
    0xaa01, 0x6ac0, 0x6b80, 0xab41, 0x6900, 0xa9c1, 0xa881, 0x6840,
    0x7800, 0xb8c1, 0xb981, 0x7940, 0xbb01, 0x7bc0, 0x7a80, 0xba41,
    0xbe01, 0x7ec0, 0x7f80, 0xbf41, 0x7d00, 0xbdc1, 0xbc81, 0x7c40,
    0xb401, 0x74c0, 0x7580, 0xb541, 0x7700, 0xb7c1, 0xb681, 0x7640,
    0x7200, 0xb2c1, 0xb381, 0x7340, 0xb101, 0x71c0, 0x7080, 0xb041,
    0x5000, 0x90c1, 0x9181, 0x5140, 0x9301, 0x53c0, 0x5280, 0x9241,
    0x9601, 0x56c0, 0x5780, 0x9741, 0x5500, 0x95c1, 0x9481, 0x5440,
    0x9c01, 0x5cc0, 0x5d80, 0x9d41, 0x5f00, 0x9fc1, 0x9e81, 0x5e40,
    0x5a00, 0x9ac1, 0x9b81, 0x5b40, 0x9901, 0x59c0, 0x5880, 0x9841,
    0x8801, 0x48c0, 0x4980, 0x8941, 0x4b00, 0x8bc1, 0x8a81, 0x4a40,
    0x4e00, 0x8ec1, 0x8f81, 0x4f40, 0x8d01, 0x4dc0, 0x4c80, 0x8c41,
    0x4400, 0x84c1, 0x8581, 0x4540, 0x8701, 0x47c0, 0x4680, 0x8641,
    0x8201, 0x42c0, 0x4380, 0x8341, 0x4100, 0x81c1, 0x8081, 0x4040,
};

uint16_t calculate_crc16_ibm(uint8_t const *buffer, size_t len)
{
    uint16_t crc = 0x0000;
    uint8_t lut;

    while (len--) {
        lut = (crc ^ (*buffer++)) & 0xFF;
        crc = (crc >> 8) ^ crc_ibm_table[lut];
    }
    return crc;
}

/* ================================================================
 * OTA 失败收口 (2026-10-27, 审计发现, 出货前必须解决)
 *
 * 现状的问题:
 *   OTA 一旦失败(下载中断 / CRC 错 / 写 flash 错 / 云端包地址错 / 网络断),
 *   状态机会回到 case 0 重新走一遍 -> 业务任务被**再次挂起** -> 再试 -> 无限循环;
 *   而全工程**没有一处 rt_thread_resume 业务任务**, 唯一的恢复路径是
 *   case 3 的 HAL_NVIC_SystemReset().
 *   => 云端下发一个升不上去的版本, 设备就变成砖:
 *      - 10 个业务任务全程挂起 -> 定时策略 / 换水反冲 / 水位保护 / 泵全停,
 *        缸里没水了都不会停泵;
 *      - 业务属性上报停 -> App 什么都看不到, 设备"活着但完全静默";
 *      - 只有断电重启能恢复, 重启后云端又会触发 OTA -> 循环。
 *
 * 收口(唯一出口 ota_abort()):
 *   超时(OTA_TIMEOUT_SEC) 或 连续失败超限(OTA_MAX_FAIL)
 *   -> 恢复业务任务 + 复位标志 + 上报"升级失败"(-1) + 放弃本次 OTA。
 *
 * ★ OTA 期间这些任务会被挂起(挂起与恢复必须用同一张表, 否则会漏恢复):
 *     Sensor_APP / Waterlevel_APP / ChangeWater_APP / RinsePump_APP
 *     PUMP / PUMP_APP / Germicidal_APP / Temp5_APP / Temp6_APP / Temp7_APP
 *   以下**不能**挂起:
 *     Aliot_APP (MQTT publish 主线程, OTA download request 走它)
 *     NET_WORK  (网络连接管理, OTA 收不到 reply)
 *     Local_Save_APP (flash 写, 不然写 OTA 数据会冲突)
 *     AI_WB2/ESP/WH_BLE (底层驱动, 不能停)
 * ================================================================ */
#define OTA_SUSPEND_MAX        12
#define OTA_TIMEOUT_SEC        600     /* 单次 OTA 最长 10 分钟 */
#define OTA_MAX_FAIL           3       /* 连续失败 3 次就放弃 */
#define OTA_BLOCK_STALL_MAX    3       /* 连续 3 块无进展就放弃本轮 */

/* OTA 期间被挂起的业务任务 */
static const char *const ota_business_task_names[] = {
	"Sensor_APP",
	"Waterlevel_APP",
	"ChangeWater_APP",
	"RinsePump_APP",
	"PUMP",
	"PUMP_APP",
	"Germicidal_APP",
	"Temp5_APP", "Temp6_APP", "Temp7_APP",
	NULL
};

/* 真正挂成功的线程.
 * ★ rt_thread_suspend() 只对 RT_THREAD_READY 状态的线程生效: 线程正在 delay 时
 *   它返回 -RT_ERROR 且**根本没挂上**。不看返回值就恢复, 会漏掉这类线程。 */
static rt_thread_t ota_suspended_threads[OTA_SUSPEND_MAX];
static uint8_t      ota_suspended_count = 0;

/* 本次 OTA 的状态 */
static volatile uint8_t ota_active = 0;      /* 1 = 本次 OTA 已开始(业务任务挂起过) */
static rt_tick_t         ota_begin_tick = 0;  /* 本次 OTA 的起始时刻 */
static uint8_t           ota_fail_count = 0;  /* 连续失败次数 */

/* 挂起业务任务 */
static void ota_suspend_business_tasks(void)
{
	rt_thread_t t;
	int i;

	if (ota_suspended_count > 0U) {
		return;                     /* 已经挂过, 不要重复挂 */
	}
	for (i = 0; ota_business_task_names[i] != NULL; i++) {
		t = rt_thread_find((char *)ota_business_task_names[i]);
		if (t == RT_NULL) {
			continue;
		}
		if (ota_suspended_count >= OTA_SUSPEND_MAX) {
			/* ★ 表满了还挂 = 挂上了却没槽位恢复 = 永久挂起 -> 一样是变砖.
			 *   所以宁可**不挂**(这个任务继续跑), 也不能挂完不恢复. */
			rt_kprintf("[OTA] suspend %s SKIPPED(table full)\r\n", ota_business_task_names[i]);
			continue;
		}
		if (rt_thread_suspend(t) == RT_EOK) {
			ota_suspended_threads[ota_suspended_count++] = t;
			rt_kprintf("[OTA] suspended %s\r\n", ota_business_task_names[i]);
		} else {
			rt_kprintf("[OTA] suspend %s FAILED(not READY)\r\n", ota_business_task_names[i]);
		}
	}
}

/* 恢复业务任务 —— 设备不砖的最后一道防线, 每条放弃路径都必须调用 */
static void ota_resume_business_tasks(void)
{
	uint8_t i;

	for (i = 0; i < ota_suspended_count; i++) {
		if (ota_suspended_threads[i] != RT_NULL) {
			rt_thread_resume(ota_suspended_threads[i]);
			rt_kprintf("[OTA] resumed %s\r\n", ota_suspended_threads[i]->name);
			ota_suspended_threads[i] = RT_NULL;
		}
	}
	ota_suspended_count = 0;
}

/* 本次 OTA 是否已经超时 */
static uint8_t ota_timed_out(void)
{
	if (ota_active == 0U) {
		return 0U;
	}
	if ((rt_tick_t)(rt_tick_get() - ota_begin_tick) >=
		(rt_tick_t)(OTA_TIMEOUT_SEC * RT_TICK_PER_SECOND)) {
		return 1U;
	}
	return 0U;
}

/* 放弃本次 OTA —— 所有失败路径的唯一出口.
 *   注意: 这里必须**先恢复业务任务**, 否则设备就是砖。 */
static void ota_abort(uint8_t *state, const char *why)
{
	rt_kprintf("\r\n[OTA] ABORT: %s (fail=%u)\r\n", why, (unsigned)ota_fail_count);

	ota_resume_business_tasks();       /* ★ 先把业务任务放回来 */
	g_ota_in_progress = 0;
	ota_flag = 0;
	ota_active = 0;
	ota_fail_count = 0;
	ota_begin_tick = 0;

	/* 上报"升级失败": Aliyun_Progress_Reported 的取值范围里 -1 就是升级失败.
	 *   再补报一次当前版本, 让云端知道设备仍跑在老版本上。 */
	Aliyun_Progress_Reported(-1);
	Aliyun_version_Reported(CURRENT_VERSIONS);

	*state = 100;                     /* 挂起 OTA 任务, 等下一次云端下发 */
}
/* 2026-11-06: 分片边界校验。
 * bSize 直接取自云端 JSON(json_analysis.c), 之前没有上限:
 *   - data[bSize+1] 会越界读(数组只有 512)
 *   - STMFLASH_Read(..., Test_buff, bSize) 与 memcmp 会写坏 Test_buff[512]
 *   - fileLength==0 时进度计算除零(ARM 不异常, 但结果是错的)
 * 协议上单包最多 256 字节, CRC 占 data[bSize]/data[bSize+1]。 */
static int ota_chunk_valid(void)
{
    if((ota_data.bSize <= 0) || (ota_data.bSize > 256))
    {
        return 0;
    }
    if(ota_data.fileLength <= 0)
    {
        return 0;
    }
    return 1;
}
	void OTA_entry(void *parameter){
	
	uint8_t OTA_Status = 0;
	uint8_t step = 0;
	uint8_t step_old = 0;
	uint32_t Current_download_Cont = 0;
	rt_err_t result;
	uint8_t Test_buff[512];				//测试缓冲区

uint8_t OTA_ERR = 0;
	/* 上次上报的进度 step (1~100),用于避免每次 block 都上报 */
	static uint8_t last_reported_step = 0;
	rt_thread_suspend(OTA_APPID);	          		//挂起 OTA 任务
	rt_schedule();
	while(1){
		/* ★ OTA 总超时收口: 每一轮都查.
		 *   case 1 里"网络没连上"是 mdelay(1000) 后原地不动, 没有别的出口;
		 *   不查总超时, 云端一个升不上去的包就能让业务任务永久挂起 -> 设备变砖. */
		if (ota_timed_out()) {
			ota_abort(&OTA_Status, "timeout");
			continue;
		}
		switch(OTA_Status){
			case 0:{			//检查版本
				/* ★ 必须用 strcmp 精确比较, **不能用 strstr**:
				 *   strstr 是子串匹配 —— 云端出 "6.4.2" 时, 它是 "6.4.20" 的子串 ->
				 *   设备会误判"已经是这个版本" -> 静默跳过 OTA 升级(设备永远升不上).
				 *   ota_data.version 由 json_analysis.c 用 memset + strncpy(size-1) 填,
				 *   保证 NUL 结尾, 可安全用 strcmp. */
				if(ota_data.version[0] == '\0'){
					/* 云端 OTA 信息里没有版本号. strstr 的旧行为会把它当成"版本一致"静默跳过;
					 * 这里也不能继续往下走: 下面的 case 1 会先挂起全部业务任务, 若 size/fileLength
					 * 也是 0, case 1 里的 if 一次都不成立 -> 状态机永远停在 case 1 -> 整机卡死.
					 * 所以直接放弃本次升级并复位 ota_flag. */
					rt_kprintf("\r\nOTA info missing version, abort upgrade\r\n");
					ota_flag = 0;
					OTA_Status = 100;
					break;
				}
				if(strcmp(CURRENT_VERSIONS, ota_data.version) == 0){		//判断云端下发的版本是否与当前版本相同
					rt_kprintf("\r\nversion already current\r\n");
					Aliyun_Progress_Reported(100);				//上报进度 100
					Aliyun_version_Reported(CURRENT_VERSIONS);	//上传当前版本
					OTA_Status = 100;
					ota_flag = 0;
					ota_active = 0;		/* 同版本 = 没在 OTA, 清掉残留状态 */
					ota_fail_count = 0;
				}else{		//版本不同 OTA 升级
					if (ota_active == 0U) {
						/* 第一次进入 OTA: 记录起始时刻 + 挂起业务任务 */
						rt_kprintf("\r\nrequesting OTA package\r\n");
						ota_begin_tick = rt_tick_get();
						ota_fail_count = 0;
						ota_active = 1;
						g_ota_in_progress = 1;
						ota_suspend_business_tasks();
					} else {
						/* ★ 失败后重试: 计数. 超过上限就放弃并**恢复业务任务**,
						 *   否则云端一个升不上去的包就能把设备变成砖。 */
						ota_fail_count++;
						rt_kprintf("\r\n[OTA] retry %u/%u\r\n",
								   (unsigned)ota_fail_count, (unsigned)OTA_MAX_FAIL);
						if (ota_fail_count >= OTA_MAX_FAIL) {
							ota_abort(&OTA_Status, "too many failures");
							break;
						}
					}
					rt_thread_mdelay(50);
					OTA_Status = 1;
					SystemLED_State(5);
				}
			}break;
			case 1:{			//擦除 APP2 升级区
				uint16_t crc16;
				if(connect_status == 0){		//判断 wifi 是否连接
					rt_thread_mdelay(1000);
				}else{
					if(ota_data.size > 256){		//文件长度大于 256
						Current_download_Cont = 0;
						OTA_ERR = 0;
						STMFLASH_Clear_APP2();
						rt_thread_mdelay(100);
						Aliyun_OTA_Download_Reported(ota_data.streamId,256,Current_download_Cont);		//请求下载数据包
						result = rt_event_recv(&ota_download_event, (EVENT_OTA_DOWNLOAD),	//等待下载数据
												  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
												  2000, NULL);
						if(result == RT_EOK){
							if(!ota_chunk_valid()){
								rt_kprintf("\r\n[OTA] invalid chunk bSize=%d fileLength=%d, abort\r\n",
									ota_data.bSize, ota_data.fileLength);
								OTA_ERR = 1;
								break;
							}
							crc16 = ota_data.data[ota_data.bSize + 1] <<8 | ota_data.data[ota_data.bSize];		//计算
							if(calculate_crc16_ibm(ota_data.data,ota_data.bSize) == crc16){
							rt_kprintf("\r\nverify OK, writing flash");
							STMFLASH_Write(APP_OTA_START_ADDR + Current_download_Cont,ota_data.data,ota_data.bSize);	//写入 FLASH
							STMFLASH_Read(APP_OTA_START_ADDR + Current_download_Cont,Test_buff,ota_data.bSize);			//从 FLASH 读出数据
								if(memcmp(ota_data.data,Test_buff,ota_data.bSize) != 0){				//比较 Flash 写入是否正确
									rt_kprintf("flash write error");
									OTA_ERR = 1;
								}else{
									Current_download_Cont = 256;
								}
							}else{
							rt_kprintf("\r\nverify FAIL, flash not written");
								OTA_ERR = 1;
							}
						}
						if(OTA_ERR == 1){
							OTA_Status = 0;
						}else{
							OTA_Status = 2;
						}
					}else{
						/* ★ 云端给的固件大小非法(0 或 <=256): 本协议按 256 字节块下载,
						 *   这种包根本下不下来. 原来这里什么都不做 -> 状态机永远停在 case 1
						 *   -> 业务任务永久挂起 -> 设备变砖. */
						rt_kprintf("\r\nOTA size invalid(%ld)\r\n", ota_data.size);
						OTA_ERR = 1;
						OTA_Status = 0;
					}
				}
			}break;
			case 2:{			//循环获取升级包
				uint16_t crc16;
				uint8_t current_step;
				uint8_t stall = 0;			/* ★ 连续无进展次数 */
				uint32_t cont_before = 0;		/* ★ 本轮下载前的进度, 用来判断有没有进展 */
					rt_kprintf("\r\nrequesting OTA package\r\n");
				last_reported_step = 0;  /* 进入 case2 重置进度上报计数器 */
				while(1){
					/* ★ 内层是 while(1), 外层的超时检查根本轮不到 -> 这里也要查 */
					if (ota_timed_out()) {
						OTA_ERR = 1;
						break;
					}
					if(connect_status == 0){		//判断 wifi 是否连接
						rt_thread_mdelay(1000);
						continue;
					}
					cont_before = Current_download_Cont;
					if((ota_data.fileLength - Current_download_Cont) > 256){		//剩余长度大于 256
						Aliyun_OTA_Download_Reported(ota_data.streamId,256,Current_download_Cont);		//请求下载数据包
						result = rt_event_recv(&ota_download_event, (EVENT_OTA_DOWNLOAD),	//等待下载数据
												  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
											  2000, NULL);
						if(result == RT_EOK){
							if(!ota_chunk_valid()){
								rt_kprintf("\r\n[OTA] invalid chunk bSize=%d fileLength=%d, abort\r\n",
									ota_data.bSize, ota_data.fileLength);
								OTA_ERR = 1;
								break;
							}
							crc16 = ota_data.data[ota_data.bSize + 1] <<8 | ota_data.data[ota_data.bSize];		//计算
							if(calculate_crc16_ibm(ota_data.data,ota_data.bSize) == crc16){
							rt_kprintf("\r\nverify OK, writing flash");
							if(Current_download_Cont == ota_data.bOffset){			//判断是否为应读取的偏移地址
								STMFLASH_Write(APP_OTA_START_ADDR + Current_download_Cont,ota_data.data,ota_data.bSize);	//写入 FLASH
								STMFLASH_Read(APP_OTA_START_ADDR + Current_download_Cont,Test_buff,ota_data.bSize);			//从 FLASH 读出数据
									if(memcmp(ota_data.data,Test_buff,ota_data.bSize) != 0){				//比较 Flash 写入是否正确
										rt_kprintf("flash write error");
										OTA_ERR = 1;
										break;
									}else{
										Current_download_Cont += ota_data.bSize;
										/* 上报下载进度给阿里云 (1~100),每 10% 报一次 */
										current_step = (uint8_t)((Current_download_Cont * 100) / ota_data.fileLength);
										if (current_step >= last_reported_step + 10) {
											Aliyun_Progress_Reported(current_step);
											last_reported_step = current_step;
										}
									}
								}
							}else{
							rt_kprintf("\r\nverify FAIL, flash not written");
							}
						}
					}else if((ota_data.fileLength - Current_download_Cont) != 0){	//剩余长度小于 256
						Aliyun_OTA_Download_Reported(ota_data.streamId,(ota_data.fileLength - Current_download_Cont),Current_download_Cont);		//请求下载数据包
						result = rt_event_recv(&ota_download_event, (EVENT_OTA_DOWNLOAD),	//等待下载数据
												  RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
											  2000, NULL);
						if(result == RT_EOK){
							crc16 = ota_data.data[ota_data.bSize + 1] <<8 | ota_data.data[ota_data.bSize];		//计算
							if(calculate_crc16_ibm(ota_data.data,ota_data.bSize) == crc16){
							rt_kprintf("\r\nverify OK, writing flash");
							if(Current_download_Cont == ota_data.bOffset){			//判断是否为应读取的偏移地址
								STMFLASH_Write(APP_OTA_START_ADDR + Current_download_Cont,ota_data.data,ota_data.bSize);	//写入 FLASH
								STMFLASH_Read(APP_OTA_START_ADDR + Current_download_Cont,Test_buff,ota_data.bSize);			//从 FLASH 读出数据
									if(memcmp(ota_data.data,Test_buff,ota_data.bSize) != 0){				//比较 Flash 写入是否正确
										rt_kprintf("flash write error");
										OTA_ERR = 1;
										break;
									}else{
										Current_download_Cont += ota_data.bSize;
										/* 最后一块:直接报 100% */
										Aliyun_Progress_Reported(100);
										last_reported_step = 100;
									}
								}
							}else{
							rt_kprintf("\r\nverify FAIL, flash not written");
							}
						}
					}else{												//剩余长度为 0
						OTA_Status = 0;
						break;
					}
					/* ★ 本轮没有进展(收不到包 / CRC 错 / offset 不匹配)时, 原来会在这里
					 *   原地死循环(既不涨进度也不退出) -> 卡在 case 2 -> 业务任务永久挂起. */
					if (Current_download_Cont == cont_before) {
						stall++;
						rt_kprintf("\r\n[OTA] no progress %u/%u\r\n",
								   (unsigned)stall, (unsigned)OTA_BLOCK_STALL_MAX);
						if (stall >= OTA_BLOCK_STALL_MAX) {
							OTA_ERR = 1;
							break;
						}
					} else {
						stall = 0;
					}
					rt_thread_mdelay(100);
				}
				if(OTA_ERR == 1){
					OTA_Status = 0;
				}else{
					OTA_Status = 3;
				}
			}break;
			case 3:{		//OTA 升级完成
				user_data.Bootloader_fig = 1;
				save_connect_data(&user_data);
				HAL_NVIC_SystemReset(); 
				OTA_Status = 100;
			}break;
			case 100:{		//OTA 挂起
				rt_thread_suspend(OTA_APPID);	          		//挂起 OTA 任务
				rt_schedule();
			}break;
		}	
	}
}



int OTA_init(void){
	OTA_APPID = RT_NULL;
	rt_err_t result; 
	
	/* 初始化测试打印 */
    result = rt_event_init(&ota_download_event, "ota_download_event", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
    {
        rt_kprintf("init ota_download_event failed.\n");
        return -1;
    }
	OTA_APPID = rt_thread_create("OTA",                  
                           &OTA_entry, RT_NULL,
                           OTA_STACK_SIZE,
                           OTA_PRIORITY,
                           OTA_TIMESLICE);
    if (OTA_APPID != RT_NULL)
        rt_thread_startup(OTA_APPID);

    return RT_EOK;
}

INIT_APP_EXPORT(OTA_init);
