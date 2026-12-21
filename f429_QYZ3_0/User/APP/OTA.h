#ifndef __OTA_H
#define __OTA_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"
#include "sys_config.h"   /* SYS_TYPE_* 版本宏的唯一权威来源 */
#define OTA_PRIORITY      23
#define OTA_STACK_SIZE    4096
#define OTA_TIMESLICE     10

/* ========================================================================== */
/*          根据 SYS_TYPE_* 三选一自动切换固件版本号                            */
/* ========================================================================== */
/*  版本号命名规则：主版本.次版本.修订版本                                       */
/*    6.1.x  - 淡水有预埋版本 (FRESH_EMBEDDED)                               */
/*    6.2.x  - 淡水无预埋超滤魔方版本 (FRESH_CUBE)                            */
/*    6.3.x  - 海水有预埋版本 (SALTWATER)                                    */
/* ========================================================================== */
#if defined(SYS_TYPE_FRESH_EMBEDDED)
#define CURRENT_VERSIONS    "6.1.24.1"   /* 1. 淡水有预埋版本 */
#elif defined(SYS_TYPE_FRESH_CUBE)
#define CURRENT_VERSIONS    "6.2.24"   /* 2. 淡水无预埋超滤魔方版本 */
#elif defined(SYS_TYPE_SALTWATER)
#define CURRENT_VERSIONS    "6.3.24"   /* 3. 海水有预埋版本 */
#else
#define CURRENT_VERSIONS    "6.1.24"   /* 默认兜底版本 */
    #warning "OTA.h: SYS_TYPE_* 未定义,使用默认固件版本 6.1.10"
#endif

#define EVENT_OTA_DOWNLOAD 				(1 << 0)

extern rt_thread_t OTA_APPID;
extern struct rt_event ota_download_event;
extern uint8_t ota_flag;

uint16_t calculate_crc16_ibm(uint8_t const *buffer, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* __OTA_H */

