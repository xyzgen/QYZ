#ifndef __JSON_ANALYSIS_H
#define __JSON_ANALYSIS_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

#ifndef RT_CJSON_TOOLS_EXAMPLE_STACK_SZIE
#define RT_CJSON_TOOLS_EXAMPLE_STACK_SZIE 4096
#endif
#ifndef RT_CJSON_TOOLS_EXAMPLE_PRIORITY
#define RT_CJSON_TOOLS_EXAMPLE_PRIORITY 15
#endif

extern struct rt_event json_analysis_event;
/* 物模型解析线程就绪标志 (事件对象已初始化) */
extern uint8_t json_analysis_ready;

#define EVENT_JSON_ANNLAYSIS 				(1 << 0)
#define EVENT_JSON_OTA 						(1 << 1)
#define EVENT_JSON_OTA_DOWNLOAD 			(1 << 2)

#ifdef __cplusplus
}
#endif

#endif /* __JSON_ANALYSIS_H */

