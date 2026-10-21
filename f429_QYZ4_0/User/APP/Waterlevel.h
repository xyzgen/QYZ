#ifndef __WATERLEVEL_H
#define __WATERLEVEL_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

#define WATERLEVEL_PRIORITY      26
#define WATERLEVEL_STACK_SIZE    2048
#define WATERLEVEL_TIMESLICE     10
extern uint32_t CGQ1_duration, CGQ2_duration, CGQ3_duration;      // 连续缺水时长（秒）
#ifdef __cplusplus
}
#endif

#endif /* __WATERLEVEL_H */

