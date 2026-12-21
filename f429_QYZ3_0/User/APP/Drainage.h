#ifndef __DRAINAGE_H
#define __DRAINAGE_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

#define DRAINAGE_APP_PRIORITY      25
#define DRAINAGE_APP_STACK_SIZE    2048
#define DRAINAGE_APP_TIMESLICE     10

typedef enum {
    DRAINAGE_IDLE = 0,
    DRAINAGE_WAIT_CONFIRM,
    DRAINAGE_RUNNING,
} DrainageState_t;

DrainageState_t get_drainage_state(void);

#ifdef __cplusplus
}
#endif

#endif /* __DRAINAGE_H */