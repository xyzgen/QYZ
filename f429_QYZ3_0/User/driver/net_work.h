#ifndef __NET_WORK_H
#define __NET_WORK_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#define NET_WORK_PRIORITY      15
#define NET_WORK_STACK_SIZE    4096
#define NET_WORK_TIMESLICE     10

extern uint8_t connect_status;				//��������״̬
extern uint8_t accepted_flag;				//���ձ�־

void net_work_request_reconnect(void);
void net_work_request_wifi_scan(void);

#ifdef __cplusplus
}
#endif

#endif /* __NET_WORK_H */

