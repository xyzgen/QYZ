#ifndef __WH_BLE105_H
#define __WH_BLE105_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

extern UART_HandleTypeDef *HW_BLE_uart;
extern uint8_t HW_BLE105_buff[2048];
extern rt_mq_t WH_BLE_DATA_MQ;
extern char MAC_DATA[20];
#define WH_BLE_PRIORITY      15
#define WH_BLE_STACK_SIZE    4096
#define WH_BLE_TIMESLICE     10

#define EVENT_WH_BLE_ACK	 (1 << 0)

void wh_ble_setup(void);

#ifdef __cplusplus
}
#endif

#endif /* __WH_BLE105_H */

