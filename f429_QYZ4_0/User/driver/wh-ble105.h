#ifndef __WH_BLE105_H
#define __WH_BLE105_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

/* ==========================================================================
 * WH-BLE105 (安信可 TB 系列蓝牙模块) 驱动 —— QYZ4.0 新板移植
 *
 * 硬件依据 (hardware/new_board.net / hardware/old_board.net):
 *
 *   信号      STM32F429ZGT6        新板位号   旧板位号   说明
 *   --------  ------------------  ----------  ----------  ---------------------------
 *   BL_TX     PB10 (U8-69)  USART3_TX  U7-20      U9-20      STM32 TX -> 模块 UART_RX
 *   BL_RX     PB11 (U8-70)  USART3_RX  U7-19      U9-19      模块 UART_TX -> STM32 RX
 *   BL_WAKE   PB7  (U8-137)             U7-38      U9-38      经 2N3904 反相驱动 nWake
 *   BL_RELOAD PB8  (U8-139)             U7-21      U9-21      经 2N3904 反相驱动 nReload
 *   BL_RESET  PB9  (U8-140)             U7-4       U9-4       经 2N3904 反相驱动 nReset
 *
 *   新旧板引脚定义完全一致, 仅模块位号 U9 -> U7, 因此驱动逻辑可直接移植.
 *   波特率 57600 8N1, 与 Core/Src/usart.c 的 MX_USART3_UART_Init() 保持一致.
 *
 * 控制脚极性 (新旧板一致):
 *   BL_* 经 2N3904 共射反相 (新板 Q16/Q17/Q18, 旧板 Q32/Q33/Q34),
 *   基极接 MCU, 发射极经 1K 接 GND, 集电极接模块脚.
 *   => MCU 输出 HIGH: 三极管导通, 模块脚被拉低
 *   => MCU 输出 LOW : 三极管截止, 模块脚回到模块内部上拉
 *   即: BL_RESET 置高 = 复位模块; 置低 = 释放复位.
 *
 * 新板贴装状态 (必须注意):
 *   U7 (WH-BLE105) = BOM=no / PCB=no, 默认不贴片;
 *   Q16/Q17/Q18 (驱动 BLE 控制脚) 亦为 BOM=no;
 *   而 Q69/Q70/Q71 (BOM=yes) 把 PB9/PB8/PB7 反相送到 ESP32-S3 的 IO6/IO5/IO4.
 *   => 模块缺失时本驱动必须静默降级, 不得影响主流程; 探测失败只重试, 不报错.
 * ========================================================================== */

#define WH_BLE_RX_RING_SIZE   2048U
#define WH_BLE_LINE_MAX       512U
#define WH_BLE_TEXT_MAX       1024U
#define WH_BLE_RX_CHUNK       256U
#define WH_BLE_THREAD_STACK   3072U
#define WH_BLE_THREAD_PRIO    18U
#define WH_BLE_TIMESLICE      10U
#define WH_BLE_AT_TIMEOUT_MS  2000U
#define WH_BLE_RETRY_MS       60000U

extern char MAC_DATA[20];   /* 模块 MAC, 12 字符 + '\0' */

/* 启动蓝牙模块线程 (需在 MX_USART3_UART_Init() 之后调用) */
void wh_ble105_start(void);

/* 串口接收事件 / 错误回调, 由 Shell_init.c 的 HAL UART 回调分发 */
void wh_ble_uart_rx_event(uint16_t size);
void wh_ble_uart_error(void);

/* 模块是否在线 (AT 握手成功) */
uint8_t wh_ble105_is_online(void);

/* 主动发送一段原始数据 (线程上下文) */
int wh_ble105_send(const char *data, uint16_t length);

#ifdef __cplusplus
}
#endif

#endif /* __WH_BLE105_H */
