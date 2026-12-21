#ifndef __UART_RX_POOL_H
#define __UART_RX_POOL_H

#include "main.h"
#include "rtthread.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================= UART 接收缓冲池(供中断回调使用) =================
 *
 * 背景: 本工程系统堆是 small heap(mem.c), 内部用信号量加锁:
 *       rt_sem_take(&heap_sem, RT_WAITING_FOREVER)   (mem.c:303)
 *       => 在中断里调 rt_malloc/rt_free 会死等信号量, 整机卡死;
 *          6 秒看门狗随后复位, 表现为 MQTT 断线 + 上报队列满 +
 *          喂食定时器不触发(水泵不恢复)。
 *       所以 UART 接收中断里绝不能分配堆内存。
 *
 * 用法: 中断里 uart_rx_pool_get() 取一块并投递队列;
 *       消费线程处理完用 uart_rx_pool_put() 归还。
 * ================================================================ */
void *uart_rx_pool_get(rt_uint16_t size);   /* 中断上下文: 取块, 池满返回 NULL */
void  uart_rx_pool_put(void *p);            /* 线程上下文: 归还 */

#ifdef __cplusplus
}
#endif

#endif /* __UART_RX_POOL_H */
