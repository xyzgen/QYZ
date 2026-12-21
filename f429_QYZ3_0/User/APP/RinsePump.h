#ifndef __RINSEPUMP_H
#define __RINSEPUMP_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

#define RINSEPUMP_APP_PRIORITY      20
#define RINSEPUMP_APP_STACK_SIZE    2048
#define RINSEPUMP_APP_TIMESLICE     10

/* 动作互斥锁：手动换水 / 手动反冲洗 / 自动反冲洗 三个动作共用一个锁
 * 1 = 某个动作在跑（持锁）
 * 0 = 空闲
 * 进入任一状态机 case 0 前先看锁：占着就排队等（停在 case 0 不动）
 * 动作完成时（case 4/5/8）清锁
 * 取消时按 start_flag 区分是否已持锁（持锁就清）
 */
extern volatile uint8_t g_action_lock;

/* 淡水换水取得动作锁后置 1，供魔方补水判断锁的实际持有者。 */
extern volatile uint8_t g_change_water_active;

/* 换水尝试取得动作锁；魔方正在补水时允许接管补水持有的锁。 */
uint8_t action_lock_try_acquire_for_change_water(void);

/* 换水结束时释放动作锁；若魔方仍在补水，则把锁移交给补水状态机。 */
void action_lock_release_after_change_water(void);


#ifdef __cplusplus
}
#endif

#endif /* __RINSEPUMP_H */

