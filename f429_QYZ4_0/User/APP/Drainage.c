#include "Drainage.h"
#include "aiot_mqtt_data.h"
#include "input_output.h"
#include "main.h"
#include "pump.h"
#include "RinsePump.h"
#include "rtc_ctrl.h"
#include "rtthread.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* DC1~DC6 业务宏统一来自 sys_config.h（通过 aiot_mqtt_data.h 包含） */

/* ★ 2026-11: 等待时间/功能开关来自设备配置(默认值 = 原来写死的值) */
#define DR()    (dev_cfg())

/* ========================================================================== */
/*          排污状态机                                                          */
/*                                                                            */
/*   【回水电子球阀绑定说明】                                                   */
/*   回水阀已绑定在 pump1() 上：                                               */
/*     - pump1(0)  → 内部自动 Back_water_Down（关循环泵的同时关回水阀）         */
/*     - pump1(power) → 内部自动 Back_water_UP + 延时5s + 启泵                  */
/*   所以本文件中不再单独控制 Back_water_UP / Back_water_Down。                 */
/* ========================================================================== */

/* ================== 排污状态机 ================== */
static uint8_t drainage_state = 0;    /* 0=空闲, 1=已关循环泵, 2=排污中, 3=停止恢复中 */
static uint32_t drainage_wait_tick = 0;
static uint8_t drainage_lock_held = 0; /* 只释放由排污状态机自己取得的动作锁 */

static void drainage_release_lock(void)
{
    if (drainage_lock_held != 0U) {
        drainage_lock_held = 0U;
        g_action_lock = 0U;
    }
}

/* ================== 辅助：计算循环泵档位对应功率 ================== */
static inline uint16_t drainage_get_pump_power(void)
{
    if (sched_mod_on(&aliot_data, SCHED_MOD_CIRCULATION)) {
        /* 档位换算统一走 pump_gear_to_power(), 斜率/截距可配 */
        return pump_gear_to_power(sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION));
    }
    return 0;
}

/* ================== 获取排污状态 ================== */
DrainageState_t get_drainage_state(void) { return (DrainageState_t)drainage_state; }

/* ================== 排污主线程 ================== */
void Drainage_entry(void *parameter) {
  while (1) {
    switch (drainage_state) {
      case 0: /* 空闲状态 */
        if ((dev_cfg_feat(DEV_FEAT_DRAINAGE) != 0U) && (aliot_data.DrainageCmd == 1)) {
          /* 排污期间禁止 PUMP_APP 或其他动作重新驱动循环泵。 */
          if (g_action_lock != 0U) {
            break;
          }
          g_action_lock = 1U;
          drainage_lock_held = 1U;
          /* 关闭主循环水泵（pump1 内部自动关闭回水阀） */
          pump1(0);
          drainage_state = 1;
          //aliot_data.DrainageCmd = 0;
          rt_kprintf("[Drainage] Circulation pump off (backwater valve auto-closed)\r\n");
        }
        break;

      case 1: /* 已关循环泵，等待执行排污 */
        if (aliot_data.DrainageCmd == 2) {
          /* 打开排污阀和强排阀 */
          Filter_Valve_ON;
          drainage_wait_tick = rt_tick_get() / 1000;
          drainage_state = 2;
          rt_kprintf("[Drainage] Filter valve opened, waiting 5s for sewage pump\r\n");
        } else if (aliot_data.DrainageCmd == 0) {
          /* 收到0则恢复：pump1(power) 内部会自动开回水阀+等5s+启泵 */
          uint16_t power = drainage_get_pump_power();
          if (power) {
            pump1(power);
          }
          drainage_release_lock();
          drainage_state = 0;
          rt_kprintf("[Drainage] Cancelled, pump1 resume (power=%d)\r\n", power);
        }
        break;

      case 2: /* 等待5秒后打开排污泵 */
        if (aliot_data.DrainageCmd == 0) {
          /* 排污泵尚未启动；先关阀，再进入统一恢复流程。 */
          Sewage_pump_OFF;
          Filter_Valve_OFF;
          Forced_Valve_OFF;
          drainage_wait_tick = rt_tick_get() / 1000;
          drainage_state = 4;
          rt_kprintf("[Drainage] Cancelled while waiting for sewage pump\r\n");
        } else if ((rt_tick_get() / 1000) - drainage_wait_tick >= DR()->drain_valve_wait_sec) {
          Sewage_pump_ON;
          drainage_wait_tick = rt_tick_get() / 1000;
          rt_kprintf("[Drainage] Sewage pump ON\r\n");
          drainage_state = 3;
        }
        break;

      case 3: /* 排污泵运行中 */
        if (aliot_data.DrainageCmd == 0) {
          /* 关闭排污泵、排污阀、强排阀 */
          Sewage_pump_OFF;
          Filter_Valve_OFF;
					Forced_Valve_OFF;
          /* 重置等待起点（后续等1秒让强排阀稳定关闭） */
          drainage_wait_tick = rt_tick_get() / 1000;
          drainage_state = 4;
          rt_kprintf("[Drainage] Stopping: sewage pump and filter valve closed\r\n");
        }
        break;

      case 4: /* 停止恢复：等待1秒让强排阀稳定关闭 */
        if ((rt_tick_get() / 1000) - drainage_wait_tick >= DR()->drain_settle_sec) {
          /* pump1(power) 内部会自动开回水阀+等5s+启泵 */
          uint16_t power = drainage_get_pump_power();
          if (power) {
            pump1(power);
          }
          drainage_release_lock();
          aliot_data.DrainageCmd = 0;
          drainage_state = 0;
          rt_kprintf("[Drainage] Stopped, pump1 resume (power=%d)\r\n", power);
        }
        break;

      default: /* 状态异常时立即关断排污执行器并释放本状态机持有的锁 */
        Sewage_pump_OFF;
        Filter_Valve_OFF;
        Forced_Valve_OFF;
        pump1(0);
        aliot_data.DrainageCmd = 0;
        drainage_wait_tick = 0;
        drainage_state = 0;
        drainage_release_lock();
        rt_kprintf("[Drainage] Invalid state, outputs stopped\r\n");
        break;
    }

    rt_thread_mdelay(100);
  }
}

/* ================== 排污APP初始化 ================== */
int Drainage_APP_init(void) {
  rt_thread_t Drainage_APPID;

  Drainage_APPID = rt_thread_create(
      "Drainage_APP", &Drainage_entry, RT_NULL, DRAINAGE_APP_STACK_SIZE,
      DRAINAGE_APP_PRIORITY, DRAINAGE_APP_TIMESLICE);
  if (Drainage_APPID != RT_NULL)
    rt_thread_startup(Drainage_APPID);

  return RT_EOK;
}

INIT_APP_EXPORT(Drainage_APP_init);
