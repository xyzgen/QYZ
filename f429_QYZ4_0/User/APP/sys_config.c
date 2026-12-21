/**
 ******************************************************************************
 * @file    sys_config.c
* @brief   鱼缸控制器多版本（三轨制）系统配置实现文件
 * @note    本文件实现第二阶段：公共基础模块时序实现
 * 
 * 设计原则：
 *   - 全异步非阻塞：严禁在主循环和时序中使用 delay() 阻塞函数
*   - 轻量化下行执行器：板子仅作为"无脑"的时序执行器
 * 
 ******************************************************************************
 */

 #include "sys_config.h"
 #include "aiot_mqtt_data.h"
 #include "input_output.h"
 
/* ========================================================================== */
/*                      全局泵状态机实例                                       */
/* ========================================================================== */

static pump_seq_fsm_t g_pump_fsm = {0};
 
 /* ========================================================================== */
 /*                    循环泵安全启停时序状态机实现                              */
 /* ========================================================================== */
 
 /**
  * @brief 初始化循环泵安全启停时序状态机
  * @param fsm 状态机结构体指针
  */
 void pump_seq_fsm_init(pump_seq_fsm_t *fsm)
 {
     if (fsm == RT_NULL) {
         return;
     }
     
     fsm->step = PUMP_START_DONE;      /* 初始状态为空闲 */
     fsm->is_enabled = 0;
     fsm->is_busy = 0;
     fsm->target_state = 0;
     
     nonblock_delay_reset(&fsm->delay);
 }
 
 /**
  * @brief 启动循环泵（非阻塞时序）
  * @note  【自动/手动开泵】时序：
  *        1. 执行 Back_water_UP (回水阀开)
  *        2. 启动非阻塞 5 秒延时
  *        3. 延时到期，使能主循环水泵输出
  * @param fsm 状态机结构体指针
  */
 void pump_seq_start(pump_seq_fsm_t *fsm)
 {
     if (fsm == RT_NULL || fsm->is_busy) {
         return;  /* 忙则忽略 */
     }
     
     fsm->target_state = 1;
     fsm->is_busy = 1;
     fsm->step = PUMP_START_STEP0;
     
     /* 步骤0：开启回水电子球阀 */
     Back_water_UP;
     rt_kprintf("[PUMP_SEQ] Start: Back_water_UP\r\n");
 }
 
 /**
  * @brief 停止循环泵（非阻塞时序）
  * @note  【自动/手动关泵】时序：
  *        1. 立即关闭主循环水泵输出
  *        2. 执行 Back_water_Down (回水阀关)
  * @param fsm 状态机结构体指针
  */
 void pump_seq_stop(pump_seq_fsm_t *fsm)
 {
     if (fsm == RT_NULL || fsm->is_busy) {
         return;  /* 忙则忽略 */
     }
     
     fsm->target_state = 0;
     fsm->is_busy = 1;
     fsm->step = PUMP_STOP_STEP0;
     
     /* 步骤0：立即关闭循环泵（调用外部泵控制接口） */
     extern void pump1(uint16_t power);
     pump1(0);
     rt_kprintf("[PUMP_SEQ] Stop: Pump OFF\r\n");
 }
 
 /**
  * @brief 循环泵安全启停时序状态机处理函数
  * @note  此函数必须在主循环或定时任务中周期性调用（建议 100ms 周期）
  *        严禁使用 rt_thread_mdelay() 阻塞，完全基于 sys_millis() 轮询
  * @param fsm 状态机结构体指针
  */
 void pump_seq_process(pump_seq_fsm_t *fsm)
 {
     if (fsm == RT_NULL || !fsm->is_busy) {
         return;
     }
     
     switch (fsm->step) {
         /* ====== 开泵流程 ====== */
         case PUMP_START_STEP0:
             /* 已开启回水阀，启动 5 秒非阻塞延时 */
             nonblock_delay_init(&fsm->delay, (uint32_t)dev_cfg()->pump_valve_delay_ms);
             fsm->step = PUMP_START_STEP1;
             rt_kprintf("[PUMP_SEQ] Waiting %ums for valve open...\r\n", (unsigned)dev_cfg()->pump_valve_delay_ms);
             break;
             
         case PUMP_START_STEP1:
             /* 轮询等待 5 秒延时到期（非阻塞） */
             if (nonblock_delay_check(&fsm->delay)) {
                 /* 延时到期，启动循环泵 */
                 extern void pump1(uint16_t power);
                 /* 根据阿里云数据中的档位设置功率 */
                 /* 档位换算统一走 pump_gear_to_power(); 没设档位时按 2 档(与原来写死的 500 等价) */
                 uint8_t gear = sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION);
                 uint16_t power = pump_gear_to_power((uint8_t)((gear > 0U) ? gear : 2U));
                 pump1(power);
                 fsm->step = PUMP_START_STEP2;
                 rt_kprintf("[PUMP_SEQ] Pump ON (gear=%d, power=%d)\r\n", 
                            sched_mod_gear(&aliot_data, SCHED_MOD_CIRCULATION), power);
             }
             /* 未到期则直接返回，不阻塞 */
             break;
             
         case PUMP_START_STEP2:
             /* 开泵完成 */
             fsm->is_busy = 0;
             fsm->step = PUMP_START_DONE;
             rt_kprintf("[PUMP_SEQ] Start sequence completed\r\n");
             break;
             
         case PUMP_START_DONE:
             /* 空闲状态 */
             fsm->is_busy = 0;
             break;
             
         /* ====== 关泵流程 ====== */
         case PUMP_STOP_STEP0:
             /* 已关闭循环泵，执行关闭回水阀 */
             Back_water_Down;
             fsm->is_busy = 0;  /* 关泵时序不需要等待，直接完成 */
             fsm->step = PUMP_STOP_DONE;
             rt_kprintf("[PUMP_SEQ] Back_water_Down, stop completed\r\n");
             break;
             
         case PUMP_STOP_DONE:
             /* 空闲状态 */
             fsm->is_busy = 0;
             break;
             
         default:
             /* 异常状态，重置 */
             rt_kprintf("[PUMP_SEQ] ERROR: Invalid step=%d, reset\r\n", fsm->step);
             pump_seq_fsm_init(fsm);
             break;
     }
 }
 
 /**
  * @brief 检查泵状态机是否忙碌
  * @param fsm 状态机结构体指针
  * @return 1: 忙碌  0: 空闲
  */
 uint8_t pump_seq_is_busy(pump_seq_fsm_t *fsm)
 {
     return (fsm != RT_NULL) ? fsm->is_busy : 0;
 }
 
 /* ========================================================================== */
 /*                    主循环任务调度骨架实现                                    */
 /* ========================================================================== */
 
 /**
  * @brief 主循环任务调度函数
  * @note  基于 #ifdef 分支的任务调用骨架
  *        此函数必须在 RT-Thread 主线程中周期性调用
  *        
* 版本条件编译说明:
*   - SYS_TYPE_FRESH_EMBEDDED:   淡水有预埋版本
*   - SYS_TYPE_FRESH_CUBE:       淡水无预埋超滤魔方版本
*   - SYS_TYPE_SALTWATER:        海水有预埋版本
  */
 void sys_task_scheduler(void)
 {
     /* 公共任务：循环泵安全启停时序处理（非阻塞轮询） */
     pump_seq_process(&g_pump_fsm);
     
     /* 注：换水、反冲洗、排污等业务逻辑由各自独立线程驱动，
      * 不在此处集中调度。详见 ChangeWater.c / RinsePump.c / Drainage.c */
 }
 
 /**
  * @brief 系统主任务线程入口
  * @note  RT-Thread 线程函数，由系统启动时创建
  */
 static void sys_main_task(void *parameter)
 {
     rt_kprintf("[SYS] Multi-version system started\r\n");
     
 #ifdef SYS_TYPE_FRESH_EMBEDDED
     rt_kprintf("[SYS] Version: Fresh Embedded (淡水有预埋)\r\n");
 #elif defined(SYS_TYPE_FRESH_CUBE)
     rt_kprintf("[SYS] Version: Fresh Cube (淡水超滤魔方)\r\n");
 #elif defined(SYS_TYPE_SALTWATER)
     rt_kprintf("[SYS] Version: Saltwater Embedded (海水有预埋)\r\n");
 #else
     rt_kprintf("[SYS] Version: UNDEFINED (ERROR!)\r\n");
 #endif
     
     /* 初始化泵安全启停状态机 */
     pump_seq_fsm_init(&g_pump_fsm);
     
     rt_kprintf("[SYS] Pump sequence FSM initialized\r\n");
     
     while (1) {
         /* 主任务调度（所有业务时序在此轮询执行） */
         sys_task_scheduler();
         
         /* 非阻塞延时 100ms，避免 CPU 占用过高 */
         rt_thread_mdelay(100);
     }
 }
 
 /**
  * @brief 系统任务初始化
  * @note  使用 RT-Thread INIT_APP_EXPORT 自动初始化
  * @return RT_EOK
  */
 static int sys_task_init(void)
 {
     rt_thread_t sys_tid;
     
     sys_tid = rt_thread_create("sys_task", 
                                sys_main_task, 
                                RT_NULL, 
                                2048,       /* 栈大小 */
                                25,         /* 优先级 */
                                10);        /* 时间片 */
     
     if (sys_tid != RT_NULL) {
         rt_thread_startup(sys_tid);
         rt_kprintf("[SYS] System task thread created\r\n");
     } else {
         rt_kprintf("[SYS] ERROR: Failed to create system task thread\r\n");
         return -RT_ERROR;
     }
     
     return RT_EOK;
 }
 
 /* 自动初始化：在 APP 组件初始化阶段调用 */
 INIT_APP_EXPORT(sys_task_init);
