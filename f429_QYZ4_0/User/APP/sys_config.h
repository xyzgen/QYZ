/**
 ******************************************************************************
 * @file    sys_config.h
* @brief   鱼缸控制器多版本（三轨制）系统配置头文件
* @note    本文件实现第一阶段：版本隔离与硬件资源扩充
 ******************************************************************************
 * 
 * 设计原则：
 *   - 零结构体变更：严禁修改现有的 Aliot_data 及其子结构体
 *   - 零原生宏修改：保持已有宏定义及 CGQ1/CGQ2 读取原样不动
*   - 轻量化下行执行器：板子仅作为"无脑"的时序执行器
 *   - 断电重头跑：长时序执行期间不做断电记忆，断电恢复后由小程序重新下发任务
 * 
 ******************************************************************************
 */

 #ifndef __SYS_CONFIG_H
 #define __SYS_CONFIG_H
 
 #ifdef __cplusplus
 extern "C" {
 #endif
 
 #include "main.h"
 #include "rtthread.h"
 #include "input_output.h"
 
 /* ========================================================================== */
/*                          第一阶段：版本条件编译开关                        */
 /* ========================================================================== */
 
 /**
* @brief 系统固件版本选择（三选一）
  * @note  编译时只需开启其中一个宏定义
  */
#define SYS_TYPE_FRESH_EMBEDDED   1   // 1. 淡水有预埋版本
//#define SYS_TYPE_FRESH_CUBE    1   // 2. 淡水无预埋超滤魔方版本
//#define SYS_TYPE_SALTWATER     1   // 3. 海水有预埋版本

/* 互斥校验：必须且只能选择一个版本 */
 #if (defined(SYS_TYPE_FRESH_EMBEDDED) + defined(SYS_TYPE_FRESH_CUBE) + defined(SYS_TYPE_SALTWATER)) != 1
   #error "Must define exactly ONE of: SYS_TYPE_FRESH_EMBEDDED, SYS_TYPE_FRESH_CUBE, SYS_TYPE_SALTWATER"
 #endif
 
 /* ========================================================================== */
 /*                       第一阶段：扩展 DC5 与 DC6 硬件宏                       */
 /* ========================================================================== */
 
 /**
* @brief 补水电子球阀控制宏（利用板载闲置 DC5 通道）
  * @note  严禁改动原有 DC1~DC4 定义，直接追加
  */
 #define Water_replenish_Valve_ON     io_dc_write(DEV_DC_ROLE_REFILL_VALVE, 1U)     // 补水电子球阀开 (角色化, 默认 DC5)
 #define Water_replenish_Valve_OFF    io_dc_write(DEV_DC_ROLE_REFILL_VALVE, 0U)    // 补水电子球阀关
 
 /**
* @brief 反冲洗电子球阀控制宏（利用板载闲置 DC6 通道）
  * @note  用于魔方/淡水反冲洗阀控制
  */
	#define Forced_Valve_ON            io_dc_write(DEV_DC_ROLE_FORCE_VALVE, 1U)     // 强排电子球阀开 (角色化, 默认 DC6)
 #define Forced_Valve_OFF           io_dc_write(DEV_DC_ROLE_FORCE_VALVE, 0U)    // 强排电子球阀关
 
/* ========================================================================== */
/*                          DC 通道硬件映射总表                                */
/* ========================================================================== */
/*                                                                            */
/*  DC1 -> Wash_pump        (反冲洗泵/排污泵)                                  */
/*  DC2 -> Filter_Valve     (排污电子球阀)                                     */
/*  DC3 -> Sewage_pump      (排污泵)                                          */
/*  DC4 -> Back_water       (回水电子球阀)                                     */
/*  DC5 -> Water_replenish  (补水电子球阀,本文件追加)                           */
/*  DC6 -> Forced_Valve   (强排电子球阀,本文件追加)                         */
/*  DC7 -> Temp6 (自定义口1, 由 Temp6.c 经角色层驱动)                          */
/*  DC8 -> Temp5 (自定义口2, 由 Temp5.c 经角色层驱动)                          */
/*  DC9 -> Germicidal       (杀菌灯,Ger模块直接用 Germicidal_ON/OFF,         */
/*                            本文件不重复定义)                                 */
/*                                                                            */
/*  非DC通道映射说明：                                                          */
/*  - pump1()  : 主循环泵 (有调速,24h常开,断电恢复走5秒时序)                   */
/*  - pump2()  : 魔方电机 (有调速,等价于表格里的"电机"通道,                    */
/*               注意：物理上复用造浪泵驱动,不是独立IO)                         */
/*                                                                            */
/* ========================================================================== */
 #define Wash_pump_UP        io_dc_write(DEV_DC_ROLE_RINSE_PUMP, 1U)        // 反冲洗泵开(角色化, 默认 DC1)
 #define Wash_pump_Down      io_dc_write(DEV_DC_ROLE_RINSE_PUMP, 0U)        // 反冲洗泵关
  
 #define Filter_Valve_ON     io_dc_write(DEV_DC_ROLE_DRAINAGE_VALVE, 1U)     // 强排电子球阀开(角色化, 默认 DC2)
 #define Filter_Valve_OFF    io_dc_write(DEV_DC_ROLE_DRAINAGE_VALVE, 0U)     // 强排电子球阀关
  
 #define Sewage_pump_ON      io_dc_write(DEV_DC_ROLE_DRAINAGE_PUMP, 1U)      // 排污泵开(角色化, 默认 DC3)
 #define Sewage_pump_OFF     io_dc_write(DEV_DC_ROLE_DRAINAGE_PUMP, 0U)      // 排污泵关
  
 #define Back_water_UP       io_dc_write(DEV_DC_ROLE_BACKWATER_VALVE, 1U)  // 回水电子球阀开(角色化, 默认 DC4)
 #define Back_water_Down     io_dc_write(DEV_DC_ROLE_BACKWATER_VALVE, 0U)  // 回水电子球阀关
 
/* ========================================================================== */
/*                                运行模式枚举                                  */
/* ========================================================================== */

/**
 * @brief 运行模式枚举（仅用于业务逻辑判断，无需断电记忆）
 */
typedef enum {
    RUN_MODE_AUTO = 0,          // 0: 常规自动模式
    RUN_MODE_DRAINING = 1,      // 1: 排水执行中
    RUN_MODE_REPLENISHING = 2,  // 2: 补水/配盐中
    RUN_MODE_BACKWASHING = 3,   // 3: 反冲洗执行中
    RUN_MODE_MANUAL_DRAIN = 4   // 4: 手动排污中
} run_mode_t;

/**
 * @brief 档位 -> 泵功率(%) 的唯一换算
 * @note  以前这个换算是散的: pump_app.c 里一张 switch 表(400..1000),
 *        Drainage/反冲洗里又写成 gear*100+300. 两处默认值恰好一致, 但改一处
 *        就会对不上。现在统一走这里, 斜率/截距都可配(pump.gear_offset/step)。
 */
static inline uint16_t pump_gear_to_power(uint8_t gear)
{
	const struct Dev_cfg *cfg = dev_cfg();

	/* 0 档 = 停泵. 这里必须保住这个语义: 老代码里 gear=0 时算出来是 0,
	 * 如果按 offset + 0 算会变成 30% 的"悄悄转", 属于危险的行为变化。 */
	if (gear == 0U) {
		return 0U;
	}
	return (uint16_t)((uint32_t)cfg->pump_gear_offset
					+ (uint32_t)gear * (uint32_t)cfg->pump_gear_step);
}

/* ==========================================================================
 *                   非阻塞状态机相关宏定义（全异步非阻塞）
 * ========================================================================== */
 
 /**
  * @brief 获取系统运行时间（毫秒）
  * @note  RT-Thread 使用 rt_tick_get() 获取系统 Tick
  *        RT_TICK_PER_SECOND 通常为 1000，即 1ms 一个 Tick
  */
 #define sys_millis()  (rt_tick_get() * (1000 / RT_TICK_PER_SECOND))
 
 /**
  * @brief 状态机步骤枚举
  */
 typedef enum {
     STEP_IDLE = 0,              // 空闲状态
     STEP_WAITING,               // 等待延时到期
     STEP_EXECUTING,             // 执行中
     STEP_COMPLETED,             // 完成
     STEP_ERROR                  // 错误状态
 } step_state_t;
 
 /**
  * @brief 非阻塞延时结构体
  * @note  用于替代 delay() 阻塞函数
  */
 typedef struct {
     uint32_t start_tick;        // 开始时间戳
     uint32_t delay_ms;          // 延时时长（毫秒）
     uint8_t  is_running;        // 是否正在运行
     uint8_t  is_timeout;        // 是否超时
 } nonblock_delay_t;
 
 /**
  * @brief 初始化非阻塞延时
  */
 static inline void nonblock_delay_init(nonblock_delay_t *d, uint32_t delay_ms)
 {
     d->start_tick = sys_millis();
     d->delay_ms = delay_ms;
     d->is_running = 1;
     d->is_timeout = 0;
 }
 
 /**
  * @brief 检查非阻塞延时是否超时
  * @return 1: 超时  0: 未超时
  */
 static inline uint8_t nonblock_delay_check(nonblock_delay_t *d)
 {
     if (d->is_running && !d->is_timeout) {
         if ((sys_millis() - d->start_tick) >= d->delay_ms) {
             d->is_timeout = 1;
             d->is_running = 0;
         }
     }
     return d->is_timeout;
 }
 
 /**
  * @brief 重置非阻塞延时
  */
 static inline void nonblock_delay_reset(nonblock_delay_t *d)
 {
     d->is_running = 0;
     d->is_timeout = 0;
 }
 
 /* ========================================================================== */
 /*                   循环泵安全启停时序状态机结构                              */
 /* ========================================================================== */
 
 /**
  * @brief 循环泵启停状态机步骤
  */
 typedef enum {
     PUMP_START_STEP0 = 0,       // 开泵：开回水阀
     PUMP_START_STEP1,           // 开泵：等待5秒
     PUMP_START_STEP2,           // 开泵：启动循环泵
     PUMP_START_DONE,            // 开泵完成
     
     PUMP_STOP_STEP0 = 10,       // 关泵：关闭循环泵
     PUMP_STOP_STEP1,            // 关泵：关回水阀
     PUMP_STOP_DONE              // 关泵完成
 } pump_seq_step_t;
 
 /**
  * @brief 循环泵安全启停时序状态机
  */
 typedef struct {
     pump_seq_step_t  step;              // 当前步骤
     nonblock_delay_t delay;             // 非阻塞延时
     uint8_t          is_enabled;        // 使能标志
     uint8_t          is_busy;           // 忙标志（时序执行中）
     uint8_t          target_state;      // 目标状态：1=启动，0=停止
 } pump_seq_fsm_t;
 
 /* ========================================================================== */
 /*                   对外接口函数声明                                          */
 /* ========================================================================== */
 
 /* 第二阶段：循环泵与回水阀安全启停时序 */
 void pump_seq_fsm_init(pump_seq_fsm_t *fsm);
 void pump_seq_start(pump_seq_fsm_t *fsm);
 void pump_seq_stop(pump_seq_fsm_t *fsm);
 void pump_seq_process(pump_seq_fsm_t *fsm);
 uint8_t pump_seq_is_busy(pump_seq_fsm_t *fsm);
 
/* 主循环任务调度骨架 */
void sys_task_scheduler(void);
 
 #ifdef __cplusplus
 }
 #endif
 
 #endif /* __SYS_CONFIG_H */
