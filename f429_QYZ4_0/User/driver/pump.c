#include "pump.h"
#include "fu6866_modbus.h"
#include "input_output.h"
#include "rtthread.h"
#include "rthw.h"
#include "sys_config.h"
#include "aiot_mqtt_data.h"
#include "work_stage.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PUMP_PORT_COUNT 2U

/* One worker owns both HAL UARTs. Callers only change requests under a short
 * IRQ lock. A stop during the 5s valve delay therefore cancels the start. */
static volatile uint8_t requested[2];
static volatile uint8_t fault_latched;
/* ★ 软降级(2026-10-30): 纯通讯超时(-3)不再永久锁存.
 *   原来的行为是"只发一次就死": 连续 3 次通讯失败 -> fault_latched=1 ->
 *   泵线程永久静默(不再发任何 Modbus, 也不再打日志) -> 只能人手动 `pump clear`.
 *   现在分级:
 *     - 芯片故障(chip_fault≠0) 或 Modbus 异常码(FU_EXCEPTION) -> 硬锁存, 需人工确认
 *     - 纯通讯超时(-3) -> 软降级: 停机 + 关回水阀 + 低频重试, 链路一通自动恢复 */
static volatile uint8_t fault_degraded;
static volatile uint8_t protect_active;
static uint32_t protect_until;
static pump_status_t status[2];

/* ★★ 泵的串口(2026-11-12 定案): **永远是 TTL 直连**, 固定两个口, 不做多口尝试。
 *
 *   pump1 = USART2 = PA2(TX) / PA3(RX)
 *   pump2 = USART6 = PC6(TX) / PC7(RX)
 *
 *   ★ 泵通讯与传感器**完全无关**: 传感器走 J11(USART1) / J16(UART5),
 *     见 User/APP/Sensor.c, 泵不碰那两个 UART。
 *   ★ 泵这边**没有任何 485 收发器**: FU6866Q 模块是 TTL 串口, 直接发指令。
 *     之前那套"485-A/U26 + 端口自动发现 + 绑端口 + 切 485 方向脚"全部删掉 ——
 *     那是按"泵可能插在某个 485 口上"的假设写的, 与实际硬件不符:
 *     PD4(方向脚)/PD5/PD6 那条路上的收发器 U26 板子上根本没贴。
 */
static UART_HandleTypeDef *const pump_uart[2] = { &huart2, &huart6 };

/* ★ 事务互斥(2026-11-03): 泵线程在轮询, shell 的 `pump scan` 也会去碰
 *   同一个 UART —— 两个线程同时收发会把帧搅乱(收到半帧/串帧),
 *   表现出来就是"偶发离线 / 解析失败", 极难查。
 *
 *   ★ 类型注意(2026-11-03): 本仓库 RT-Thread 的 `rt_mutex_t` 是**指针**类型
 *     (`typedef struct rt_mutex *rt_mutex_t;`), 所以这里必须声明成**结构体**
 *     再取地址 —— 若写成 `static rt_mutex_t port_lock;` 则 `&port_lock` 是
 *     `struct rt_mutex **`, 与 `rt_mutex_init/take/release` 的 `rt_mutex_t`
 *     参数类型不符, 编译直接报错。
 *   ★ 用静态结构体 + rt_mutex_init 而不是 rt_mutex_create: 不依赖堆,
 *     且 pump_init() 在 rt_thread_startup() **之前**建好锁 —— 不会出现
 *     "线程先跑起来、锁还没建"的窗口(esp32_s3_link 踩过同类坑)。 */
static struct rt_mutex port_lock;

static void request(unsigned index, uint16_t power)
{
    rt_base_t key = rt_hw_interrupt_disable();
    if (!fault_latched || !power) requested[index] = fu_power_percent(power);
    rt_hw_interrupt_enable(key);
}
void pump1(uint16_t power) { request(0, power); }
void pump2(uint16_t power) { request(1, power); }
void ctrl_pump1_power(uint16_t power) { pump1(power); }
void ctrl_pump2_power(uint16_t power) { pump2(power); }

/* Feeding pause masks the current request; newer stop/start requests remain
 * authoritative when the pause expires. Limit to a wrap-safe tick interval. */
void CirPump_StartProtect(uint32_t seconds)
{
    rt_base_t key = rt_hw_interrupt_disable();
    if (seconds > 86400u) seconds = 86400u;
    protect_until = HAL_GetTick() + seconds * 1000u;
    protect_active = seconds != 0;
    rt_hw_interrupt_enable(key);
}

static uint8_t effective_request(unsigned index, uint32_t now)
{
    if (protect_active && (int32_t)(now - protect_until) >= 0) protect_active = 0;
    return index == 0 && protect_active ? 0 : requested[index];
}

int pump_get_status(unsigned pump_number, pump_status_t *out)
{
    rt_base_t key;
    if (!out || pump_number < 1 || pump_number > 2) return -RT_EINVAL;
    key = rt_hw_interrupt_disable();
    *out = status[pump_number - 1];
    out->requested_percent = requested[pump_number - 1];
    out->fault_latched = fault_latched;
    out->fault_degraded = fault_degraded;
    rt_hw_interrupt_enable(key);
    return RT_EOK;
}

/* Explicit recovery only, with both requests already stopped. A future start
 * must pass initial zero-command ACK again before any nonzero write. */
int pump_clear_fault(void)
{
    rt_base_t key = rt_hw_interrupt_disable();
    if (requested[0] || requested[1]) {
        rt_hw_interrupt_enable(key);
        return -RT_EBUSY;
    }
    fault_latched = 0;
    fault_degraded = 0;
    rt_hw_interrupt_enable(key);
    return RT_EOK;
}

static void power_enable(uint8_t on)
{
    HAL_GPIO_WritePin(VM_CRT_GPIO_Port, VM_CRT_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* A quiet interval discards stale/partial replies before each transaction.
 * A continuous noisy line is bounded and fails instead of hanging the worker. */
static int quiet(UART_HandleTypeDef *uart)
{
    uint8_t byte;
    unsigned n;
    __HAL_UART_CLEAR_OREFLAG(uart);
    for (n = 0; n < 32; ++n) {
        HAL_StatusTypeDef ret = HAL_UART_Receive(uart, &byte, 1, 5);
        if (ret == HAL_TIMEOUT) return 0;
        if (ret != HAL_OK) { __HAL_UART_CLEAR_OREFLAG(uart); return -1; }
    }
    return -1;
}

/* ★ 一个泵口上的一次 Modbus 收发(index 0=USART2/pump1, 1=USART6/pump2)
 *   —— 这是**真正往串口发帧、收应答、解析反馈**的核心函数, 不是"换泵口"的。
 *   泵是 TTL 直连, 没有 485 方向脚, 收发都是同一对线。 */
static int exchange_on_port(uint8_t index, uint8_t percent, int read,
                            uint16_t regs[3], uint8_t *exception)
{
    uint8_t tx[8], rx[11], extra;
    size_t len;
    UART_HandleTypeDef *uart;
    int ret;
    if (index >= PUMP_PORT_COUNT) return -3;
    uart = pump_uart[index];
    *exception = 0;
    if (read) fu_read_request(tx); else fu_write_request(tx, percent);
    if (quiet(uart)) return -3;
    ret = (HAL_UART_Transmit(uart, tx, 8, 40) == HAL_OK) ? 0 : -3;
    if (ret != 0) return -3;
    if (HAL_UART_Receive(uart, rx, 3, 120) != HAL_OK) return -3;
    len = rx[1] == (uint8_t)(tx[1] | 0x80) ? 5u : (read ? 11u : 8u);
    if (HAL_UART_Receive(uart, rx + 3, (uint16_t)(len - 3), 40) != HAL_OK) return -3;
    ret = read ? fu_parse_read(rx, len, regs, exception) :
                 fu_parse_write(rx, len, percent, exception);
    if (ret != FU_OK) return ret;
    /* No trailing garbage or local request echo is accepted as feedback. */
    if (HAL_UART_Receive(uart, &extra, 1, 5) != HAL_TIMEOUT) return FU_BAD_FRAME;
    return FU_OK;
}

/* ★ 一次事务: 固定口, 逻辑泵 index 直接对应 UART。
 *   index 0 -> USART2(PA2/PA3) = pump1
 *   index 1 -> USART6(PC6/PC7) = pump2
 *   ★ 不做"多口尝试"(那是 485 时代的做法): 泵是 TTL 直连, 口固定。 */
static int exchange(unsigned index, uint8_t percent, int read,
                    uint16_t regs[3], uint8_t *exception)
{
    int ret;

    *exception = 0;
    rt_mutex_take(&port_lock, RT_WAITING_FOREVER);
    ret = exchange_on_port(index, percent, read, regs, exception);
    rt_mutex_release(&port_lock);
    return ret;
}

static void trip(unsigned index, int error)
{
    rt_base_t key;
     /* VM feeds the two motor bridges, not JD outputs. */
    key = rt_hw_interrupt_disable();
    requested[0] = requested[1] = 0;
    fault_latched = 1;
    fault_degraded = 0;
    status[index].last_error = error;
    status[0].online = status[1].online = 0;
    status[0].feedback_valid = status[1].feedback_valid = 0;
    /* Cutting bridge supply does not prove the rotor stopped. */
    status[0].command_valid = status[1].command_valid = 0;
    rt_hw_interrupt_enable(key);
    Back_water_Down;
    rt_kprintf("[FU6866] pump%u fault=%d; both motor supplies off, manual clear required\n",
               index + 1, error);
}

/* ★ 软降级(2026-10-30): 纯通讯超时(-3)不要把链路打死.
 *   原来两种故障都硬锁存 -> "只发一次就死": 连续 3 次失败后泵线程永久静默
 *   (不再发任何 Modbus, 也不再打日志), 只能人手动 `pump clear`.
 *   现在分级:
 *     - 芯片故障(chip_fault != 0) / Modbus 异常码 -> 硬锁存(trip), 需人工确认
 *     - 纯通讯超时(-3) -> 软降级(degrade): 切桥 + 关回水 + 低频重试, 通了自动恢复
 *   注意 degrade **不清 requested[]**: 断线期间业务线程仍会更新请求,
 *   恢复后按当前请求重新走"先发 0 命令、等 ACK、再发非零"的握手流程. */
static void degrade(unsigned index, int error)
{
    rt_base_t key;
    
    key = rt_hw_interrupt_disable();
    fault_degraded = 1;
    status[index].last_error = error;
    status[0].online = status[1].online = 0;
    status[0].feedback_valid = status[1].feedback_valid = 0;
    status[0].command_valid = status[1].command_valid = 0;
    rt_hw_interrupt_enable(key);
    Back_water_Down;
    rt_kprintf("[FU6866] pump%u link lost (err=%d); drives off, retrying in background\r\n",
               index + 1, error);
}

static void publish_status(unsigned index, const pump_status_t *value)
{
    rt_base_t key = rt_hw_interrupt_disable();
    status[index] = *value;
    rt_hw_interrupt_enable(key);
}

/* ==========================================================================
 * 上云用的泵状态(结构体上报, 2026-10-31)
 *
 * 循环泵(pump1) -> 属性 pump_status, 造浪泵(pump2) -> 属性 wave_status.
 * 两个属性的子字段完全一样:
 *   voltage / current / rpm / target_power / running_status / fault / KWH / running_time
 *
 * 字段来源:
 *   voltage/current  FU6866Q 反馈 0x0001: 高字节=电压(精度 0.4V), 低字节=电流(精度 0.02A)
 *   rpm              FU6866Q 反馈 0x0000
 *   target_power     我们下发给 FU6866Q 的功率指令(0~100 %)
 *   running_status   0=停止 1=启动中 2=运行中 10=保护(与 fishFullDevice 的 pump_state 一致)
 *   fault            位掩码, 见 PUMP_FAULT_*
 *   KWH              累计耗电(kWh) = Σ U×I×t
 *   running_time     累计运行时长(秒)
 *
 * ⚠ 累计量目前只在 RAM 里(重启归零): Flash 记录区(扇区 3)是**策略数据**,
 *   它的版本头 + 长度一变整区作废 -> 用户的策略会被清掉, 不能拿来放泵的计数器.
 * ========================================================================== */

/* 累计量: 只在泵**真的转起来**(rpm>0)时累加.
 *   泵不转时 U/I 还是上一次的旧读数, 算进去就是假能耗. */
typedef struct {
    uint64_t run_ms;       /* 累计运行毫秒 */
    double   energy_mwh_f; /* 累计耗电(mWh)的 double 权威累加器 */
    int64_t  energy_mwh_i; /* 整数毫瓦时副本(上报用) */
    uint32_t request_at;   /* 指令(应用请求) 0 -> 非0 的时刻 */
    uint32_t acked_at;     /* FU6866Q 应答 0 -> 非0 的时刻 */
    uint8_t  request_prev; /* 上一次的指令 */
    uint8_t  acked_prev;   /* 上一次的应答 */
} pump_meter_t;

static pump_meter_t pump_meter[2];

/* 反馈帧单次间隔的上限(毫秒): 停机很久之后的第一帧不能把几小时一次性算进去 */
#define PUMP_FEEDBACK_MAX_DT_MS 5000U
/* 反馈里的电压/电流换算(与 fishFullDevice 的 pump_task.h 实测值一致) */
#define PUMP_VOLTAGE_STEP 0.4f
#define PUMP_CURRENT_STEP 0.02f
/* 有指令但一直没转起来, 超过这个时间就算"保护"而不是"启动中"(毫秒) */
#define PUMP_STARTING_TIMEOUT_MS 3000U
/* 已下发指令但还没握手成功(回水阀 5 秒 + 等 0 命令 ACK), 超过这个时间算"保护" */
#define PUMP_HANDSHAKE_TIMEOUT_MS 10000U

static void pump_decode_vi(uint16_t raw, float *volt, float *cur)
{
    *volt = (float)((raw >> 8) & 0xFFU) * PUMP_VOLTAGE_STEP;
    *cur = (float)(raw & 0xFFU) * PUMP_CURRENT_STEP;
}

/* 记录两个时间锚点:
 *   request_at = 应用请求 0 -> 非0 的时刻("我想开泵了")
 *   acked_at   = FU6866Q 应答 0 -> 非0 的时刻("芯片真的接受了非零功率")
 * ★ 不能用 `desired` 当锚点: 它会被 5 秒回水阀延时强制改写成 0,
 *   结果刚下发指令的那 5 秒会被判成"保护"而不是"启动中". */
static void pump_meter_track(unsigned index, uint8_t requested, uint8_t acked,
                              uint32_t now_ms)
{
    if (requested != pump_meter[index].request_prev) {
        pump_meter[index].request_prev = requested;
        pump_meter[index].request_at = now_ms;
    }
    if (acked != pump_meter[index].acked_prev) {
        pump_meter[index].acked_prev = acked;
        pump_meter[index].acked_at = now_ms;
    }
}

/* 累计运行时长与耗电(只有真的转起来才累加) */
static void pump_accumulate(unsigned index, uint32_t dt_ms, const pump_status_t *value)
{
    float volt = 0.0f;
    float cur = 0.0f;

    pump_decode_vi(value->voltage_current_raw, &volt, &cur);
    /* ★ 只有"真的转起来"才累加:
     *   - rpm>0: 泵不转时 U/I 还是上一次的旧读数, 算进去就是假能耗;
     *   - 且**电流要真的存在**: 没接电机时 FU6866Q 照样会给一个"转速"
     *     (现场实测 rpm=649 而电流只有 0.02 A), 只看 rpm 会把一台根本没在转的
     *     泵算成"运行了 953 秒 / 耗了 0.128 Wh"。 */
    if ((value->rpm == 0U) || (dt_ms == 0U) || (cur < PUMP_NO_MOTOR_I_MAX_A)) {
        return;
    }
    pump_meter[index].run_ms += dt_ms;
    /* E_mWh = W × Δt_ms / 3600
     *   (W=U×I; ms→s 除 1000; J→Wh 除 3600; Wh→mWh 乘 1000 ⇒ 合并成除 3600) */
    pump_meter[index].energy_mwh_f += (double)volt * (double)cur * ((double)dt_ms / 3600.0);
    pump_meter[index].energy_mwh_i = (int64_t)pump_meter[index].energy_mwh_f;
}

/* ==========================================================================
 * 运行期自检(2026-11-02): 用 **电流 × 转速** 判定"没接电机/卡泵/启动失败"
 *
 * 现场问题: 泵上报 current=0.02 A / rpm=649 / running_status=2, 现场一眼
 * 看不出"根本没接电机" —— 因为老逻辑只判 rpm>0 就是"运行中"。
 *
 * 三个判定互斥, 各自对应一种物理原因:
 *   0x10 没接电机 : 有指令、芯片已接受非零功率, 但电流几乎为 0
 *                   (电机没接 / 线圈开路 / 驱动没真正带载), 不管转速
 *   0x20 卡泵     : 电流很大但转速很低(机械卡死 / 负载过重)
 *   0x80 启动失败 : 有电流但一直不转(启动不起来)
 *
 * ★ 这些是**运行期现象**, 不是锁存: 条件消失或停机就自动清掉,
 *   不需要人工 `pump clear`; 但 running_status 会立刻变成"保护(10)",
 *   现场在云端就能看到"这台泵没接电机"。
 * ========================================================================== */
typedef struct {
    uint32_t no_motor_ms;   /* "电流几乎为 0" 持续时长 */
    uint32_t stall_ms;      /* "大电流低转速" 持续时长 */
    uint32_t start_ms;      /* "有电流但不转" 持续时长 */
    uint32_t last_ms;       /* 上一次判定时刻 */
    uint32_t diag_ms;       /* 上一次打印自检诊断的时刻(2026-11-06) */
    uint8_t  self_fault;    /* 本次判出的故障位 */
} pump_selfcheck_t;

static pump_selfcheck_t pump_self[2];

/* ★ 2026-11-17: 这台泵是否**曾经**应答过。
 *   从来没应答过(单泵机型 / 驱动不在位) -> 不报通信超时, 否则云端一直显示 64。
 *   应答过后来失联的泵仍然要报。 */
static uint8_t pump_seen[2];

#define PUMP_IDLE_POLL_MS 3000U   /* 空闲时的状态巡检周期 */

static void pump_selfcheck_update(unsigned index, const pump_status_t *value,
                                   uint8_t commanded_percent, uint32_t now_ms)
{
    pump_selfcheck_t *sc = &pump_self[index];
    float volt = 0.0f;
    float cur = 0.0f;
    uint32_t dt = 0U;
    uint8_t fault = 0U;
    uint8_t prev = sc->self_fault;

    if (sc->last_ms != 0U) {
        dt = now_ms - sc->last_ms;
        /* 反馈间隔异常(刚恢复/刚上电)不要把时间一次性算进去 */
        if (dt > PUMP_FEEDBACK_MAX_DT_MS) {
            dt = PUMP_FEEDBACK_MAX_DT_MS;
        }
    }
    sc->last_ms = now_ms;

    /* 停机: 全部清零(停机后不该继续挂着"没接电机") */
    if (commanded_percent == 0U) {
        sc->no_motor_ms = 0U;
        sc->stall_ms = 0U;
        sc->start_ms = 0U;
        sc->self_fault = 0U;
        return;
    }
    /* ★ 2026-11-06: 有命令但本帧没有反馈(通讯抖了一下) -> **冻结**累加器, 不清零。
     *   以前这里和"停机"共用一条清零路径, 现场偶发通讯错误(间隔小于确认时长)
     *   会把 no_motor_ms 反复打回 0, 表现就是"电流一直 0.02 A 却永远不报 0x10"。 */
    if ((value->feedback_valid == 0U) || (value->acknowledged_percent == 0U)) {
        return;
    }

    pump_decode_vi(value->voltage_current_raw, &volt, &cur);

    /* ★ 诊断(2026-11-06): 运行中每 5 s 打一行自检输入。
     *   现场再遇到"电流 0.02 A 却不报未接电机", 看 cmd/ack/fb 和累计毫秒就能定位:
     *     cmd=0            -> 根本没下发非零功率, 自检按设计不判定
     *     ack=0            -> 写命令还没被芯片确认
     *     fb=0             -> 本帧没有反馈
     *     low < 10000      -> 确实还没到 10 s 确认窗口(说明中间被清过, 现在不会了) */
    if ((now_ms - sc->diag_ms) >= 5000U) {
        sc->diag_ms = now_ms;
        rt_kprintf("[FU6866] pump%u sc: cmd=%u ack=%u fb=%u I=%u mA rpm=%u low=%u ms\r\n",
                   index + 1U, (unsigned)commanded_percent,
                   (unsigned)value->acknowledged_percent,
                   (unsigned)value->feedback_valid,
                   (unsigned)((cur * 1000.0f) + 0.5f),
                   (unsigned)value->rpm, (unsigned)sc->no_motor_ms);
    }

    /* 1) 没接电机: 电流几乎为 0(转速多少都算 —— 真接了电机不可能没电流) */
    if (cur < PUMP_NO_MOTOR_I_MAX_A) {
        sc->no_motor_ms += dt;
        if (sc->no_motor_ms >= PUMP_NO_MOTOR_CONFIRM_MS) {
            fault |= PUMP_FAULT_NO_MOTOR;
        }
    } else {
        sc->no_motor_ms = 0U;
    }

    /* 2) 卡泵: 电流很大但转速很低 */
    if ((cur > PUMP_STALL_I_MIN_A) && (value->rpm < PUMP_STALL_RPM_MAX)) {
        sc->stall_ms += dt;
        if (sc->stall_ms >= PUMP_STALL_CONFIRM_MS) {
            fault |= PUMP_FAULT_STALL;
        }
    } else {
        sc->stall_ms = 0U;
    }

    /* 3) 启动失败: 有电流却一直不转 */
    if ((value->rpm == 0U) && (cur >= PUMP_NO_MOTOR_I_MAX_A)) {
        sc->start_ms += dt;
        if (sc->start_ms >= PUMP_START_FAIL_MS) {
            fault |= PUMP_FAULT_START_FAILED;
        }
    } else {
        sc->start_ms = 0U;
    }

    sc->self_fault = fault;
    if (fault != prev) {
        /* ⚠ rt_kprintf 不支持 %f: 电流/电压一律转成整数毫安/毫伏 */
        rt_kprintf("[FU6866] pump%u self-check fault 0x%02X -> 0x%02X "
                   "(rpm=%u I=%u mA U=%u mV)\r\n",
                   index + 1U, (unsigned)prev, (unsigned)fault,
                   (unsigned)value->rpm,
                   (unsigned)((cur * 1000.0f) + 0.5f),
                   (unsigned)((volt * 1000.0f) + 0.5f));
    }
}

/* 故障位: FU6866Q 自检位(欠压/过压/空转) + 我们这一侧的通信/锁存 */
static uint8_t pump_fault_bits(const pump_status_t *st)
{
    uint8_t fault = 0U;

    /* FU6866Q 反馈 0x0002 的低 3 位: bit1=欠压 bit2=过压 bit3=空转 */
    fault |= (uint8_t)(st->chip_fault & 0x000EU);
    /* ★ 运行期自检(没接电机/卡泵/启动失败) */
    fault |= st->self_fault;
    /* 通信: 芯片没应答(-3)/已掉线 */
    /* ★ 2026-11-17: 只看"确实失败过"(last_error < 0)。
     *   以前还判 online==0, 而空闲的泵根本不会被巡检 -> 恒报 64。
     *   从来没应答过的泵(last_error 仍为 0)不算故障。 */
    if (st->last_error < 0) {
        fault |= PUMP_FAULT_COMM_TIMEOUT;
    }
    if (st->fault_degraded != 0U) {
        fault |= PUMP_FAULT_COMM_TIMEOUT;
    }
    /* 硬锁存 = 芯片故障或 Modbus 异常码, 设备已停摆, 需人工 clear */
    if (st->fault_latched != 0U) {
        fault |= PUMP_FAULT_START_FAILED;
    }
    return fault;
}

/* 运行状态(与 fishFullDevice 的 pump_state 一致)
 *   0=停止 1=启动中 2=运行中 10=保护 */
static uint8_t pump_running_status(const pump_status_t *st, uint8_t fault,
                                    uint32_t now_ms, const pump_meter_t *meter)
{
    if ((st->fault_latched != 0U) || (st->fault_degraded != 0U) || (fault != 0U)) {
        return PUMP_RUN_PROTECT;
    }
    if (st->requested_percent == 0U) {
        return PUMP_RUN_IDLE;
    }
    if (st->acknowledged_percent > 0U) {
        /* 芯片已经接受了非零功率 */
        if ((st->feedback_valid != 0U) && (st->rpm > 0U)) {
            return PUMP_RUN_RUNNING;
        }
        if ((uint32_t)(now_ms - meter->acked_at) < PUMP_STARTING_TIMEOUT_MS) {
            return PUMP_RUN_STARTING;
        }
        /* 给了非零功率但一直不转 -> 当成保护(负载/驱动有问题) */
        return PUMP_RUN_PROTECT;
    }
    /* 还没握手成功(5 秒回水阀延时 / 等 0 命令 ACK) */
    if ((uint32_t)(now_ms - meter->request_at) < PUMP_HANDSHAKE_TIMEOUT_MS) {
        return PUMP_RUN_STARTING;
    }
    return PUMP_RUN_PROTECT;
}

int pump_get_report(unsigned pump_number, pump_report_t *out)
{
    pump_status_t st;
    pump_meter_t *meter;
    uint8_t fault;
    uint8_t running;
    uint32_t now_ms;

    if ((out == RT_NULL) || (pump_number < 1U) || (pump_number > 2U)) {
        return -RT_EINVAL;
    }
    pump_get_status(pump_number, &st);
    meter = &pump_meter[pump_number - 1U];
    now_ms = HAL_GetTick();

    fault = pump_fault_bits(&st);
    running = pump_running_status(&st, fault, now_ms, meter);

    out->voltage = 0.0f;
    out->current = 0.0f;
    out->rpm = 0U;
    if (st.feedback_valid != 0U) {
        pump_decode_vi(st.voltage_current_raw, &out->voltage, &out->current);
        out->rpm = st.rpm;
    }
    out->target_power = st.requested_percent;
    out->running_status = running;
    out->fault = fault;
    out->kwh = (double)meter->energy_mwh_i / 1.0e6;
    out->running_time = (uint32_t)(meter->run_ms / 1000ULL);
    return RT_EOK;
}

/* 上报: 两个 struct 属性一条 JSON.
 *   {"pump_status":{...},"wave_status":{...}} */
static void pump_report_to_cloud(void)
{
    static char payload[512];
    uint8_t index;
    int offset;
    int written;

    offset = snprintf(payload, sizeof(payload), "{");
    if ((offset < 0) || ((size_t)offset >= sizeof(payload))) {
        return;
    }
    for (index = 0U; index < 2U; index++) {
        pump_report_t report;
        if (pump_get_report((unsigned)index + 1U, &report) != RT_EOK) {
            continue;
        }
        written = snprintf(&payload[offset], sizeof(payload) - (size_t)offset,
                           "%s\"%s\":{\"voltage\":%.2f,\"current\":%.2f,\"rpm\":%u,"
                           "\"target_power\":%u,\"running_status\":%u,\"fault\":%u,"
                           "\"KWH\":%.6f,\"running_time\":%u}",
                           (index == 0U) ? "" : ",",
                           (index == 0U) ? "pump_status" : "wave_status",
                           report.voltage, report.current, (unsigned)report.rpm,
                           (unsigned)report.target_power, (unsigned)report.running_status,
                           (unsigned)report.fault, report.kwh,
                           (unsigned)report.running_time);
        if (written < 0) {
            return;
        }
        offset += written;
        if ((size_t)offset >= sizeof(payload)) {
            return;
        }
    }
    {
        int tail = snprintf(&payload[offset], sizeof(payload) - (size_t)offset, "}");
        if ((tail < 0) || ((size_t)(offset + tail) >= sizeof(payload))) {
            return;
        }
    }
    Aliyun_Property_Reported(payload);
}

/* 两台泵 (running_status, fault) 的签名: 任一台状态/故障位变化 -> 立即补报。
 * ★ 降频到 300 s 后必须这样, 否则"刚启动/刚停机/刚报故障"最多晚 5 分钟上云。 */
static uint32_t pump_status_signature(void)
{
    uint32_t sig = 0U;
    uint8_t i;

    for (i = 0U; i < 2U; i++) {
        pump_report_t r;
        if (pump_get_report((unsigned)i + 1U, &r) != RT_EOK) {
            continue;
        }
        sig |= ((uint32_t)(r.running_status & 0xFFU)) << (i * 16U);
        sig |= ((uint32_t)(r.fault & 0xFFU)) << (i * 16U + 8U);
    }
    return sig;
}

/* ★ 2026-11-06: 把泵的故障位翻译成"器件 + 毛病"上报(见 work_stage.h)。
 *   例: pump1 未接电机 -> 107; pump1 通讯失败 -> 103; pump2 卡泵 -> 208。
 *   只在故障掩码变化时上报, 不会刷屏。 */
static void pump_fault_dispatch(unsigned index)
{
    static uint8_t last_fault[2] = {0xFFU, 0xFFU};
    pump_status_t st;
    uint8_t fault;
    work_device_t dev = (index == 0U) ? WORK_DEV_CIRC_PUMP : WORK_DEV_WAVE_PUMP;

    (void)pump_get_status((unsigned)index + 1U, &st);
    fault = pump_fault_bits(&st);
    if (fault == last_fault[index]) {
        return;
    }
    last_fault[index] = fault;
    if (fault == 0U) {
        work_fault_clear(dev);
        return;
    }
    if ((fault & PUMP_FAULT_COMM_TIMEOUT) != 0U) {
        work_fault_report(dev, WORK_PROB_COMM);
    } else if ((fault & PUMP_FAULT_NO_MOTOR) != 0U) {
        work_fault_report(dev, WORK_PROB_NO_MOTOR);
    } else if ((fault & PUMP_FAULT_STALL) != 0U) {
        work_fault_report(dev, WORK_PROB_STALL);
    } else if ((fault & PUMP_FAULT_START_FAILED) != 0U) {
        work_fault_report(dev, WORK_PROB_START_FAIL);
    } else if ((fault & PUMP_FAULT_DRY_RUN) != 0U) {
        work_fault_report(dev, WORK_PROB_DRY_RUN);
    } else if ((fault & PUMP_FAULT_OVERVOLTAGE) != 0U) {
        work_fault_report(dev, WORK_PROB_OVER_VOLT);
    } else if ((fault & PUMP_FAULT_UNDERVOLTAGE) != 0U) {
        work_fault_report(dev, WORK_PROB_UNDER_VOLT);
    }
}

/* 空闲巡检结果发布: 成功则刷新真实状态; 失败只对"曾经应答过"的泵标离线。 */
static void pump_idle_publish(unsigned index, int ret, const uint16_t *regs, uint32_t now)
{
    pump_status_t v;
    rt_base_t key;

    key = rt_hw_interrupt_disable();
    v = status[index];
    rt_hw_interrupt_enable(key);

    if (ret == FU_OK) {
        pump_seen[index] = 1U;
        v.online = 1U;
        v.rpm = regs[0];
        v.voltage_current_raw = regs[1];
        v.chip_fault = regs[2];
        v.feedback_valid = 1U;
        v.last_feedback_ms = now;
        v.last_error = 0;
    } else if (pump_seen[index] != 0U) {
        v.online = 0U;
        v.feedback_valid = 0U;
        v.last_error = ret;
    } else {
        return;     /* 从没应答过: 保持"未检测", 不报通信故障 */
    }
    publish_status(index, &v);
    pump_fault_dispatch(index);
}

static void PUMP_entry(void *parameter)
{
    uint8_t targets[2], previous1 = 0, powered = 0, initialized[2] = {0, 0};
    uint8_t errors[2] = {0, 0};
    uint32_t valve_at = 0, power_at = 0, query_at[2] = {0, 0}, probe_at = 0;
    uint32_t idle_poll_at = 0;
    uint32_t last_report = 0;
    uint32_t last_status_sig = 0xFFFFFFFFU;
    unsigned i;
    rt_base_t key;
    (void)parameter;
    power_enable(1);
    Back_water_Down;
    for (;;) {
        uint32_t now = HAL_GetTick();
        key = rt_hw_interrupt_disable();
        targets[0] = effective_request(0, now); targets[1] = requested[1];
        rt_hw_interrupt_enable(key);
        /* ★ 时间锚点跟踪必须在循环顶部: 泵没通电/被锁存时也要知道
        *   "请求什么时候来的", 否则状态判定会拿旧锚点算超时. */
        for (i = 0; i < 2; ++i) {
            uint8_t acked_now;
            key = rt_hw_interrupt_disable();
            acked_now = status[i].acknowledged_percent;
            rt_hw_interrupt_enable(key);
            pump_meter_track(i, targets[i], acked_now, now);
        }
        /* ★ 上报必须放在**所有 continue 之前**: 泵不跑的时候(常态)也要报"停止",
         *   放到后面的话 !powered 那条 continue 会把上报永远跳过. */
        {
            uint32_t sig = pump_status_signature();
            if ((sig != last_status_sig) ||
                ((uint32_t)(now - last_report) >= PUMP_REPORT_MS)) {
                last_status_sig = sig;
                last_report = now;
                pump_report_to_cloud();
            }
        }
        if (fault_latched) {
             powered = 0;
            initialized[0] = initialized[1] = 0;
            previous1 = 0;
            rt_thread_mdelay(20);
            continue;
        }
        if (fault_degraded) {
            /* ★ 软降级: 桥臂保持断开, 但**继续低频探测**; 一旦通信恢复自动放行.
             *   (原来这里直接永久静默, 现场必须手动 clear 才能再试) */
            uint16_t probe_regs[3];
            uint8_t probe_exception = 0;
            int recovered = 0;
            
            powered = 0;
            Back_water_Down;
            if ((uint32_t)(now - probe_at) >= PUMP_PROBE_MS) {
                probe_at = now;
                /* 低频探测两个固定口, 通了就自动恢复 */
                for (i = 0; i < 2; ++i) {
                    if (exchange(i, 0, 1, probe_regs, &probe_exception) == FU_OK) {
                        recovered = 1;
                    }
                }
                if (recovered) {
                    fault_degraded = 0;
                    initialized[0] = initialized[1] = 0;
                    errors[0] = errors[1] = 0;
                    previous1 = 0;
                    rt_kprintf("[FU6866] link recovered; pumps released\r\n");
                }
            }
            rt_thread_mdelay(20);
            continue;
        }
        if (targets[0] && !previous1) { Back_water_UP; valve_at = now; }
        previous1 = targets[0];
        if ((targets[0] || targets[1]) && !powered) {
            power_enable(1); powered = 1; power_at = now;
            initialized[0] = initialized[1] = 0;
            errors[0] = errors[1] = 0;
        }
        if (!powered) {
            Back_water_Down;
            /* ★ 2026-11-17: 空闲也要巡检一次(只读), 否则 online 永远是 0,
             *   云端会一直显示通信超时 64。失败不计入 errors[], 不触发降级。 */
            if ((uint32_t)(now - idle_poll_at) >= PUMP_IDLE_POLL_MS) {
                uint16_t idle_regs[3];
                uint8_t idle_ex = 0;
                int idle_ret;
                idle_poll_at = now;
                for (i = 0; i < 2; ++i) {
                    idle_ex = 0;
                    idle_ret = exchange(i, 0, 1, idle_regs, &idle_ex);
                    pump_idle_publish(i, idle_ret, idle_regs, now);
                }
            }
            rt_thread_mdelay(20);
            continue;
        }
        /* Allow FU power-up; never write a nonzero command before stop ACK. */
        if ((uint32_t)(now - power_at) < 500) { rt_thread_mdelay(20); continue; }
        for (i = 0; i < 2; ++i) {
            pump_status_t value;
            uint8_t desired, exception = 0;
            uint16_t regs[3];
            int ret, read;
            uint32_t transaction_at = HAL_GetTick();
            key = rt_hw_interrupt_disable();
            value = status[i];
            desired = effective_request(i, transaction_at);
            rt_hw_interrupt_enable(key);
            if (!initialized[i] || (i == 0 && (uint32_t)(transaction_at - valve_at) < 5000)) desired = 0;
            read = initialized[i] && value.command_valid && value.acknowledged_percent == desired;
            if (read && (uint32_t)(transaction_at - query_at[i]) < 500) continue;
            /* ★ 真正的一次 Modbus 收发: 写=下发功率指令, 读=取回反馈 */
            ret = exchange(i, desired, read, regs, &exception);
            value.last_error = ret;
            value.exception_code = exception;
            if (ret == FU_OK) {
                errors[i] = 0;
                pump_seen[i] = 1U;
                if (read) {
                    uint32_t feedback_now = HAL_GetTick();
                    uint32_t feedback_dt = 0U;
                    if (value.last_feedback_ms != 0U) {
                        feedback_dt = feedback_now - value.last_feedback_ms;
                        /* 停机很久之后的第一帧不能把几小时的时长一次性算进去 */
                        if (feedback_dt > PUMP_FEEDBACK_MAX_DT_MS) {
                            feedback_dt = PUMP_FEEDBACK_MAX_DT_MS;
                        }
                    }
                    value.rpm = regs[0];
                    value.voltage_current_raw = regs[1];
                    value.chip_fault = regs[2];
                    value.last_feedback_ms = feedback_now;
                    value.feedback_valid = 1;
                    query_at[i] = feedback_now;
                    /* ★ 累计运行时间/耗电(只有真转起来才累加) */
                    pump_accumulate(i, feedback_dt, &value);
                    /* ★ 运行期自检: 没接电机 / 卡泵 / 启动失败 */
                    pump_selfcheck_update(i, &value, desired, feedback_now);
                    value.self_fault = pump_self[i].self_fault;
                } else {
                    value.acknowledged_percent = desired;
                    value.command_valid = 1;
                    initialized[i] = 1;
                }
                value.online = 1;
            } else {
                value.online = 0;
                value.feedback_valid = 0;
                if (!read) value.command_valid = 0;
                ++errors[i];
            }
            publish_status(i, &value);
            pump_fault_dispatch(i);
            /* ★ 故障分级(2026-10-30): 只有"芯片明确报故障"和"Modbus 异常码"
             *   才硬锁存(需人工确认); 纯通讯超时降级重试, 链路恢复后自动继续. */
            if (ret == FU_EXCEPTION || (read && ret == FU_OK && value.chip_fault)) {
                trip(i, ret != FU_OK ? ret : -4);
                break;
            }
            if (errors[i] >= 3) {
                degrade(i, ret);
                break;
            }
        }
        if (!fault_latched) {
            key = rt_hw_interrupt_disable();
            targets[0] = effective_request(0, HAL_GetTick()); targets[1] = requested[1];
            rt_hw_interrupt_enable(key);
            if (!targets[0] && initialized[0] && status[0].command_valid && !status[0].acknowledged_percent)
                Back_water_Down;
            if (!targets[0] && !targets[1] && initialized[0] && initialized[1] &&
                status[0].command_valid && status[1].command_valid &&
                !status[0].acknowledged_percent && !status[1].acknowledged_percent) {
                powered = 0;
                key = rt_hw_interrupt_disable();
                status[0].online = status[1].online = 0;
                status[0].feedback_valid = status[1].feedback_valid = 0;
                rt_hw_interrupt_enable(key);
            }
        }
        rt_thread_mdelay(20);
    }
}

int pump_init(void)
{
    rt_thread_t thread;

    /* 原型: rt_err_t rt_mutex_init(rt_mutex_t, const char*, rt_uint8_t) */
    rt_mutex_init(&port_lock, "pumpuart", RT_IPC_FLAG_FIFO);

    thread = rt_thread_create("PUMP", PUMP_entry, RT_NULL,
                            PUMP_STACK_SIZE, PUMP_PRIORITY, PUMP_TIMESLICE);
    if (!thread) return -RT_ENOMEM;
    return rt_thread_startup(thread);
}
INIT_APP_EXPORT(pump_init);

/* ★ 端口自检: 依次在两个固定口上发一帧"读反馈", 看谁有应答。
 *   (不是"换泵口"——泵口固定, 这里只是诊断哪台泵的链路通) */
static void pump_scan_ports(void)
{
    unsigned i;

    for (i = 0U; i < PUMP_PORT_COUNT; ++i) {
        uint16_t regs[3];
        uint8_t exception = 0;
        int ret;

        rt_mutex_take(&port_lock, RT_WAITING_FOREVER);
        ret = exchange_on_port((uint8_t)i, 0U, 1, regs, &exception);
        rt_mutex_release(&port_lock);
        if (ret == FU_OK) {
            rt_kprintf("scan pump%u: ANSWER rpm=%u rawVI=%04x fault=%04x\r\n",
                       i + 1U, (unsigned)regs[0],
                       (unsigned)regs[1], (unsigned)regs[2]);
        } else {
            rt_kprintf("scan pump%u: no answer (err=%d)\r\n", i + 1U, ret);
        }
    }
}

void pump(int argc, char **argv)
{
    unsigned i;
    /* 硬锁存(芯片故障/Modbus 异常码)只能人工确认后清除 */
    if (argc == 2 && !strcmp(argv[1], "clear")) {
        rt_kprintf("clear=%d\n", pump_clear_fault()); return;
    }
    if (argc == 2 && !strcmp(argv[1], "scan")) {
        pump_scan_ports(); return;
    }
    if (argc == 3) {
        long number = strtol(argv[1], RT_NULL, 10);
        long power = strtol(argv[2], RT_NULL, 10);
        if (power < 0 || power > 1000 || number < 1 || number > 2) {
            rt_kprintf("usage: pump [1|2 power(0..1000)] | clear | scan\r\n");
            return;
        }
        request((unsigned)number - 1, (uint16_t)power);
    }
    for (i = 1; i <= 2; ++i) {
        pump_status_t v;
        pump_get_status(i, &v);
        rt_kprintf("pump%u request=%u ack=%u(valid=%u) online=%u rpm=%u feedback=%u rawVI=%04x fault=%04x err=%d exception=%u latch=%u degraded=%u\n",
            i, v.requested_percent, v.acknowledged_percent, v.command_valid, v.online,
            v.rpm, v.feedback_valid, v.voltage_current_raw, v.chip_fault, v.last_error,
            v.exception_code, v.fault_latched, v.fault_degraded);
        {
            pump_report_t r;
            if (pump_get_report(i, &r) == RT_EOK) {
                /* ⚠ rt_kprintf **不支持 %f**: RT-Thread 的 rt_vsnprintf 只有整数分支,
                 *   遇到 'f' 走 default —— 原样打印 "%f" 而且**不消费这个参数**,
                 *   后面的变参会整体错位. 浮点先用 snprintf 转成字符串再打. */
                char line[144];
                snprintf(line, sizeof(line),
                         "pump%u report: U=%.2fV I=%.2fA rpm=%u target=%u%% run=%u "
                         "fault=0x%02X KWH=%.6f time=%us",
                         i, r.voltage, r.current, (unsigned)r.rpm,
                         (unsigned)r.target_power, (unsigned)r.running_status,
                         (unsigned)r.fault, r.kwh, (unsigned)r.running_time);
                rt_kprintf("%s\r\n", line);
            }
        }
    }
}
MSH_CMD_EXPORT(pump, FU6866 status and control);
