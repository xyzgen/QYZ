#ifndef __PUMP_H
#define __PUMP_H
#include "main.h"
#define PUMP_PRIORITY 15
#define PUMP_STACK_SIZE 1536
#define PUMP_TIMESLICE 10
/* ★ 软降级状态下的探测周期(ms, 2026-10-30): 通讯恢复后多久能发现并自动恢复 */
#define PUMP_PROBE_MS 1000U
typedef struct {
    uint8_t requested_percent, acknowledged_percent, command_valid;
    /* ★ fault_latched = 硬锁存(芯片故障/Modbus 异常码), 需人工 `pump clear`
     *   fault_degraded = 软降级(纯通讯超时), 停机但仍在低频重试, 通了自动恢复 */
    uint8_t online, feedback_valid, exception_code, fault_latched, fault_degraded;
    /* ★ 运行期自检判出的故障位(0x10 没接电机 / 0x20 卡泵 / 0x80 启动失败)。
     *   它是"现象"不是"锁存": 条件消失或停机就自动清掉, 不需要人工 clear。 */
    uint8_t self_fault;
    uint16_t rpm, voltage_current_raw, chip_fault;
    uint32_t last_feedback_ms;
    int last_error;
} pump_status_t;

/* ★ 上云用的泵状态(结构体上报, 2026-10-31)
 *   循环泵(pump1) -> 属性 pump_status, 造浪泵(pump2) -> 属性 wave_status
 *   两个属性的子字段完全一样:
 *     voltage / current / rpm / target_power / running_status / fault / KWH / running_time
 *   ⚠ 子属性名大小写敏感: "KWH" 必须是大写, 建成 "kwh" 等于没建 -> 整条上报被云端拒收. */
typedef struct {
    float    voltage;        /* V */
    float    current;        /* A */
    uint16_t rpm;            /* 实际转速 */
    uint8_t  target_power;   /* 目标功率 0~100 (%) */
    uint8_t  running_status; /* 0=停止 1=启动中 2=运行中 10=保护 */
    uint8_t  fault;          /* 故障位掩码, 见下面的 PUMP_FAULT_* */
    double   kwh;            /* 累计耗电 (kWh) */
    uint32_t running_time;   /* 累计运行时长 (秒) */
} pump_report_t;

/* 故障位(与 fishFullDevice 的 pump_fault 位图一致) */
#define PUMP_FAULT_UNDERVOLTAGE  0x02U   /* 欠压 */
#define PUMP_FAULT_OVERVOLTAGE   0x04U   /* 过压 */
#define PUMP_FAULT_DRY_RUN       0x08U   /* 空转 */
#define PUMP_FAULT_NO_MOTOR      0x10U   /* 没接电机 */
#define PUMP_FAULT_STALL         0x20U   /* 卡泵 */
#define PUMP_FAULT_COMM_TIMEOUT  0x40U   /* 通信超时/芯片无应答 */
#define PUMP_FAULT_START_FAILED  0x80U   /* 启动失败/已硬锁存 */

/* ★ 运行期自检阈值(2026-11-02)
 *
 *   现场问题: 泵"电流几乎为 0 却报运行中" —— 之前只判 rpm>0 就给
 *   running_status=2, 所以"根本没接电机"这种状态在现场完全看不出来。
 *   ⇒ 必须用 **电流 × 转速** 交叉判定, 三个判定互斥:
 *       0x10 没接电机 : 有指令、芯片已接受, 但电流几乎为 0(电机没接/线圈开路)
 *       0x20 卡泵     : 电流很大但转速很低(机械卡死/负载过重)
 *       0x80 启动失败 : 有电流但一直不转(启动不起来)
 *
 *   ⚠ 这些阈值必须按实际水泵标定:
 *     FU6866Q 电流寄存器精度 0.02 A/LSB, 0.05 A 相当于 2.5 LSB ——
 *     小功率档/小水泵的正常电流可能落进这个死区, 现场要复核。 */
#define PUMP_NO_MOTOR_I_MAX_A     0.05f   /* 电流低于此值 = 几乎没电流 */
#define PUMP_NO_MOTOR_CONFIRM_MS  10000U  /* 持续 10 s 才判定(避开启动瞬间) */
#define PUMP_STALL_I_MIN_A         2.5f    /* 电流高于此值 */
#define PUMP_STALL_RPM_MAX         100U    /* 且转速低于此值 = 卡泵 */
#define PUMP_STALL_CONFIRM_MS      2000U   /* 持续 2 s */
#define PUMP_START_FAIL_MS         5000U   /* 有电流却不转 5 s = 启动失败 */

/* 运行状态(与 fishFullDevice 的 pump_state 一致) */
#define PUMP_RUN_IDLE      0U
#define PUMP_RUN_STARTING  1U
#define PUMP_RUN_RUNNING   2U
#define PUMP_RUN_PROTECT   10U

/* 上报周期(ms)
 * ★ 2026-10-31 用户反馈"上报太频繁" -> 10 s -> **60 s**.
 *   一条上报在平台侧会拆成 pump_status / wave_status 两条记录,
 *   而泵常态是不跑的(报文内容一直不变), 短周期纯属刷屏 + 白耗流量。 */
#define PUMP_REPORT_MS 300000U

int pump_get_report(unsigned pump_number, pump_report_t *out);
void ctrl_pump1_power(uint16_t power);
void ctrl_pump2_power(uint16_t power);
void pump1(uint16_t power);
void pump2(uint16_t power);
void CirPump_StartProtect(uint32_t seconds);
int pump_get_status(unsigned pump_number, pump_status_t *out);
int pump_clear_fault(void);
#endif
