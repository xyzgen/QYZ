#ifndef __DC_CURRENT_H
#define __DC_CURRENT_H

#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "rtthread.h"

/* ==========================================================================
 * QYZ4.0 新板 DC 口电流监测
 *
 * 硬件 (hardware/new_board.net, 已用 tools/netquery/probe_iadc.py 逐脚核对):
 *   每路 DC 输出 (JDn_OUT) 串一只 RE1206F1R005 分流电阻 (5 mΩ),
 *   再由 INA180A2IDBVR (增益 50 V/V) 做高边采样, 输出经 100nF 滤波直连
 *   STM32 ADC 引脚 (24V_IADCx 网络, 板上**无上拉/无偏置网络** ——
 *   网表里 24V_IADCx 只有 INA180-OUT + 滤波电容 + MCU 引脚三个成员)。
 *   ★ 9 路**完全同构**: 全部 INA180A2IDBVR + 全部 RE1206F1R005(5 mΩ)。
 *
 * 标称换算(网表推导):  I = V_out / (增益 50 × 分流 0.005Ω) = raw × 3.223 mA
 *                       满量程 4095 -> 13.2 A
 * ★ **实际用的是现场标定值**: 增益 25 -> raw × 1.61 mA, 满量程 6.6 A
 *   (见下面 DC_CURRENT_INA180_GAIN 的说明: 现场实测 125 mV/A 的读数接近仪表值)
 *
 * 通道与 ADC 实例的对应关系 (STM32F429 ADC 通道分布决定, 见 Core/Src/adc.c):
 *   ADC3 只能覆盖 PA0/PA1/PF6~PF10; PA5~PA7/PB0/PB1/PC4/PC5 只能走 ADC1/ADC2,
 *   而 ADC1 已被 PH/NTC 占用, 故这 3 路走 ADC2。
 *
 * ★ 2026-10-31 上报改成**结构体**(参考 D:\Espressif\fishFullDevice\FishV4.0Desktop
 *   的 Task/task_sensor/sensor_task.h):
 *   每路一个 struct 属性 DC1_status ... DC9_status, 结构体里两个子属性:
 *       current = 电流(A), status = 状态码(5 态, 见 dc_status_t)
 *   上报样例: {"DC1_status":{"current":0.35,"status":2}, ...}
 *   网关(ESP32-S3)那边不用改 —— 它把 STM32 给的 params JSON 原样拼进信封。
 *
 * ★★ 2026-10-31: 上报语义 = **负载电流(峰值语义)**, 不是 DC 平均值
 *
 *   【为什么】24V 负载是斩波/PWM 驱动的(杀菌灯用电子镇流器, LED 板用 PWM 调光):
 *     通道里的电流不是恒定的, 而是"导通时 ~0.30 A, 断开通"的一串脉冲。
 *     - **DC 平均值**(串在回路上量的) = 0.16~0.18 A  ← "这一路平均带多大电流"
 *     - **峰值/导通值**             = 0.28~0.30 A  ← "负载(灯)的工作电流"
 *     现场要的、灯具/驱动器面板显示的, 就是**导通值**。
 *
 *   【参考工程怎么做的】(用户指定参考 D:\Espressif\led_board)
 *     led_board 的实测标定: Vout(V) = 0.148 × I(A) - 0.006, 注释写"等效增益 29.6"。
 *       ★ 29.6 = 50 × 0.592 —— 那个 0.592 正是**负载的占空比**!
 *         也就是说 led_board 的 k 标定的就是**导通电流**(DC 平均电压 ÷ 占空比),
 *         而不是 DC 平均电流。它报出来的"电流"= 灯的工作电流。
 *     FishV4.0Desktop(同产品线): CURRENT_A_PER_COUNT = {0.00755, 0.00755,
 *       0.00161, 0.00161} —— **同一块板上四路系数差 4.7 倍**, 因为每路的
 *       占空比/采样链都不同; 其注释明写:
 *         "k 一律用实测电流定, 不依赖标称电路"
 *       ⇒ 说明**不能把别的板的常数抄过来**: 那些常数里含了各自负载的占空比。
 *       我们这块板自己的占空比只能从自己的采样里量(见 duty 诊断)。
 *
 *   【所以本板怎么做】不抄常数, 改成**直接测出负载电流**:
 *     上报的 current = 采样窗口内**最高 4 个样本的平均**(峰值/导通平台高度)。
 *     - 用单个最大值: 一颗 ADC 毛刺就能把上报值顶飞
 *     - top4 平均: 抗单点毛刺, 又代表"导通平台的真实高度"
 *     - 对 DC 负载(泵/阀), 峰值 ≈ 平均值, 语义自动退化成"直流电流", 不失真
 *     ⇒ 一次改完, 换负载也不用重标定。
 *
 *   【采样必须够快】要抓到"导通平台", 采样率必须远高于负载的斩波频率,
 *     否则窗口里根本没有导通样本, 峰值会严重偏小(现场 10 ms 采样时
 *     只能读到 0.30 A 的瞬时最大值, 500 ms 平均却只有 0.18 A, 就是这个原因)。
 *     ⇒ 采样 1~2 ms 一次(带随机抖动, 防与斩波周期拍频)。
 * ========================================================================== */

#define DC_CURRENT_ADC_FULL_SCALE   4095.0f
#define DC_CURRENT_VREF             3.3f
#define DC_CURRENT_SHUNT_OHMS       0.005f
/* ★ 网表实测(hardware/new_board.net, tools/netquery/probe_dc_chain_table.py):
 *   9 路全部是 INA180A2IDBVR(增益 50 V/V) + **单颗** RE1206F1R005(5 mΩ),
 *   Kelvin 抽头 1 kΩ, 输出经 100 nF 直接进 MCU ADC(无偏置网络、无分压)。
 *   ⇒ 网表推导的灵敏度是 250 mV/A; 但**现场实测以 125 mV/A 为准**
 *     (见下面 DC_CURRENT_INA180_GAIN 的说明: 现场读数接近仪表实际值)。 */
/* ★★ 换算增益: **现场标定值, 以实际为准**(2026-11-03 用户明确要求)
 *
 *   有效灵敏度 = 25 × 5 mΩ × 1000 = **125 mV/A**(满量程 4095 → 6.6 A, 1 LSB ≈ 1.6 mA)
 *
 *   【为什么不是网表推导的 250】网表(hardware/new_board.net,
 *   tools/netquery/probe_dc_chain_table.py)显示 9 路都是 INA180A2IDBVR(增益 50)
 *   + 单颗 RE1206F1R005(5 mΩ), 推导应为 250 mV/A。但**现场实测**:
 *   接 35 W / 7 W 设备时, 用 125 mV/A 读出的数值**接近仪表实际值**,
 *   用 250 mV/A 读出的值偏大一倍 ⇒ **以现场实测为准**(用户 2026-11-03 决定)。
 *   ★ 网表推导与现场/实物差 2 倍, 原因**尚未查清**, 两种可能:
 *       (1) 板上实物与网表不一致(实际分流/增益不同);
 *       (2) 语义差: 固件上报的是**峰值**(斩波导通平台), 现场仪表量的是
 *           DC 平均值, 占空比 ≈ 0.5 时两者正好差 2 倍。
 *     ⇒ 复测方法(随时可做): `dc mv <ch>` 读空载/带载两次, 用
 *       (mv₁-mv₀)/I(A) 实测有效 mV/A, 再决定这个宏取多少。
 *
 *   ★ 改这个宏时**必须**同步改:
 *       - 守卫判据 J(tools/check_dc_current_filter_guard.py 的 EXPECT_INA180_GAIN)
 *       - 自测台锚点 H_GAIN(tools/tests/struct_layout/guard_selftest_dc_current_filter.py)
 *       - 本文件与 docs/qyz4_ble_dc_current.md 的换算公式
 *     否则守卫会红 —— 红了说明"有人改了标定但没同步守卫", 不是"标定错了"。 */
#define DC_CURRENT_INA180_GAIN      25.0f
/* ADC 引脚满量程对应的 INA180 输出电压(mV): 3.3 V */
#define DC_CURRENT_ADC_MV_FULL      3300U
/* ★ 采样链总灵敏度(mV/A) = 增益 25(现场标定) × RE1206F1R005 5 mΩ × 1000 = 125 mV/A
 *   (网表推导是 250 mV/A, 见 DC_CURRENT_INA180_GAIN 的说明: 以现场实测为准)
 *
 *   ⚠ 这是**唯一**的换算真源: 采样路径里不允许再出现 "/2" 之类的额外缩放。
 *     现场标定值已经体现在 DC_CURRENT_INA180_GAIN 里了, 再在采样路径里乘/除
 *     就是**二次缩放**(会与标定值打架, 而且没人能从常数表里看出来)。
 *     另: 缩放是线性的, **不会**把 0 变成 0.15 A —— "空载有电流"跟比例无关,
 *     真正的电流读数仍来自 ADC 原始码, 要靠 raw 码定位(见诊断日志)。
 *     现场标定若与本常数不符, 只改这里, 并同步更新守卫判据 J。 */
#define DC_CURRENT_MV_PER_AMP       (DC_CURRENT_INA180_GAIN * DC_CURRENT_SHUNT_OHMS * 1000.0f)
/* ★ 每路零点标定(2026-11-03)
 *
 *   背景: INA180A2 在 **24V 共模**下的失调/CMRR 误差 -> 输出 mV 级偏置 ->
 *   折算到 5 mΩ 分流就是每路一点点"底噪电流"。现场实测(输出打开、端子不接负载):
 *       DC8 ≈ 3 码 / 其它路 ≈ 4 码(≈ 0.01 A 量级, **低于 0.05 A 死区**)
 *   ⇒ 每颗器件离散, 各路"起步"不一样(DC8 比别人低), 逐路标定后基线拉平。
 *
 *   ⚠ 重要更正(2026-11-03): 之前记录的"DC7 0.28 A / DC4 0.14 A"是**接上负载**
 *     时读到的数, **不是**空载零点 ⇒ 不能把它们当成 INA180 失调造成的假电流。
 *     "空载假电流"的根因尚未坐实, 要靠 `dc` 命令的 9 路原始码/mV 现场取证。
 *
 *   零点单位 = INA180 输出电压 mV(= ADC 引脚电压)。在**采样点**扣(原始码域),
 *   这样窗口统计/死区/状态机/上报全部拿到扣零点的值:
 *     - 各路基线一致(不再"起步就比别人低/高");
 *     - 小电流读数不再被偏置抬高。
 *
 *   标定方法(现场):
 *     1) 该路**输出打开、端子不接任何负载**;
 *     2) 串口看 `[DC diag] DCx ... raw=... rawmv=...`;
 *     3) 执行 `dc zero <通道号>` 把当前 mv 记成该路零点(并落盘);
 *     4) 9 路各做一次。
 *   ⚠ 零点随温度漂移(共模误差随温度变), 标定要在**工作温度**下做。
 *   ⚠ 零点存在 struct User_data 里(与配网数据同一次写入), **不碰策略区** ——
 *     策略区的版本头校验 sizeof(struct Aliot_data), 加字段会清掉用户策略。 */
/* ★ 这两个宏必须与 aiot_mqtt_data.h 里的 DC_ZERO_CALIB_SLOTS /
 *   DC_ZERO_CALIB_MAGIC 一致(守卫判据 M 会核对):
 *   零点存在 struct User_data 里(扇区 2), 不碰策略区。 */
#define DC_CURRENT_ZERO_SLOTS       9U
#define DC_CURRENT_ZERO_MAGIC        0xDCC0U

/* 零点标定接口(供 shell / 上位机调用) */
void dc_current_zero_set(uint8_t channel, uint16_t mv);   /* 写某路零点(mV) */
uint16_t dc_current_zero_get(uint8_t channel);            /* 读某路零点(mV) */
uint8_t dc_current_zero_valid(void);                      /* 是否已标定 */
void dc_current_zero_load(void);                          /* 从 Flash(User_data) 装载 */
uint8_t dc_current_zero_save(void);                       /* 存回 Flash(User_data) */
void dc_current_zero_clear(void);                         /* 清除标定 */
/* 诊断用: 最近一次**未修正**的原始码 / 它对应的 INA180 输出电压(mV) */
uint16_t dc_current_get_raw_code(uint8_t channel);
uint32_t dc_current_get_raw_mv(uint8_t channel);
/* INA180 失调 + ADC 噪声折算约 ±2 LSB, 低于此值按 0 处理 */
#define DC_CURRENT_DEADBAND_AMP     0.05f
/* 单通道过流判定阈值 (A), 仅本地告警打印, 云端报警需在平台侧配置属性 */
#define DC_CURRENT_OVERLOAD_AMP     10.0f

/* ★ 2026-10-31 采样分层(第二版): 采样要**快**, 才能抓到斩波负载的导通平台。
 *
 *   SAMPLE_MS : **活动通道**的采样周期。10 -> **1 ms**, 并带 0..JITTER ms 随机抖动。
 *        24V 负载(电子镇流器/开关电源/PWM 调光)是斩波的, 采样太慢就抓不到
 *        "导通平台", 窗口里全是"断"相样本 -> 峰值被严重低估。
 *        (现场实测: 200 ms 瞬时采样偶尔能读到 0.30 A, 但 500 ms 平均只有 0.18 A)
 *        抖动是**必须的**: 固定周期会与斩波周期拍频(相位锁死), 采样点永远落在
 *        同一个相位 -> 系统性偏小。随机化后相位在整个周期上扫开。
 *
 *   JITTER_MS : 额外随机延时 0..1 ms(均值 0.5 ms)。采样均值不变 => CPU 不变。
 *
 *   AVG_N     : 窗口样本数。200 × ~1.5 ms = **200~400 ms** 窗口。
 *        必须远大于斩波周期数, 峰值/占空比才有意义。
 *
 *   IDLE_SAMPLE_MS : **空载通道的慢采样周期**(100 ms)。
 *        空载通道只用来发现"关不掉"(状态 4), 不需要 1 ms 采样 ——
 *        这是省 CPU 的关键: 典型现场只有 1~2 路带负载。
 *        (9 路全开时 1 ms 一轮 ≈ 6% CPU; 只有 1 路带载时 ≈ 0.7%)
 *
 *   TICK_MS   : 状态机/发布节拍。保持 200 ms => 判定的时间常量不变
 *        (确认"有电流" 0.6 s / "无电流" 1.0 s / 稳定期 0.6 s)。
 *
 *   REPORT_MS : 云端上报周期。300 s(2026-11-04: 云端消息包按条计费,
 *               60 s 一条 = 1440 条/天; 状态码变化时另有立即补报)。 */
#define DC_CURRENT_SAMPLE_MS        1U
#define DC_CURRENT_SAMPLE_JITTER_MS 1U
#define DC_CURRENT_AVG_N            200U
#define DC_CURRENT_IDLE_SAMPLE_MS   100U
#define DC_CURRENT_TICK_MS          200U
/* ★ 2026-10-31 用户反馈"上报太频繁" -> 云端上报周期 10 s -> **60 s**.
 *   云端一条属性上报在平台侧会拆成"每个 struct 属性一条记录"
 *   (DC1_status..DC9_status 就是 9 条), 周期太短等于刷屏 + 白耗流量.
 *   ★ 事件回执(策略下发后的应答)不受影响, 那不是周期上报, 必须即时. */
#define DC_CURRENT_REPORT_MS        300000U
/* 原始码诊断日志是**本地串口**用的(排查 DC9 必须看得见), 不占云端带宽,
 *   所以它的节拍和云端上报分开 —— 云端 60 s, 诊断保持 10 s.
 *   只打"有活动"的通道, 每通道一行, 不会刷屏。 */
#define DC_CURRENT_DIAG_MS          10000U
/* 峰值估计: 取窗口内最高的 DC_CURRENT_PEAK_TOP_N 个样本求平均。
 *   ★ 不能用单个最大值: 一颗 ADC 毛刺就能把上报值顶飞;
 *     top-N 平均既能代表"导通平台高度", 又抗单点毛刺。 */
#define DC_CURRENT_PEAK_TOP_N       4U

/* ==========================================================================
 * 状态码 (5 态)
 *
 * 语义与 fishFullDevice (cu_status_t) **完全一致**:
 *   0 = 数据不可用 —— 读不到(ADC 无效 / 采样停更 / 正在确认)
 *   1 = 正常关闭   —— 输出已关断(物理上必然无电流)
 *   2 = 正常打开   —— 输出打开且测到电流
 *   3 = 异常打开   —— 输出打开但测不到电流(负载没接 / 采样链故障)
 *   4 = 异常关闭   —— 输出已关断但仍测到电流("关不掉": 输出器件粘连 / 负载自供电)
 * ========================================================================== */
typedef enum {
    DC_STATUS_UNKNOWN         = 0,
    DC_STATUS_OFF             = 1,
    DC_STATUS_ON_OK           = 2,
    DC_STATUS_ON_NO_CURRENT   = 3,
    DC_STATUS_OFF_BUT_CURRENT = 4
} dc_status_t;

/* ---------- 状态判定参数(与 fishFullDevice 同一套思路) ---------- */
/* 判定用中位数滤波点数: 抗偶发离群(采样 200ms × 5 = 1 s 窗口) */
#define DC_DETECT_MEDIAN_N        5U
/* 连续确认次数: 确认"有电流"(200ms×3=0.6s) / 确认"无电流"(200ms×5=1.0s) */
#define DC_DETECT_ON_CONFIRM_N    3U
#define DC_DETECT_OFF_CONFIRM_N   5U
/* 关断态确认"关不掉"(输出已关但仍测到电流) */
#define DC_DETECT_LEAK_CONFIRM_N  3U
/* 输出刚切换后的稳定期(200ms×3=0.6s): 只观察, 不判定 */
#define DC_DETECT_SETTLE_TICKS    3U
/* 连续读不到多少拍才把上报状态改成 0(200ms×10=2s), 防单次抖动就报故障 */
#define DC_DETECT_UNKNOWN_TICKS   10U

/* 带载判定阈值(安培):
 *   进入 = 0.05 A —— 与采样死区同一把尺子, 也与 fishFullDevice 的 0.05 A 语义对齐
 *                    (超过噪声底就算"有电流")
 *   退出 = 0.03 A —— 迟滞带; 目前死区把 <0.05 A 直接清零 ⇒ 带内实际不可达,
 *                    留着是为了以后放宽死区时不用再改判定逻辑 */
#define DC_CURRENT_LOAD_ENTER_AMP 0.05f
#define DC_CURRENT_LOAD_EXIT_AMP  0.03f

/* 阿里云物模型: 每路一个 struct 属性, 结构体里两个子属性名 */
#define DC_PROP_FIELD_CURRENT "current"
#define DC_PROP_FIELD_STATUS  "status"

typedef enum {
    DC_CURRENT_DC1 = 0,   /* 反冲洗泵 / 冲洗泵   JD1  24V_IADC6  PB1  ADC2_IN9  */
    DC_CURRENT_DC2,       /* 强排电子球阀       JD2  24V_IADC11 PB0  ADC2_IN8  */
    DC_CURRENT_DC3,       /* 排污泵             JD4  24V_IADC10 PC5  ADC2_IN15 */
    DC_CURRENT_DC4,       /* 回水电子球阀       JD5  24V_IADC8  PA1  ADC3_IN1  */
    DC_CURRENT_DC5,       /* 补水电子球阀       JD7  24V_IADC7  PA0  ADC3_IN0  */
    DC_CURRENT_DC6,       /* 反冲洗电子球阀     JD8  24V_IADC5  PF10 ADC3_IN8  */
    DC_CURRENT_DC7,       /* 预留               JD10 24V_IADC4  PF9  ADC3_IN7  */
    DC_CURRENT_DC8,       /* 预留               JD11 24V_IADC2  PF8  ADC3_IN6  */
    DC_CURRENT_DC9,       /* 杀菌灯             JD6  24V_IADC1  PF7  ADC3_IN5  */
    DC_CURRENT_CHANNEL_MAX
} dc_current_channel_t;

/* 读取指定通道电流 (安培) = **负载电流**(峰值语义, 见文件头说明).
 *   = 采样窗口内最高的 DC_CURRENT_PEAK_TOP_N 个样本的平均值换算而来:
 *     斩波负载(杀菌灯/LED) -> 就是"导通平台的电流" = 灯具的工作电流;
 *     直流负载(泵/阀)     -> 峰值 ≈ 平均值, 语义自动退化成直流电流。
 *   未初始化或采样失败返回 -1.0f。
 *   ★ 上报和状态判定**都**用这个值(同一个源), 不会出现"状态说正常但数值不对"。 */
float dc_current_get(dc_current_channel_t channel);

/* 通道的 DC 平均电流 (安培) = 窗口内全部样本的平均值换算。
 *   这是"这一路平均带多大电流"(串在回路上量的那个值),
 *   与 dc_current_get() 的峰值语义**不同**。
 *   诊断日志会同时打印这两个, 现场拿仪表读数对照时用。 */
float dc_current_get_avg(dc_current_channel_t channel);

/* 采样一轮: 只采"到期的"通道 —— 活动通道每轮都采, 空载通道每
 *   DC_CURRENT_IDLE_SAMPLE_MS 才采一次。out 长度至少 DC_CURRENT_CHANNEL_MAX,
 *   未采到的通道填 -1.0f。返回本次成功采样的通道数。
 * ⚠ out 里是**瞬时**换算值, 仅供诊断用;
 *   对外的"当前值"请用 dc_current_get()(窗口峰值)。 */
int dc_current_read_all(float *out, uint8_t count);

/* 组装并上报当前值 (属性上报, 结构体: 电流 + 状态码, 单位安培) */
void dc_current_report(void);

/* 通道是否处于过流状态 (基于最近一次采样) */
uint8_t dc_current_is_overload(dc_current_channel_t channel);

/* 通道当前的状态码 (dc_status_t). 未初始化返回 0 = 数据不可用. */
uint8_t dc_current_get_status(dc_current_channel_t channel);

#ifdef __cplusplus
}
#endif

#endif /* __DC_CURRENT_H */
