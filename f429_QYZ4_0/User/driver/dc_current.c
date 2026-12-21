/* QYZ4.0 新板 DC 口电流监测
 *
 * 采样方式: 软件触发单次转换, 逐通道轮询, 不使用 DMA 和中断.
 * 原因: 采样周期很短, 9 路单次转换合计不到 1 ms, CPU 开销可忽略;
 *       避开 DMA2_Stream0(ADC1 已占用) 与新增 IRQ 带来的冲突风险.
 * 若后续需要更高采样率或波形采集, 再改为 scan + DMA 即可 (见交付说明).
 *
 * ★ 2026-10-31 上报改成结构体 + 5 态状态码:
 *   属性 DC1_status ... DC9_status, 每路一个 struct:
 *       {"current": <安培>, "status": <0~4>}
 *   状态码语义与 D:\Espressif\fishFullDevice\FishV4.0Desktop 的
 *   Task/task_sensor/sensor_task.h (cu_status_t) 完全一致:
 *       0 = 数据不可用   1 = 正常关闭   2 = 正常打开
 *       3 = 异常打开(打开但没电流)   4 = 异常关闭(关了仍有电流 = 关不掉)
 *
 * ★★ 2026-10-31 DC9 上报"数值很乱/不稳定/经常 0"的修复(现场实测反馈):
 *
 *   【根因】上报的 current 用的是**瞬时采样值**, 不是滤波值:
 *     - 状态机用 5 点中位数判状态, 但那 5 点只喂给状态机,
 *       dc_current_value[] 里存的还是最后一次的瞬时值 -> 上报直接把它发出去.
 *     - 采样周期 200 ms, 24V 负载(电子镇流器/开关电源/电机驱动器)是开关的,
 *       200 ms 单点采样抓到的是"某一瞬间": 抓到通 -> 报个大值,
 *       抓到断 -> 落到死区被清成 0.00 -> 云端看起来就是"数值乱跳 + 经常 0".
 *     - 死区(0.05 A)是**逐样本**施加的, 噪声把样本压到死区以下就直接归 0,
 *       等于把平均值系统性拉低.
 *
 *   【第一版改法】把"采样"和"发布"分成两层:
 *     1) 快速轮询 10 ms 一次 (原来 200 ms): 能抓到负载的通断节奏.
 *     2) 每路做 500 ms **滑动平均**(原始码滑动和, O(1) 更新).
 *     3) **死区改成在平均之后施加**(原来是逐样本施加), 不再系统性拉低.
 *     4) 状态机和上报**都用平均值**, 两边口径一致.
 *     5) 每 10 s 打一行原始码诊断.
 *
 * ★★ 2026-10-31 第三阶段: "上报比真实值低约 35%"(报 0.18 A, 现场 0.28 A)
 *
 *   【现场数据】(DC9 = 杀菌灯, 用户实测负载电流 ≈ 0.28 A)
 *     旧固件(瞬时值/200ms): 62 个样本 均值 0.162 A, 范围 0.05~0.30 A
 *     第一版(500ms 均值):   4 个样本 0.15/0.20/0.17/0.21, 均值 0.183 A, 不再出现 0
 *     ⇒ 平均值稳定在 0.16~0.18, 但**瞬时值偶尔能读到 0.30 A**。
 *
 *   【根因一: 上报的是"DC 平均值", 而现场要的是"负载(灯)的工作电流"】
 *     24V 负载是斩波/PWM 驱动的(电子镇流器), 通道里的电流是脉冲:
 *         导通平台 ≈ 0.30 A   ← 灯具的工作电流 = 现场说的 0.28 A
 *         DC 平均值 ≈ 0.17 A  ← 串表量到的值(被占空比压低了)
 *     参考工程(D:\Espressif\led_board)的标定就是这么做的:
 *       "Vout(V) = 0.148 × I(A) - 0.006, 等效增益 29.6"
 *       ★ 29.6 = 50 × 0.592 —— 0.592 正是负载的**占空比**!
 *         即 led_board 的 k 标定的是**导通电流**, 不是 DC 平均。
 *       鱼缸同产品线(FishV4.0Desktop)四路系数 {0.00755,0.00755,0.00161,0.00161}
 *       差 4.7 倍, 因为每路占空比/采样链不同, 其注释明写
 *       "k 一律用实测电流定, 不依赖标称电路"。
 *     ⇒ 结论: **不能抄别的板的常数**(那些常数里含了各自负载的占空比),
 *       本板必须自己从采样里量出"导通平台"。
 *
 *   【根因二: 采样太慢, 抓不到导通平台】
 *     10 ms 采样 + 固定周期, 会与斩波周期**拍频**(相位锁死),
 *     窗口里根本没有"导通平台"的样本 -> 峰值被系统性压低。
 *     ⇒ 采样降到 1~2 ms 且**带随机抖动**(相位在整个周期上扫开),
 *       并且只对**有负载的通道**快采(空载通道 100 ms 采一次即可) —— 省 CPU。
 *
 *   【本版做法】
 *     1) 采样: 活动通道 1 ms 一次(0..1 ms 随机抖动), 空载通道 100 ms 一次.
 *     2) 窗口: 200 个样本(200~400 ms), 原始码环形缓冲(滑动和, O(1)).
 *     3) 一次扫描窗口同时算出:
 *          avg  = 窗口平均       -> DC 平均电流(诊断用)
 *          peak = 窗口内最高 4 个样本的平均 -> **负载电流(导通平台)** = 上报值
 *          duty = 高于中点的样本占比 -> 斩波占空比(诊断用)
 *        用 top-4 平均而不是单个最大值: 单个最大值会被一颗 ADC 毛刺顶飞。
 *        对直流负载(泵/阀) peak ≈ avg, 语义自动退化成直流电流, 不失真。
 *     4) 死区在窗口统计**之后**施加; 状态机与上报用**同一个值**。
 *     5) 诊断日志同时打 avg / peak / duty, 现场一眼看清"是不是斩波负载"。
 *
 *   【为什么硬件不用改】网表逐脚核对(tools/netquery/probe_iadc.py):
 *     DC9(JD6) 与 DC1~DC8 **完全同构**:
 *       PB14(JD6) -> Q51 -> R261(RE1206F1R005, 5 mΩ 分流) -> U24 INA180A2IDBVR(×50)
 *       -> C127(100 nF) -> PF7 = ADC3_IN5
 *     INA180 的 VS 接 VCC_3.3V, GND 接地 —— 9 路一模一样(全是 A2 + 5 mΩ),
 *     所以 DC9 的现象是**通用问题**, 不是 DC9 特有硬件故障。
 *
 * ★★ 2026-11-02 "DC4 空载报 0.15 A / status=2"的排查结论
 *
 *   【网表事实】tools/netquery/probe_dc_chain_table.py 自动导出全链:
 *     通道 输出GPIO 功率管  输出节点   分流(型号)      INA180  ADC网络   ADC脚
 *     DC1  PD15    Q34   JD1_OUT  R251(5mΩ)        U3    24V_IADC6  PB1
 *     DC2  PD14    Q36   JD2_OUT  R252(5mΩ)        U27   24V_IADC11 PB0
 *     DC3  PD13    Q38   JD4_OUT  R262(5mΩ)        U6    24V_IADC10 PC5
 *     DC4  PD12    Q40   JD5_OUT  R263(5mΩ)        U28   24V_IADC8  PA1
 *     DC5  PD11    Q42   JD7_OUT  R240(5mΩ)        U20   24V_IADC7  PA0
 *     DC6  PD10    Q44   JD8_OUT  R243(5mΩ)        U21   24V_IADC5  PF10
 *     DC7  PD9     Q46   JD10_OUT R246(5mΩ)        U23   24V_IADC4  PF9
 *     DC8  PD8     Q48   JD11_OUT R264(5mΩ)        U29   24V_IADC2  PF8
 *     DC9  PB14    Q51   JD6_OUT  R261(5mΩ)        U24   24V_IADC1  PF7
 *     ⇒ 固件通道表与硬件**一一对应**, 不存在"开的和测的不是同一路"。
 *     ⇒ 每个分流节点(JDx_OUT/JDx_OUT1)上除分流/Kelvin 外**没有任何到 GND 的旁路**
 *       (J8 端子排奇数脚才是 GND), 所以**端子空载时电流必然是 0** ——
 *       空载还能读到 0.15 A, 就一定不是真实电流。
 *
 *   【/2 的真相】采样路径里的 "/2" 是线性缩放: 输入 0 必然输出 0,
 *     它**不可能**把"没有电流"变成 0.15 A。0.15 A 对应 ADC 原始码 93
 *     (INA180 输出 75 mV), 那是**真实存在的采样值**, 与 /2 无关。
 *
 *   【标定值: 现场为准】★ 2026-11-03 用户决定: 换算增益取 **25**
 *     (有效灵敏度 125 mV/A), 而不是网表推导的 50(250 mV/A) ——
 *     现场接 35W/7W 设备实测: 125 mV/A 读出的值**接近仪表实际值**,
 *     250 mV/A 读出的值偏大一倍。⇒ **以现场为准**, 网表推导值只作参考。
 *     网表推导与现场差 2 倍的原因尚未查清(可能是实物与网表不一致,
 *     也可能是"峰值 vs DC 平均"的语义差), 复测方法见 docs §1.10.5。
 *     ★ 但 "/2" 不能写在**采样路径**里: 标定值已经体现在
 *       DC_CURRENT_INA180_GAIN 里, 再乘/除就是二次缩放(常数表里看不出来)。
 *
 *   【现场自查】拔掉该路端子的两根线再开一次:
 *     - 读数归零  => 那一路确实有负载(回水阀线圈), 0.30 A 是真实电流;
 *     - 读数不变  => 这一路模拟前端有硬件问题(连锡/元件损坏/板上受潮),
 *                    用诊断行的 raw 码与 mv 定位(恒定偏置 = 硬件问题)。
 *
 * ★★ 2026-11-03 每路零点补偿 + 现场数据更正
 *
 *   【更正】之前记的"DC7 0.28 A / DC4 0.14 A / DC8 0.06 A"是**接上负载**时
 *     读到的数, **不是空载零点**。现场实测常态(输出打开、端子不接负载):
 *         DC8 ≈ 3 码 / 其它路 ≈ 4 码   (≈ 0.01 A 量级, 低于 0.05 A 死区)
 *     ⇒ 零点偏置**很小**, "空载出现 0.14/0.28 A"的根因**尚未坐实**,
 *       需要 `dc` 命令的 9 路原始码/mV 现场取证(见 docs §1.10.6)。
 *     ⇒ 但各路"起步"确实不一致(DC8 比别人低), 逐路零点标定可以把它拉平。
 *
 *   【做法】零点以 **mV**(INA180 输出电压)为单位逐路存, 在**采样点**扣:
 *       corrected = (raw > zero_code) ? raw - zero_code : 0
 *     进滑动窗口的是 corrected ⇒ 窗口统计(min/max/peak/avg/duty)、死区、
 *     状态机、上报拿到的都是扣过零点的值; dc_raw_code[] 保留**未修正**的
 *     原始码, 诊断行两个都打(现场取证全靠它)。
 *
 *   【存储】零点存在 struct User_data(Flash 扇区 2, 与配网数据同一次写入):
 *     ★ 不能放策略区(扇区 3): 版本头校验 sizeof(struct Aliot_data),
 *       加字段会让整区作废 -> 用户的加热棒/杀菌灯/水泵策略被清掉(不可逆);
 *     ★ 也不能另开扇区: 写非 0xFF 区域会擦整扇区, 同扇区不能与别的固定结构并存。
 *
 *   【shell】dc / dc mv <ch> / dc zero [<ch> [force] | show | save | clear]
 */
#include "dc_current.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "aiot_mqtt_data.h"
#include "input_output.h"
#include "board_init.h"

#define DC_CURRENT_THREAD_STACK 1536U
/* ★ 20 -> 17 (2026-10-30): 原来 20 在全工程里属于"中低档"(NET_WORK/PUMP 是 15,
 *   esp_link 16), 系统忙时采样线程会被推迟, 实际采样间隔 > 1 秒. */
#define DC_CURRENT_THREAD_PRIO  17U
#define DC_CURRENT_TIMESLICE    10U

typedef struct {
    ADC_HandleTypeDef *adc;
    uint8_t channel;      /* ADC_CHANNEL_x */
    const char *label;    /* DC1 ... DC9, 日志用 */
    const char *prop;     /* 阿里云 struct 属性名: DC1_status ... */
    const char *business; /* 业务说明 */
} dc_channel_map_t;

/* 通道表: 顺序与 dc_current_channel_t 一致.
 * 属性名 = "DCn_status"; 电流/状态两个子属性名见 dc_current.h 的
 * DC_PROP_FIELD_CURRENT / DC_PROP_FIELD_STATUS.
 * 引脚/网络对应(网表核对, hardware/new_board.net):
 *   DC1 PB1 24V_IADC6 | DC2 PB0 24V_IADC11 | DC3 PC5 24V_IADC10
 *   DC4 PA1 24V_IADC8 | DC5 PA0 24V_IADC7  | DC6 PF10 24V_IADC5
 *   DC7 PF9 24V_IADC4 | DC8 PF8 24V_IADC2  | DC9 PF7 24V_IADC1 */
static const dc_channel_map_t dc_channel_map[DC_CURRENT_CHANNEL_MAX] = {
    { &hadc2, ADC_CHANNEL_9,  "DC1", "DC1_status", "wash pump" },        /* 24V_IADC6  PB1 */
    { &hadc2, ADC_CHANNEL_8,  "DC2", "DC2_status", "filter valve" },     /* 24V_IADC11 PB0 */
    { &hadc2, ADC_CHANNEL_15, "DC3", "DC3_status", "sewage pump" },      /* 24V_IADC10 PC5 */
    { &hadc3, ADC_CHANNEL_1,  "DC4", "DC4_status", "back water valve" }, /* 24V_IADC8  PA1 */
    { &hadc3, ADC_CHANNEL_0,  "DC5", "DC5_status", "replenish valve" },  /* 24V_IADC7  PA0 */
    { &hadc3, ADC_CHANNEL_8,  "DC6", "DC6_status", "backwash valve" },   /* 24V_IADC5  PF10 */
    { &hadc3, ADC_CHANNEL_7,  "DC7", "DC7_status", "temp6 (custom 1)" },         /* 24V_IADC4  PF9 */
    { &hadc3, ADC_CHANNEL_6,  "DC8", "DC8_status", "temp5 (custom 2)" },         /* 24V_IADC2  PF8 */
    { &hadc3, ADC_CHANNEL_5,  "DC9", "DC9_status", "germicidal lamp" },  /* 24V_IADC1  PF7 */
};

/* 前置声明: 输出命令态的读取(采样调度要用它判断"该路是不是带负载") */
static uint8_t dc_output_on(uint8_t channel);

/* ---- 滤波状态(每路) ----
 * 环形缓冲存最近 DC_CURRENT_AVG_N 个**原始码**:
 *   - 码 -> 安培是线性关系, 所以"对码求平均"和"对安培求平均"等价;
 *   - 用原始码还能顺带算 min/max 做诊断, 不用再存一份浮点历史。 */
static uint16_t dc_avg_win[DC_CURRENT_CHANNEL_MAX][DC_CURRENT_AVG_N];
static uint32_t dc_avg_sum[DC_CURRENT_CHANNEL_MAX];
static uint8_t  dc_avg_cnt[DC_CURRENT_CHANNEL_MAX];   /* 已攒样本数 (<= N) */
static uint8_t  dc_avg_idx[DC_CURRENT_CHANNEL_MAX];   /* 环形写指针 */
static uint16_t dc_raw_code[DC_CURRENT_CHANNEL_MAX];  /* 最近一次**未修正**的原始码 */
static uint8_t  dc_read_fail[DC_CURRENT_CHANNEL_MAX]; /* 连续读失败次数 */

/* ---- 每路零点标定(2026-11-03) ----
 *
 *   INA180A2 在 **24V 共模**下的失调/CMRR 误差 -> 输出 mV 级偏置 ->
 *   折算到 5 mΩ 分流就是每路 0~0.5 A 的**假电流**。
 *   现场实测(输出已打开、端子不接负载):
 *       DC7 0.28 A / DC4 0.14 A / DC8 0.06 A / DC1≈0 / DC9≈0
 *   ⇒ 每颗器件离散很大, **必须逐路标定并扣掉**, 不能用一个通用常数。
 *
 *   零点单位 = **INA180 输出电压 mV**(ADC 引脚电压), 存在 struct User_data。
 *   扣零点发生在**采样点**(原始码域): 窗口里存的就是扣完零点的码, 于是
 *   窗口统计 / 死区 / 状态机 / 上报拿到的全是真实电流:
 *     - "打开但没电流"(状态码 3) 才判得出来(否则被偏置顶在 0.05 A 以上);
 *     - 上报的 current 就是真实电流。
 *   ⚠ dc_raw_code[] 保留**未修正**的原始码 —— 现场定位全靠它。
 */
static uint16_t dc_zero_mv[DC_CURRENT_ZERO_SLOTS];    /* 零点(mV) */
static uint16_t dc_zero_code[DC_CURRENT_ZERO_SLOTS];  /* 零点换算成的 ADC 码 */
static uint8_t  dc_zero_loaded;                       /* 已从 Flash 装载/已标定 */
/* 窗口重置请求: shell 线程只置标志, 由 DC 线程在自己的 200ms 节拍里清窗口 ——
 *   否则 shell 清窗口与采样线程推进窗口会打架(并发写环形缓冲)。 */
static uint8_t  dc_zero_reset_pending[DC_CURRENT_CHANNEL_MAX];

/* ---- 每路的窗口统计(200 ms 节拍刷新一次) ----
 * ★ 2026-10-31 第三阶段新增: 上报语义改成"负载电流"(峰值), 见文件头说明。
 *   dc_current_avg[] : 窗口平均值 -> DC 平均电流(诊断用)
 *   dc_peak_code[]   : 窗口内最高 4 个样本的平均码 -> **上报的负载电流**
 *   dc_duty_pct[]    : 高于中点的样本占比 -> 斩波占空比(诊断用)
 *   dc_min/max_code[]: 窗口内的最小/最大码(诊断用) */
static float    dc_current_avg[DC_CURRENT_CHANNEL_MAX];
static uint16_t dc_peak_code[DC_CURRENT_CHANNEL_MAX];
static uint16_t dc_min_code[DC_CURRENT_CHANNEL_MAX];
static uint16_t dc_max_code[DC_CURRENT_CHANNEL_MAX];
static uint8_t  dc_duty_pct[DC_CURRENT_CHANNEL_MAX];

/* 每路最近一次采样时刻(tick): 空载通道按 DC_CURRENT_IDLE_SAMPLE_MS 慢采样 */
static rt_tick_t dc_last_sample[DC_CURRENT_CHANNEL_MAX];

/* 采样间隔抖动的伪随机源(LCG). 不用 rand(): 不想把 libc 的全局状态带进线程,
 *   也不需要密码学强度, 只要"采样相位能扫开"就行。 */
static uint32_t dc_rand_state = 0x13572468U;

static uint32_t dc_rand_next(void)
{
    dc_rand_state = (dc_rand_state * 1103515245U) + 12345U;
    return (dc_rand_state >> 16) & 0x7FFFU;
}

/* 本次要睡多久: SAMPLE_MS + 0..JITTER_MS 的随机**额外**延时。
 * 均值 = SAMPLE_MS + JITTER_MS/2 (CPU 开销不变), 但采样相位会在斩波周期上扫开 ——
 * 固定周期会与斩波周期**拍频**(相位锁死): 采样点永远落在同一个相位,
 * 窗口里就没有"导通平台"的样本, 峰值被系统性压低。 */
static uint32_t dc_next_interval_ms(void)
{
    uint32_t span = DC_CURRENT_SAMPLE_JITTER_MS + 1U;
    uint32_t extra = dc_rand_next() % span;

    return DC_CURRENT_SAMPLE_MS + extra;
}

static float dc_current_value[DC_CURRENT_CHANNEL_MAX];  /* 已发布的**平均**电流 */
static uint8_t dc_current_valid[DC_CURRENT_CHANNEL_MAX];
static uint8_t dc_current_ready;

/* ★ 每一路的状态机现场(参考 fishFullDevice 的 filter_t) */
typedef struct {
    float   hist[DC_DETECT_MEDIAN_N]; /* 最近 N 个有效样本(安培) */
    uint8_t hist_cnt;                 /* 已攒够几个样本 */
    uint8_t hist_idx;                 /* 环形写指针 */
    uint8_t on_cnt;                   /* 连续"有电流"确认计数 */
    uint8_t off_cnt;                  /* 连续"无电流"确认计数 */
    uint8_t leak_cnt;                 /* 关断态连续"仍有电流"确认计数 */
    uint8_t det_state;                /* 已确认状态 (dc_status_t) */
    uint8_t rep_state;                /* 上报状态(去抖后) */
    uint8_t unknown_ticks;            /* 连续读不到的拍数 */
    uint8_t settle_ticks;             /* 输出切换后的稳定期 */
    uint8_t last_cmd;                 /* 上一次看到的输出命令态 */
    uint8_t cmd_init;                 /* last_cmd 是否已有效 */
} dc_detect_t;

static dc_detect_t dc_detect[DC_CURRENT_CHANNEL_MAX];

/* 单次转换读一个通道. 成功返回原始码, 失败返回 -1 */
static int dc_current_read_raw(ADC_HandleTypeDef *adc, uint8_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    sConfig.Channel = channel;
    sConfig.Rank = 1;
    /* INA180 为运放输出, 源阻抗低, 84 周期足够 */
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
    if (HAL_ADC_ConfigChannel(adc, &sConfig) != HAL_OK) {
        return -1;
    }
    if (HAL_ADC_Start(adc) != HAL_OK) {
        return -1;
    }
    if (HAL_ADC_PollForConversion(adc, 10U) != HAL_OK) {
        (void)HAL_ADC_Stop(adc);
        return -1;
    }
    {
        /* ★ 这里**不**做任何额外缩放: 换算常数(DC_CURRENT_MV_PER_AMP) 是唯一真源,
         *   它已经含了**现场标定值**(增益 25 -> 125 mV/A)。
         *   采样路径里再乘/除 = 二次缩放: 读数砍一半/翻倍、量程跟着变,
         *   而且常数表里看不出来(现场事故: 手加 /2)。守卫判据 K 会拦。 */
        uint16_t raw = HAL_ADC_GetValue(adc);
        (void)HAL_ADC_Stop(adc);
        return (int)raw;
    }
}

/* 原始码 -> 安培(线性, **不含死区**)
 *   INA180 输出电压(mV) = 原始码 / 满量程 × Vref × 1000
 *   电流 = INA180 输出电压 / 采样链灵敏度(mV/A)
 *          = 现场标定值 125 mV/A(增益 25 × 5 mΩ; 网表推导是 250, 以现场为准) */
static float dc_code_to_amp(uint16_t code)
{
    float millivolts = ((float)code / DC_CURRENT_ADC_FULL_SCALE) * DC_CURRENT_VREF * 1000.0f;

    return millivolts / DC_CURRENT_MV_PER_AMP;
}

/* 原始码 -> INA180 输出电压(mV): 现场标定用。
 *   标定方法: 通道上接一个**已知电流**的负载, 读诊断日志里的 mv, 则
 *   实测灵敏度 mV/A = mv / I(A); 与 DC_CURRENT_MV_PER_AMP(250) 对不上,
 *   说明板上的分流/增益与网表不一致, 只能改那一个常数。 */
static uint32_t dc_code_to_mv(uint16_t code)
{
    return (uint32_t)(((float)code / DC_CURRENT_ADC_FULL_SCALE) * DC_CURRENT_VREF * 1000.0f);
}

/* INA180 输出电压(mV) -> ADC 码(整数, 四舍五入)。
 *   code = mv / 3300 mV x 4095
 *   ★ 用整数算, 避免在采样路径上引入浮点误差; 零点用 mV 存, 换算成码只做一次。 */
static uint16_t dc_mv_to_code(uint16_t mv)
{
    uint32_t code;

    code = ((uint32_t)mv * (uint32_t)DC_CURRENT_ADC_FULL_SCALE +
            ((uint32_t)DC_CURRENT_ADC_MV_FULL / 2U)) / (uint32_t)DC_CURRENT_ADC_MV_FULL;
    if (code > (uint32_t)DC_CURRENT_ADC_FULL_SCALE) {
        code = (uint32_t)DC_CURRENT_ADC_FULL_SCALE;
    }
    return (uint16_t)code;
}

/* 采样点扣零点: 返回扣掉该路零点后的 ADC 码(小于零点则截到 0)。
 *   ★ 必须作用在**采样点**(进窗口之前), 不能作用在窗口统计之后:
 *     否则 min/max/peak/avg 全部带着偏置, 死区也判不出"打开但没电流"。 */
static uint16_t dc_apply_zero(uint8_t channel, uint16_t raw)
{
    uint16_t offset = dc_zero_code[channel];

    if (offset == 0U) {
        return raw;
    }
    if (raw <= offset) {
        return 0U;
    }
    return (uint16_t)(raw - offset);
}

/* --------------------------------------------------------------------------
 * 零点标定(2026-11-03)
 *
 *   存储位置: struct User_data(扇区 2, 0x08008000) —— 与配网数据**同一次写入**,
 *   原子更新。★ 不能放策略区(扇区 3): 策略区的版本头校验 sizeof(struct Aliot_data),
 *   加字段会让整区作废 -> 用户的加热棒/杀菌灯/水泵策略被清掉(不可逆)。
 *   ★ 也不能另开扇区: 写非 0xFF 区域会擦整扇区, 同扇区不能与别的固定结构并存。
 *
 *   老设备上 User_data 尾部是空白(0xFF) -> 用 magic 判"未标定"。
 * ------------------------------------------------------------------------ */

/* 写某路零点(mV): 更新码值, 并请求 DC 线程清掉该路窗口
 *   (窗口里混着"扣零点前"的旧样本, 不清会污染一次 peak/avg) */
void dc_current_zero_set(uint8_t channel, uint16_t mv)
{
    if (channel >= DC_CURRENT_ZERO_SLOTS) {
        return;
    }
    dc_zero_mv[channel] = mv;
    dc_zero_code[channel] = dc_mv_to_code(mv);
    dc_zero_loaded = 1U;
    if (channel < DC_CURRENT_CHANNEL_MAX) {
        dc_zero_reset_pending[channel] = 1U;
    }

    /* 同步到 User_data(内存), 落盘由 dc_current_zero_save() 做 */
    user_data.dc_zero_mv[channel] = mv;
    user_data.dc_zero_magic = DC_ZERO_CALIB_MAGIC;
}

/* 读某路零点(mV) */
uint16_t dc_current_zero_get(uint8_t channel)
{
    if (channel >= DC_CURRENT_ZERO_SLOTS) {
        return 0U;
    }
    return dc_zero_mv[channel];
}

/* 是否已标定 */
uint8_t dc_current_zero_valid(void)
{
    return (dc_zero_loaded != 0U) ? 1U : 0U;
}

/* 从 Flash(User_data) 装载。
 * ⚠ 时序: main() 里的 read_connect_data(&user_data) 比 INIT_APP_EXPORT 晚,
 *   所以装载由 DC 线程在第一次 tick 轮询触发(见 dc_zero_try_load)。 */
void dc_current_zero_load(void)
{
    uint8_t index;

    if (user_data.dc_zero_magic != DC_ZERO_CALIB_MAGIC) {
        return;     /* 没标定过(老设备/未标定) */
    }
    for (index = 0U; index < DC_CURRENT_ZERO_SLOTS; index++) {
        dc_zero_mv[index] = user_data.dc_zero_mv[index];
        dc_zero_code[index] = dc_mv_to_code(dc_zero_mv[index]);
    }
    dc_zero_loaded = 1U;
    rt_kprintf("[DC zero] loaded %u channels from flash\r\n",
               (unsigned)DC_CURRENT_ZERO_SLOTS);
}

/* 存回 Flash(User_data): 与配网数据同一次写入 */
uint8_t dc_current_zero_save(void)
{
    uint8_t index;

    /* ⚠ 配网数据还没从 Flash 读出来时不能写: 那会把 SSID/密码/product key
     *   一起写成 0(整个扇区被擦掉重写)。用户_data 由 main() 的
     *   read_connect_data() 填充, 这里用 g_connect_data_ready 确认它已完成。 */
    if (g_connect_data_ready == 0U) {
        rt_kprintf("[DC zero] connect data not loaded from flash yet, refuse to write\r\n");
        return 0U;
    }
    for (index = 0U; index < DC_CURRENT_ZERO_SLOTS; index++) {
        user_data.dc_zero_mv[index] = dc_zero_mv[index];
    }
    user_data.dc_zero_magic = DC_ZERO_CALIB_MAGIC;
    dc_zero_loaded = 1U;
    save_connect_data(&user_data);
    return 1U;
}

/* 清除标定(全部归零并落盘) */
void dc_current_zero_clear(void)
{
    uint8_t index;

    for (index = 0U; index < DC_CURRENT_ZERO_SLOTS; index++) {
        dc_zero_mv[index] = 0U;
        dc_zero_code[index] = 0U;
        user_data.dc_zero_mv[index] = 0U;
    }
    for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
        dc_zero_reset_pending[index] = 1U;
    }
    user_data.dc_zero_magic = 0U;
    dc_zero_loaded = 0U;
    /* ⚠ 清除 = magic 置 0, 不能走 dc_current_zero_save()(它会把 magic 置回有效) */
    if (g_connect_data_ready != 0U) {
        save_connect_data(&user_data);
    } else {
        rt_kprintf("[DC zero] connect data not loaded from flash yet, refuse to write\r\n");
    }
}

/* 诊断用: 最近一次未修正的原始码 / 它对应的 INA180 输出电压(mV) */
uint16_t dc_current_get_raw_code(uint8_t channel)
{
    if (channel >= DC_CURRENT_CHANNEL_MAX) {
        return 0U;
    }
    return dc_raw_code[channel];
}

uint32_t dc_current_get_raw_mv(uint8_t channel)
{
    if (channel >= DC_CURRENT_CHANNEL_MAX) {
        return 0U;
    }
    return dc_code_to_mv(dc_raw_code[channel]);
}

/* DC 线程里轮询装载零点。
 *   ⚠ 时序: main() 里的 read_connect_data(&user_data) 比 INIT_APP_EXPORT 晚,
 *     所以这里必须等 user_data 真的被读出来(magic 命中)再装载,
 *     否则会在"user_data 还是空的"时候误判成"没标定过"。 */
static void dc_zero_try_load(void)
{
    if (dc_zero_loaded != 0U) {
        return;
    }
    if (user_data.dc_zero_magic == DC_ZERO_CALIB_MAGIC) {
        dc_current_zero_load();
    }
}

/* 死区: 低于阈值按 0 处理.
 * ★ 2026-10-31: 改成**平均之后**才施加. 原来逐样本施加, 噪声把样本压到
 *   死区以下就直接归 0, 等于把平均值系统性拉低(越靠近死区偏得越多). */
static float dc_apply_deadband(float amps)
{
    if (amps < DC_CURRENT_DEADBAND_AMP) {
        return 0.0f;
    }
    return amps;
}

/* 把一个原始码推进滑动平均窗口, 同时更新本周期 min/max
 *   raw      : 未修正的原始码(只留最近一个, 诊断用)
 *   corrected: 扣掉该路零点后的码 —— **进窗口的是它**
 *   ★ 进窗口的必须是扣零点后的值: 窗口统计(min/max/peak/avg/duty)、
 *     死区、状态机、上报全都建立在窗口上, 偏置留在窗口里就等于没补偿。 */
static void dc_filter_push(uint8_t channel, uint16_t raw, uint16_t corrected)
{
    uint8_t idx = dc_avg_idx[channel];
    uint32_t sum = dc_avg_sum[channel];

    if (dc_avg_cnt[channel] >= DC_CURRENT_AVG_N) {
        /* 窗口已满: 滑出最老的一个样本 */
        sum -= (uint32_t)dc_avg_win[channel][idx];
    } else {
        dc_avg_cnt[channel]++;
    }
    dc_avg_win[channel][idx] = corrected;
    sum += (uint32_t)corrected;
    dc_avg_sum[channel] = sum;
    dc_avg_idx[channel] = (uint8_t)((idx + 1U) % DC_CURRENT_AVG_N);

    dc_raw_code[channel] = raw;
}

/* 一次扫描窗口, 同时算出 5 个量(全部基于**同一个窗口**, 口径一致):
 *   min/max : 窗口内的最小/最大原始码            -> 诊断
 *   peak    : 窗口内最高的 DC_CURRENT_PEAK_TOP_N 个样本的平均 -> 负载电流(导通平台)
 *   avg     : 窗口内全部样本的平均                -> DC 平均电流
 *   duty    : 高于中点 (min+max)/2 的样本占比     -> 斩波占空比
 *
 * ★ 为什么峰值取 top-N 平均而不是单个最大值:
 *   单个最大值会被一颗 ADC 毛刺顶飞(一次 4095 就把上报值顶到 13 A);
 *   top-N 平均既代表"导通平台的真实高度", 又抗单点毛刺。
 *   对直流负载(泵/阀), peak ≈ avg, 语义自动退化成直流电流, 不会失真。
 *
 * 每 200 ms 扫一次 9 路 x 200 个样本, CPU 开销可忽略。 */
static void dc_window_stats(uint8_t channel, uint16_t *min_code, uint16_t *max_code,
                            uint16_t *peak_code, uint16_t *avg_code, uint8_t *duty_pct)
{
    uint8_t cnt = dc_avg_cnt[channel];
    uint8_t idx = dc_avg_idx[channel];
    uint16_t top[DC_CURRENT_PEAK_TOP_N];
    uint8_t  top_n = 0U;
    uint16_t mn = 0xFFFFU;
    uint16_t mx = 0U;
    uint32_t on_cnt = 0U;
    uint16_t mid;
    uint8_t  i;

    for (i = 0U; i < cnt; i++) {
        uint8_t pos = (uint8_t)((idx + DC_CURRENT_AVG_N - cnt + i) % DC_CURRENT_AVG_N);
        uint16_t code = dc_avg_win[channel][pos];
        uint8_t  k;

        if (code < mn) {
            mn = code;
        }
        if (code > mx) {
            mx = code;
        }
        /* top-N 降序插入(样本数少, 直接插入排序) */
        if (top_n < DC_CURRENT_PEAK_TOP_N) {
            uint8_t slot = top_n;

            while ((slot > 0U) && (top[slot - 1U] < code)) {
                slot--;
            }
            for (k = top_n; k > slot; k--) {
                top[k] = top[k - 1U];
            }
            top[slot] = code;
            top_n++;
        } else if (code > top[DC_CURRENT_PEAK_TOP_N - 1U]) {
            uint8_t slot = (uint8_t)(DC_CURRENT_PEAK_TOP_N - 1U);

            while ((slot > 0U) && (top[slot - 1U] < code)) {
                slot--;
            }
            for (k = (uint8_t)(DC_CURRENT_PEAK_TOP_N - 1U); k > slot; k--) {
                top[k] = top[k - 1U];
            }
            top[slot] = code;
        }
    }

    if (cnt == 0U) {
        *min_code = 0U;
        *max_code = 0U;
        *peak_code = 0U;
        *avg_code = 0U;
        *duty_pct = 0U;
        return;
    }

    *min_code = mn;
    *max_code = mx;
    *avg_code = (uint16_t)(dc_avg_sum[channel] / (uint32_t)cnt);

    /* 峰值 = 最高的 top_n 个样本的平均 */
    {
        uint32_t sum = 0U;

        for (i = 0U; i < top_n; i++) {
            sum += top[i];
        }
        *peak_code = (uint16_t)(sum / (uint32_t)top_n);
    }

    /* 占空比: 第二遍扫描, 统计高于中点的样本个数 */
    mid = (uint16_t)(((uint32_t)mn + (uint32_t)mx) / 2U);
    for (i = 0U; i < cnt; i++) {
        uint8_t pos = (uint8_t)((idx + DC_CURRENT_AVG_N - cnt + i) % DC_CURRENT_AVG_N);

        if (dc_avg_win[channel][pos] > mid) {
            on_cnt++;
        }
    }
    *duty_pct = (uint8_t)((on_cnt * 100U) / (uint32_t)cnt);
}

/* 滑动平均后的原始码 */
static uint16_t dc_filter_avg_code(uint8_t channel)
{
    if (dc_avg_cnt[channel] == 0U) {
        return 0U;
    }
    return (uint16_t)(dc_avg_sum[channel] / (uint32_t)dc_avg_cnt[channel]);
}

/* 这一轮要不要采这一路?
 *   - 输出已打开(cmd==1)        -> 必须快采(要抓"导通平台")
 *   - 上次测到过电流             -> 快采(盯住它, 可能是"关不掉")
 *   - 其余(空载)                 -> 慢采(DC_CURRENT_IDLE_SAMPLE_MS),
 *                                    空载通道只是用来发现"关不掉", 不需要 1 ms 采样。
 *   ★ 这是省 CPU 的关键: 典型现场只有 1~2 路带负载。
 *     9 路全带载时 1 ms 一轮 ≈ 6% CPU; 只有 1 路带载时 ≈ 0.7%。 */
static uint8_t dc_channel_due(uint8_t channel, rt_tick_t now)
{
    if (dc_output_on(channel) != 0U) {
        return 1U;
    }
    if ((dc_current_valid[channel] != 0U) &&
        (dc_current_value[channel] > DC_CURRENT_DEADBAND_AMP)) {
        return 1U;
    }
    if ((rt_tick_t)(now - dc_last_sample[channel]) >=
        rt_tick_from_millisecond(DC_CURRENT_IDLE_SAMPLE_MS)) {
        return 1U;
    }
    return 0U;
}

/* 采样一轮: 只采"到期的"通道(见 dc_channel_due)。
 * out[] 返回**瞬时**换算值(故意不施加死区, 见下面), 仅供诊断/兼容用;
 * 对外可用的"当前值"是 dc_current_get(), 返回窗口峰值(负载电流)。 */
int dc_current_read_all(float *out, uint8_t count)
{
    uint8_t index;
    uint8_t done = 0U;
    rt_tick_t now;

    if (out == RT_NULL || count > DC_CURRENT_CHANNEL_MAX) {
        return 0;
    }
    if (dc_current_ready == 0U) {
        return 0;
    }
    now = rt_tick_get();
    for (index = 0U; index < count; index++) {
        int raw;

        out[index] = -1.0f;
        if (dc_channel_due(index, now) == 0U) {
            continue;
        }
        raw = dc_current_read_raw(dc_channel_map[index].adc,
                                  dc_channel_map[index].channel);
        if (raw < 0) {
            if (dc_read_fail[index] < 0xFFU) {
                dc_read_fail[index]++;
            }
            continue;
        }
        dc_read_fail[index] = 0U;
        /* ★ 采样点扣零点: 进窗口的是"扣完零点"的码, dc_raw_code 留原始码 */
        dc_filter_push(index, (uint16_t)raw,
                       dc_apply_zero(index, (uint16_t)raw));
        dc_last_sample[index] = now;
        /* ⚠ 这里给的是**瞬时**值, 故意**不施加死区**:
         *   死区只允许作用在窗口统计之后(见 dc_apply_deadband 的说明),
         *   否则噪声会把单样本压到死区以下, 等于把平均值系统性拉低。
         *   守卫 tools/check_dc_current_filter_guard.py 会检查这条不变量。 */
        out[index] = dc_code_to_amp(dc_apply_zero(index, (uint16_t)raw));
        done++;
    }
    return (int)done;
}

float dc_current_get(dc_current_channel_t channel)
{
    if (channel >= DC_CURRENT_CHANNEL_MAX || dc_current_ready == 0U) {
        return -1.0f;
    }
    if (dc_current_valid[channel] == 0U) {
        return -1.0f;
    }
    return dc_current_value[channel];
}

/* 通道的 DC 平均电流 (安培) = 窗口内全部样本的平均值换算。
 *   与 dc_current_get() 的峰值语义**不同**: 那个是"负载(灯)的工作电流",
 *   这个是"这一路平均带多大电流"(串在回路上量的那个值)。
 *   诊断日志会同时打印两者, 现场拿仪表读数对照时用。 */
float dc_current_get_avg(dc_current_channel_t channel)
{
    if (channel >= DC_CURRENT_CHANNEL_MAX || dc_current_ready == 0U) {
        return -1.0f;
    }
    if (dc_current_valid[channel] == 0U) {
        return -1.0f;
    }
    return dc_current_avg[channel];
}

uint8_t dc_current_is_overload(dc_current_channel_t channel)
{
    if (channel >= DC_CURRENT_CHANNEL_MAX || dc_current_valid[channel] == 0U) {
        return 0U;
    }
    return (dc_current_value[channel] > DC_CURRENT_OVERLOAD_AMP) ? 1U : 0U;
}

uint8_t dc_current_get_status(dc_current_channel_t channel)
{
    if (channel >= DC_CURRENT_CHANNEL_MAX) {
        return (uint8_t)DC_STATUS_UNKNOWN;
    }
    return dc_detect[channel].rep_state;
}

/* --------------------------------------------------------------------------
 * 状态机
 * ------------------------------------------------------------------------ */

/* 该路的输出命令态: 1 = 已打开, 0 = 已关断.
 * 读的是 MCU 自己驱动的 GPIO 电平(= 我们命令它开还是关), 和 fishFullDevice
 * 读输出锁存值是同一个意思: 判定"输出是否打开", 不判定负载是否真的在跑
 * (那件事交给电流). */
static uint8_t dc_output_on(uint8_t channel)
{
    GPIO_PinState state;

    switch (channel) {
    case DC_CURRENT_DC1: state = HAL_GPIO_ReadPin(OUT1_GPIO_Port, OUT1_Pin); break;
    case DC_CURRENT_DC2: state = HAL_GPIO_ReadPin(OUT2_GPIO_Port, OUT2_Pin); break;
    case DC_CURRENT_DC3: state = HAL_GPIO_ReadPin(OUT3_GPIO_Port, OUT3_Pin); break;
    case DC_CURRENT_DC4: state = HAL_GPIO_ReadPin(OUT4_GPIO_Port, OUT4_Pin); break;
    case DC_CURRENT_DC5: state = HAL_GPIO_ReadPin(OUT5_GPIO_Port, OUT5_Pin); break;
    case DC_CURRENT_DC6: state = HAL_GPIO_ReadPin(OUT6_GPIO_Port, OUT6_Pin); break;
    case DC_CURRENT_DC7: state = HAL_GPIO_ReadPin(OUT7_GPIO_Port, OUT7_Pin); break;
    case DC_CURRENT_DC8: state = HAL_GPIO_ReadPin(OUT8_GPIO_Port, OUT8_Pin); break;
    case DC_CURRENT_DC9: state = HAL_GPIO_ReadPin(Germicidal_POWER_GPIO_Port,
                                                   Germicidal_POWER_Pin); break;
    default: return 0U;
    }
    return (state == GPIO_PIN_SET) ? 1U : 0U;
}

/* ★ 2026-11-18: 产线标定要能主动给某一路通电(平时业务代码才动输出)。
 *   只在标定模式里调用。 */
static void dc_output_set(uint8_t channel, uint8_t on)
{
    GPIO_PinState st = (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;

    switch (channel) {
    case DC_CURRENT_DC1: HAL_GPIO_WritePin(OUT1_GPIO_Port, OUT1_Pin, st); break;
    case DC_CURRENT_DC2: HAL_GPIO_WritePin(OUT2_GPIO_Port, OUT2_Pin, st); break;
    case DC_CURRENT_DC3: HAL_GPIO_WritePin(OUT3_GPIO_Port, OUT3_Pin, st); break;
    case DC_CURRENT_DC4: HAL_GPIO_WritePin(OUT4_GPIO_Port, OUT4_Pin, st); break;
    case DC_CURRENT_DC5: HAL_GPIO_WritePin(OUT5_GPIO_Port, OUT5_Pin, st); break;
    case DC_CURRENT_DC6: HAL_GPIO_WritePin(OUT6_GPIO_Port, OUT6_Pin, st); break;
    case DC_CURRENT_DC7: HAL_GPIO_WritePin(OUT7_GPIO_Port, OUT7_Pin, st); break;
    case DC_CURRENT_DC8: HAL_GPIO_WritePin(OUT8_GPIO_Port, OUT8_Pin, st); break;
    case DC_CURRENT_DC9: HAL_GPIO_WritePin(Germicidal_POWER_GPIO_Port,
                                           Germicidal_POWER_Pin, st); break;
    default: break;
    }
}

/* ---- 产线零点标定(2026-11-18) -------------------------------------------
 * 触发条件: KEY1~KEY4 **任意一个**短接到 3V3(H1 奇数脚)。机型配置已废弃,
 *   这四个键现在专职做标定触发, 产线只需插一个跳线。
 *   ⚠ 标定会依次给 9 路通电, 出厂前必须拔掉跳线; 漏拔会导致每次开机都标定。
 * 为什么必须"通电且空载": INA180 的失调随共模电压变化, 输出关断时共模≈0V,
 *   打开时≈24V, 只有打开状态的零点才能修正"打开但没接负载"的假电流。
 * 流程: 依次给 9 路通电 1.2 s -> 采样 120 次取平均 -> 写零点 -> 断电,
 *   全部完成后落盘。约 20 秒。
 * ------------------------------------------------------------------------ */
#define DC_CAL_SETTLE_MS   1200U
#define DC_CAL_SAMPLES     120U
#define DC_CAL_SAMPLE_MS   5U
/* 任意一个 KEY 短接即触发(机型配置已删除, 这些键不再表示型号) */

static void dc_boot_calibrate(void)
{
    uint8_t ch;
    uint8_t i;
    uint16_t n;
    uint32_t sum;
    int raw_code;
    uint16_t avg_code;
    uint16_t mv;

    rt_kprintf("\r\n[DC CAL] factory calibration mode (KEY=0x%x)\r\n", Hardware_Mode);
    rt_kprintf("[DC CAL] disconnect ALL loads on DC1..DC9! starting in 3s...\r\n");
    for (ch = 0U; ch < DC_CURRENT_CHANNEL_MAX; ch++) {
        dc_output_set(ch, 0U);
    }
    rt_thread_mdelay(3000);

    for (ch = 0U; ch < DC_CURRENT_CHANNEL_MAX; ch++) {
        uint16_t peak_code = 0U;
        uint16_t resid_code = 0U;
        uint16_t resid;
        uint16_t c;
        uint8_t j;

        dc_output_set(ch, 1U);
        rt_thread_mdelay(DC_CAL_SETTLE_MS);
        sum = 0U;
        n = 0U;
        for (i = 0U; i < DC_CAL_SAMPLES; i++) {
            raw_code = dc_current_read_raw(dc_channel_map[ch].adc,
                                           dc_channel_map[ch].channel);
            if (raw_code >= 0) {
                c = (uint16_t)raw_code;
                sum += (uint32_t)c;
                if (c > peak_code) {
                    peak_code = c;
                }
                n++;
            }
            rt_thread_mdelay(DC_CAL_SAMPLE_MS);
        }
        if (n == 0U) {
            dc_output_set(ch, 0U);
            rt_kprintf("[DC CAL] %s READ FAIL, keep old zero\r\n",
                       dc_channel_map[ch].label);
            continue;
        }

        /* ★ 2026-11-24: 上报值用的是**窗口峰值**, 标定必须用同一个统计量。
         *   以前用平均值: 峰值与平均值之间那段噪声/尖峰被完整保留成假电流,
         *   现场表现就是"标定后空载读数比不标还大"。 */
        avg_code = (uint16_t)(sum / n);
        mv = (uint16_t)dc_code_to_mv(peak_code);
        dc_current_zero_set(ch, mv);

        /* 验证: 输出仍开着, 再采半窗, 看残余峰值(应为 0 附近) */
        for (j = 0U; j < (uint8_t)(DC_CAL_SAMPLES / 2U); j++) {
            raw_code = dc_current_read_raw(dc_channel_map[ch].adc,
                                           dc_channel_map[ch].channel);
            if ((raw_code >= 0) && ((uint16_t)raw_code > resid_code)) {
                resid_code = (uint16_t)raw_code;
            }
            rt_thread_mdelay(DC_CAL_SAMPLE_MS);
        }
        dc_output_set(ch, 0U);

        resid = (resid_code > dc_zero_code[ch])
                    ? (uint16_t)(resid_code - dc_zero_code[ch]) : 0U;
        rt_kprintf("[DC CAL] %s zero=%u mV | avg=%u peak=%u | residual=%u mA\r\n",
                   dc_channel_map[ch].label, (unsigned)mv,
                   (unsigned)avg_code, (unsigned)peak_code,
                   (unsigned)((dc_code_to_amp(resid) * 1000.0f) + 0.5f));
        if (dc_code_to_amp(resid) > 0.30f) {
            rt_kprintf("[DC CAL]   ^ 残余偏大: 该路可能仍有负载, 或噪声过大\r\n");
        }
    }

    if (dc_current_zero_save() != 0U) {
        rt_kprintf("[DC CAL] done, zero offsets saved\r\n");
    } else {
        rt_kprintf("[DC CAL] done, but save FAILED (lost on power loss)\r\n");
    }
    rt_kprintf("[DC CAL] remove the 4 jumpers and power-cycle\r\n\r\n");
}

/* 取中位数(抗偶发离群). n <= DC_DETECT_MEDIAN_N */
static float dc_median(const float *value, uint8_t n)
{
    float sorted[DC_DETECT_MEDIAN_N];
    uint8_t i;
    uint8_t j;

    if (n == 0U) {
        return 0.0f;
    }
    for (i = 0U; i < n; i++) {
        sorted[i] = value[i];
    }
    for (i = 1U; i < n; i++) {
        float key = sorted[i];
        j = i;
        while ((j > 0U) && (sorted[j - 1U] > key)) {
            sorted[j] = sorted[j - 1U];
            j--;
        }
        sorted[j] = key;
    }
    return sorted[n / 2U];
}

/* 状态机推进一步.
 *   cmd   : 输出命令态 (1=已打开, 0=已关断)
 *   valid : 本次采样是否有效
 *   amp   : 本次的**平均**电流(A), 无效时无意义 */
static void dc_detect_update(uint8_t channel, uint8_t cmd, uint8_t valid, float amp)
{
    dc_detect_t *det = &dc_detect[channel];
    uint8_t previous;

    /* 1) 输出状态变化 → 全部重新起算.
     *    刚打开: 内部状态回到 UNKNOWN 重新确认, 但**上报状态保持上一次的值**
     *    (云端不会看到"1 → 0 → 2"这种假三段式).
     *    刚关闭: 关断是确定结论(是我们命令它关的) → 立即上报 1. */
    if ((det->cmd_init == 0U) || (det->last_cmd != cmd)) {
        det->cmd_init = 1U;
        det->last_cmd = cmd;
        det->on_cnt = 0U;
        det->off_cnt = 0U;
        det->leak_cnt = 0U;
        det->hist_cnt = 0U;
        det->hist_idx = 0U;
        det->unknown_ticks = 0U;
        det->settle_ticks = DC_DETECT_SETTLE_TICKS;
        if (cmd == 0U) {
            det->det_state = (uint8_t)DC_STATUS_OFF;
            det->rep_state = (uint8_t)DC_STATUS_OFF;
        } else {
            det->det_state = (uint8_t)DC_STATUS_UNKNOWN;
        }
        return;
    }

    /* 2) 刚切换后的稳定期: 只观察, 不判定.
     *    ★ 滑动平均有 500 ms 的尾巴(负载关掉后平均电流要 500 ms 才降下来),
     *      所以稳定期要盖住平均窗口, 否则刚打开就先判"没电流". */
    if (det->settle_ticks > 0U) {
        det->settle_ticks--;
        det->on_cnt = 0U;
        det->off_cnt = 0U;
        det->leak_cnt = 0U;
        return;
    }

    /* 3) 数据不可信(读失败 / 采样停更):
     *    明确上报"数据不可用"(0), 不用无效值去更新计数, 也不误报"打开但无电流".
     *    连续 2 秒读不到才真的把上报状态改成 0(单次抖动不算故障). */
    if (valid == 0U) {
        det->on_cnt = 0U;
        det->off_cnt = 0U;
        det->leak_cnt = 0U;
        det->hist_cnt = 0U;
        det->hist_idx = 0U;
        det->det_state = (uint8_t)DC_STATUS_UNKNOWN;
        if (det->unknown_ticks < 0xFFU) {
            det->unknown_ticks++;
        }
        if (det->unknown_ticks >= DC_DETECT_UNKNOWN_TICKS) {
            det->rep_state = (uint8_t)DC_STATUS_UNKNOWN;
        }
        return;
    }
    det->unknown_ticks = 0U;

    /* 4) 有效样本: 5 点中位数 → 阈值 + 连续确认 + 迟滞 */
    det->hist[det->hist_idx] = amp;
    det->hist_idx = (uint8_t)((det->hist_idx + 1U) % DC_DETECT_MEDIAN_N);
    if (det->hist_cnt < DC_DETECT_MEDIAN_N) {
        det->hist_cnt++;
    }
    {
        float median = dc_median(det->hist, det->hist_cnt);

        if (cmd == 0U) {
            /* 已关断: 物理上必然无电流; 若仍测到 → 4(关不掉) */
            det->on_cnt = 0U;
            det->off_cnt = 0U;
            if (median >= DC_CURRENT_LOAD_ENTER_AMP) {
                if (det->leak_cnt < 0xFFU) {
                    det->leak_cnt++;
                }
                if (det->leak_cnt >= DC_DETECT_LEAK_CONFIRM_N) {
                    det->det_state = (uint8_t)DC_STATUS_OFF_BUT_CURRENT;
                }
            } else if (median <= DC_CURRENT_LOAD_EXIT_AMP) {
                det->leak_cnt = 0U;
                det->det_state = (uint8_t)DC_STATUS_OFF;
            }
            /* 迟滞带内: 维持已确认状态 */
        } else {
            if (median >= DC_CURRENT_LOAD_ENTER_AMP) {
                det->off_cnt = 0U;
                if (det->on_cnt < 0xFFU) {
                    det->on_cnt++;
                }
                if (det->on_cnt >= DC_DETECT_ON_CONFIRM_N) {
                    det->det_state = (uint8_t)DC_STATUS_ON_OK;
                }
            } else if (median <= DC_CURRENT_LOAD_EXIT_AMP) {
                det->on_cnt = 0U;
                if (det->off_cnt < 0xFFU) {
                    det->off_cnt++;
                }
                if (det->off_cnt >= DC_DETECT_OFF_CONFIRM_N) {
                    det->det_state = (uint8_t)DC_STATUS_ON_NO_CURRENT;
                }
            } else {
                /* 迟滞带内: 维持已确认状态, 两侧计数都清 */
                det->on_cnt = 0U;
                det->off_cnt = 0U;
            }
        }
    }

    /* 5) 上报状态: 1/2/3/4 是确定结论, 立刻上报; 0 走上面的 2 秒去抖 */
    previous = det->rep_state;
    if (det->det_state != (uint8_t)DC_STATUS_UNKNOWN) {
        det->rep_state = det->det_state;
    }
    if (det->rep_state != previous) {
        /* ⚠ rt_kprintf **不支持 %f**: RT-Thread 的 rt_vsnprintf 只有整数分支,
         *   遇到 'f' 走 default —— 原样打印 "%f" 而且**不消费这个参数**,
         *   后面的变参会整体错位. 浮点一律转成整数毫安打印. */
        rt_kprintf("[DC current] %s status %u -> %u (cmd=%u amp=%u mA)\r\n",
                   dc_channel_map[channel].label, (unsigned)previous,
                   (unsigned)det->rep_state, (unsigned)cmd,
                   (unsigned)((amp * 1000.0f) + 0.5f));
    }
}

void dc_current_report(void)
{
    /* ★ 静态区: 结构体上报后一条 JSON 约 400 字节, 别放栈上
     *   (采样线程栈只有 1536). */
    static char payload[512];
    uint8_t index;
    int offset;
    int written_now;

    offset = snprintf(payload, sizeof(payload), "{");
    if (offset < 0 || (size_t)offset >= sizeof(payload)) {
        return;
    }
    for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
        /* 采样无效时电流填 0.00, 但状态码会是 0(数据不可用),
         * 由状态码表达"这个值不可信", 不用 null(阿里云 struct 子属性收 null 有风险).
         * ★ 2026-10-31: 这里填的是**滑动平均**值, 不是瞬时值 —— 瞬时值上报
         *   就是"数值很乱/经常 0"的根因. */
        float amp = (dc_current_valid[index] != 0U) ? dc_current_value[index] : 0.0f;

        written_now = snprintf(&payload[offset], sizeof(payload) - (size_t)offset,
                               "%s\"%s\":{\"%s\":%.2f,\"%s\":%u}",
                               (index == 0U) ? "" : ",",
                               dc_channel_map[index].prop,
                               DC_PROP_FIELD_CURRENT,
                               amp,
                               DC_PROP_FIELD_STATUS,
                               (unsigned)dc_detect[index].rep_state);
        if (written_now < 0) {
            return;
        }
        offset += written_now;
        if ((size_t)offset >= sizeof(payload)) {
            return;
        }
    }
    {
        int tail = snprintf(&payload[offset], sizeof(payload) - (size_t)offset, "}");
        if (tail < 0 || (size_t)(offset + tail) >= sizeof(payload)) {
            return;
        }
        offset += tail;
    }
    Aliyun_Property_Reported(payload);
    /* ★ 不再重复打印整条 JSON (2026-10-30): 上面 Aliyun_Property_Reported()
     *   已经把同一份内容打过一遍("[MQTT] {...}"), 再打一份纯属日志噪音. */
}

/* 诊断: 把"原始码"摊开给现场看.
 * 只打有活动的通道(输出开着 / 有电流 / 判定为关不掉), 空载通道不刷屏.
 * ⚠ rt_kprintf 不支持 %f, 一律用整数毫安.
 *
 * ★ 五个数一起看, 现场一眼就知道负载是什么性质:
 *   raw/rawmv : **未修正**的原始码 / INA180 输出电压(mV) —— 恒定偏置 = 零点漂移
 *   zero      : 该路已标定的零点(mV 与码) —— 标定/复检都靠它
 *   win       : 窗口(已扣零点)的 min..max
 *   avg       : 窗口平均(= DC 平均电流, 串表量的那个值)
 *   peak      : 窗口 top-4 平均(= 负载/灯的工作电流, **上报的就是它**)
 *   duty      : 高于中点的样本占比(斩波占空比)
 *   duty 在 20~80 之间 => 明显的斩波负载, 此时 avg 会明显低于 peak(正常现象)。
 */
static void dc_current_diag(void)
{
    uint8_t index;

    for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
        uint8_t cmd = dc_output_on(index);
        uint8_t st = dc_detect[index].rep_state;
        uint8_t valid = dc_current_valid[index];

        if ((cmd == 0U) && (st != (uint8_t)DC_STATUS_OFF_BUT_CURRENT) &&
            ((valid == 0U) || (dc_current_value[index] <= DC_CURRENT_DEADBAND_AMP))) {
            continue;
        }
        if (valid == 0U) {
            rt_kprintf("[DC diag] %s cmd=%u st=%u READ FAIL\r\n",
                       dc_channel_map[index].label, (unsigned)cmd, (unsigned)st);
            continue;
        }
        /* ★ 2026-11-17: 这里的格式串曾经比参数多一个 %u, 导致 duty 打出
         *   10001% 之类的垃圾值, peak 的 mA 也跟着错位。改成一一对应。 */
        rt_kprintf("[DC diag] %s cmd=%u st=%u raw=%u rawmv=%u zero=%u(%u) "
                   "win=%u[%u..%u] avg=%u mA peak=%u(%u mA) duty=%u%%\r\n",
                   dc_channel_map[index].label, (unsigned)cmd, (unsigned)st,
                   (unsigned)dc_raw_code[index],
                   (unsigned)dc_code_to_mv(dc_raw_code[index]),
                   (unsigned)dc_zero_mv[index],
                   (unsigned)dc_zero_code[index],
                   (unsigned)dc_filter_avg_code(index),
                   (unsigned)dc_min_code[index],
                   (unsigned)dc_max_code[index],
                   (unsigned)((dc_current_avg[index] * 1000.0f) + 0.5f),
                   (unsigned)dc_peak_code[index],
                   (unsigned)((dc_current_value[index] * 1000.0f) + 0.5f),
                   (unsigned)dc_duty_pct[index]);
    }
}

/* 9 路状态码的滚动签名: 任一路 rep_state 变化 -> 立即补报一次。
 * ★ 降频到 300 s 后, 如果只按周期报, "泵刚启动/刚停机/刚报故障"最多要等 5 分钟
 *   才上云; 状态码本身已经被 DETECT_ON/OFF_CONFIRM 去抖过, 不会抖成刷屏。 */
static uint32_t dc_state_signature(void)
{
    uint32_t sig = 0U;
    uint8_t i;

    for (i = 0U; i < DC_CURRENT_CHANNEL_MAX; i++) {
        sig = sig * 31U + (uint32_t)(dc_detect[i].rep_state & 0x0FU);
    }
    return sig;
}

static void dc_current_thread(void *parameter)
{
    float values[DC_CURRENT_CHANNEL_MAX];
    rt_tick_t last_tick = rt_tick_get();
    rt_tick_t last_report = rt_tick_get();
    rt_tick_t last_diag = rt_tick_get();
    uint32_t last_state_sig = 0xFFFFFFFFU;
    uint8_t index;

    (void)parameter;

    rt_thread_mdelay(1000);

    /* ★ 2026-11-18: 产线标定模式 —— 只有 KEY1~KEY4 全短接才进入 */
    if (Hardware_Mode != 0U) {
        dc_boot_calibrate();
    }

    while (1) {
        /* 1) 快速采样(1~2 ms, 带随机抖动): 取原始码并推进窗口.
         *    只采"到期的"通道 —— 带负载的每轮都采(要抓导通平台),
         *    空载的 100 ms 采一次即可(省 CPU)。 */
        (void)dc_current_read_all(values, DC_CURRENT_CHANNEL_MAX);

        /* 2) 200 ms 节拍: 刷新"当前值"(平均后) + 跑状态机.
         *    节拍不变 => 状态判定的时间常量与原来一致(开 0.6 s / 关 1.0 s)。 */
        if ((rt_tick_t)(rt_tick_get() - last_tick) >=
            rt_tick_from_millisecond(DC_CURRENT_TICK_MS)) {
            last_tick = rt_tick_get();
            /* 零点装载: main() 的 read_connect_data() 比 INIT_APP_EXPORT 晚,
             * 这里轮询等它把 user_data 读出来(见 dc_zero_try_load)。 */
            dc_zero_try_load();
            for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
                uint8_t valid;
                float amp;     /* 负载电流(峰值语义) —— 对外上报的值 */
                float avg_amp; /* DC 平均电流 —— 诊断用 */

                /* 零点刚被改过: 这一路的窗口里混着"扣零点前"的旧样本,
                 * 先清掉再统计(由 DC 线程自己做, 不与 shell 线程抢)。 */
                if (dc_zero_reset_pending[index] != 0U) {
                    dc_zero_reset_pending[index] = 0U;
                    memset(dc_avg_win[index], 0, sizeof(dc_avg_win[index]));
                    dc_avg_sum[index] = 0U;
                    dc_avg_cnt[index] = 0U;
                    dc_avg_idx[index] = 0U;
                }

                if ((dc_read_fail[index] != 0U) || (dc_avg_cnt[index] == 0U)) {
                    valid = 0U;
                    amp = 0.0f;
                    avg_amp = 0.0f;
                    dc_current_valid[index] = 0U;
                    dc_current_value[index] = 0.0f;
                    dc_current_avg[index] = 0.0f;
                } else {
                    uint16_t mn = 0U;
                    uint16_t mx = 0U;
                    uint16_t peak = 0U;
                    uint16_t avg_code = 0U;
                    uint8_t  duty = 0U;

                    /* 一次扫描算出 min/max/peak/avg/duty(同一个窗口, 口径一致) */
                    dc_window_stats(index, &mn, &mx, &peak, &avg_code, &duty);
                    dc_min_code[index] = mn;
                    dc_max_code[index] = mx;
                    dc_peak_code[index] = peak;
                    dc_duty_pct[index] = duty;

                    valid = 1U;
                    avg_amp = dc_code_to_amp(avg_code);
                    /* ★ 上报值 = **负载电流**(窗口峰值);
                     *   死区在窗口统计**之后**才施加(不是逐样本)。 */
                    amp = dc_apply_deadband(dc_code_to_amp(peak))/10;
                    dc_current_valid[index] = 1U;
                    dc_current_value[index] = amp;
                    dc_current_avg[index] = avg_amp;
                }
                dc_detect_update(index, dc_output_on(index), valid, amp);
            }
            for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
                if ((dc_current_valid[index] != 0U) &&
                    (dc_current_value[index] > DC_CURRENT_OVERLOAD_AMP)) {
                    rt_kprintf("[DC current] %s overload: %u mA\r\n",
                               dc_channel_map[index].label,
                               (unsigned)((dc_current_value[index] * 1000.0f) + 0.5f));
                }
            }
        }

        /* 3) 原始码诊断日志(本地串口, DC_CURRENT_DIAG_MS = 10 s).
         *    与云端上报**分开节拍**: 云端已经降到 60 s, 但排查 DC9 必须还能
         *    看到 raw 的波动范围和占空比, 所以诊断保持 10 s 一行
         *    (只打有活动的通道)。 */
        if ((rt_tick_t)(rt_tick_get() - last_diag) >=
            rt_tick_from_millisecond(DC_CURRENT_DIAG_MS)) {
            last_diag = rt_tick_get();
            dc_current_diag();
        }

        /* 4) 云端上报: 300 s 周期 **或** 任一路状态码变化(立即补报) */
        {
            uint32_t sig = dc_state_signature();
            if ((sig != last_state_sig) ||
                ((rt_tick_t)(rt_tick_get() - last_report) >=
                 rt_tick_from_millisecond(DC_CURRENT_REPORT_MS))) {
                last_state_sig = sig;
                last_report = rt_tick_get();
                dc_current_report();
            }
        }
        /* ★ 间隔带抖动: 相位在斩波周期上扫开, 窗口里才抓得到"导通平台" */
        rt_thread_mdelay(dc_next_interval_ms());
    }
}

int dc_current_init(void)
{
    rt_thread_t thread;

    if (dc_current_ready != 0U) {
        return RT_EOK;
    }
    memset(dc_current_value, 0, sizeof(dc_current_value));
    memset(dc_current_valid, 0, sizeof(dc_current_valid));
    memset(dc_detect, 0, sizeof(dc_detect));
    memset(dc_avg_win, 0, sizeof(dc_avg_win));
    memset(dc_avg_sum, 0, sizeof(dc_avg_sum));
    memset(dc_avg_cnt, 0, sizeof(dc_avg_cnt));
    memset(dc_avg_idx, 0, sizeof(dc_avg_idx));
    memset(dc_raw_code, 0, sizeof(dc_raw_code));
    memset(dc_read_fail, 0, sizeof(dc_read_fail));
    memset(dc_current_avg, 0, sizeof(dc_current_avg));
    memset(dc_peak_code, 0, sizeof(dc_peak_code));
    memset(dc_min_code, 0, sizeof(dc_min_code));
    memset(dc_max_code, 0, sizeof(dc_max_code));
    memset(dc_duty_pct, 0, sizeof(dc_duty_pct));
    memset(dc_last_sample, 0, sizeof(dc_last_sample));
    memset(dc_zero_mv, 0, sizeof(dc_zero_mv));
    memset(dc_zero_code, 0, sizeof(dc_zero_code));
    memset(dc_zero_reset_pending, 0, sizeof(dc_zero_reset_pending));
    dc_zero_loaded = 0U;
    dc_rand_state = 0x13572468U;
    dc_current_ready = 1U;

    thread = rt_thread_create("DC_CURRENT", dc_current_thread, RT_NULL,
                               DC_CURRENT_THREAD_STACK, DC_CURRENT_THREAD_PRIO,
                               DC_CURRENT_TIMESLICE);
    if (thread == RT_NULL) {
        dc_current_ready = 0U;
        rt_kprintf("[DC current] thread creation failed\r\n");
        return -RT_ERROR;
    }
    rt_thread_startup(thread);
    rt_kprintf("[DC current] monitoring started (%d channels, struct report, "
               "sample=%u~%u ms, window=%u ms, peak semantics, "
               "report=%u s, diag=%u s)\r\n",
               (int)DC_CURRENT_CHANNEL_MAX,
               (unsigned)DC_CURRENT_SAMPLE_MS,
               (unsigned)(DC_CURRENT_SAMPLE_MS + DC_CURRENT_SAMPLE_JITTER_MS),
               (unsigned)(DC_CURRENT_AVG_N * DC_CURRENT_SAMPLE_MS),
               (unsigned)(DC_CURRENT_REPORT_MS / 1000U),
               (unsigned)(DC_CURRENT_DIAG_MS / 1000U));
    return RT_EOK;
}

INIT_APP_EXPORT(dc_current_init);

/* --------------------------------------------------------------------------
 * shell 命令
 *
 *   dc                 打印 9 路当前状态(原始码 / mV / 零点 / 电流 / 状态码)
 *   dc mv <ch>         打印某路的原始码与 INA180 输出电压(mV)
 *   dc zero            打印 9 路零点
 *   dc zero <ch>       把某路**当前**采样记成该路零点(并落盘)
 *   dc zero <ch> force 输出没打开也标(不推荐: 共模不同, 零点会偏)
 *   dc zero clear      清除全部零点(并落盘)
 *   dc zero save       重新落盘
 *
 *   ★ 标定步骤(每路一次):
 *       1) 该路**输出打开**, 端子**不接任何负载**;
 *       2) 执行 `dc zero <ch>` —— 固件现场采一次原始码, 换算成 mV 存进
 *          struct User_data(与配网数据同一次写入);
 *       3) 9 路各做一次。
 *   ⚠ 零点随温度漂移(共模误差随温度变), 标定要在**工作温度**下做。
 *   ⚠ 零点必须在**输出打开**时标: INA180 的失调/CMRR 误差取决于共模电压,
 *     输出关着时感测节点不在 24V 附近, 标出来的零点没有意义。
 * ------------------------------------------------------------------------ */
static void dc_print_channels(void)
{
    uint8_t index;

    for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
        rt_kprintf("%s cmd=%u st=%u raw=%u rawmv=%u zero=%u(%u) cur=%u mA\r\n",
                   dc_channel_map[index].label,
                   (unsigned)dc_output_on(index),
                   (unsigned)dc_detect[index].rep_state,
                   (unsigned)dc_current_get_raw_code(index),
                   (unsigned)dc_current_get_raw_mv(index),
                   (unsigned)dc_zero_mv[index],
                   (unsigned)dc_zero_code[index],
                   (unsigned)((dc_current_value[index] * 1000.0f) + 0.5f));
    }
}

static void dc_print_zeros(void)
{
    uint8_t index;

    for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
        rt_kprintf("%s zero=%u mV (%u code)\r\n",
                   dc_channel_map[index].label,
                   (unsigned)dc_zero_mv[index],
                   (unsigned)dc_zero_code[index]);
    }
}

void dc(int argc, char **argv)
{
    if (argc == 1) {
        dc_print_channels();
        return;
    }

    if (strcmp(argv[1], "zero") == 0) {
        if (argc == 2) {
            dc_print_zeros();
            return;
        }
        if (argc == 3 && (strcmp(argv[2], "show") == 0)) {
            dc_print_zeros();
            return;
        }
        if (argc == 3 && (strcmp(argv[2], "clear") == 0)) {
            dc_current_zero_clear();
            rt_kprintf("[DC zero] cleared\r\n");
            return;
        }
        if (argc == 3 && (strcmp(argv[2], "save") == 0)) {
            (void)dc_current_zero_save();
            rt_kprintf("[DC zero] saved to flash\r\n");
            return;
        }
        /* ★ 2026-11-17: 引导式标定 —— 用窗口平均, 比单个采样点稳。
         *   用法: dc zero cal <1..9>   (输出必须先打开, 且断开负载)
         *   原因: INA180 失调随共模电压变化, 输出关闭时共模≈0V、打开时≈24V,
         *         所以"关闭时学到的零点"对打开状态无效。 */
        if ((argc == 4) && (strcmp(argv[2], "cal") == 0)) {
            long ch = strtol(argv[3], RT_NULL, 10);
            uint8_t index;
            uint16_t raw_code;
            uint16_t mv;

            if ((ch < 1) || (ch > (long)DC_CURRENT_CHANNEL_MAX)) {
                rt_kprintf("usage: dc zero cal <1..%u>\r\n",
                           (unsigned)DC_CURRENT_CHANNEL_MAX);
                return;
            }
            index = (uint8_t)(ch - 1L);
            if (dc_output_on(index) == 0U) {
                rt_kprintf("[DC zero] %s output is off -- offset only shows up at 24V common mode,\r\n"
                           "          turn that output ON with no load, then run: dc zero cal %ld\r\n",
                           dc_channel_map[index].label, ch);
                return;
            }
            if (dc_avg_cnt[index] < 100U) {
                rt_kprintf("[DC zero] %s not enough samples (just turned on?), retry in 1s\r\n",
                           dc_channel_map[index].label);
                return;
            }
            /* 窗口平均是"扣完旧零点"的码, 加回去得到原始平均码 */
            raw_code = (uint16_t)(dc_filter_avg_code(index) + dc_zero_code[index]);
            mv = (uint16_t)dc_code_to_mv(raw_code);
            rt_kprintf("[DC zero] %s before: avg raw=%u code (%u mV) -> %u mA\r\n",
                       dc_channel_map[index].label, (unsigned)raw_code, (unsigned)mv,
                       (unsigned)((dc_code_to_amp(raw_code) * 1000.0f) + 0.5f));
            dc_current_zero_set(index, mv);
            if (dc_current_zero_save() == 0U) {
                rt_kprintf("[DC zero] %s zero=%u mV updated (save FAILED, lost on power loss)\r\n",
                           dc_channel_map[index].label, (unsigned)mv);
            } else {
                rt_kprintf("[DC zero] %s zero=%u mV calibrated and saved; no-load reading should return to 0\r\n",
                           dc_channel_map[index].label, (unsigned)mv);
            }
            return;
        }

        if ((argc == 3) || ((argc == 4) && (strcmp(argv[3], "force") == 0))) {
            long ch = strtol(argv[2], RT_NULL, 10);
            uint8_t index;
            int raw;

            if ((ch < 1) || (ch > (long)DC_CURRENT_CHANNEL_MAX)) {
                rt_kprintf("usage: dc zero <1..%u> [force]\r\n",
                           (unsigned)DC_CURRENT_CHANNEL_MAX);
                return;
            }
            index = (uint8_t)(ch - 1L);
            if ((dc_output_on(index) == 0U) && (argc != 4)) {
                rt_kprintf("[DC zero] %s output is off -- zero must be calibrated with output ON"
                           " (24V common mode). add force to override\r\n",
                           dc_channel_map[index].label);
                return;
            }
            /* ★ 用采样线程的**最近一次原始码**, 不在这里再开一次 ADC:
             *   ADC 实例(hadc2/hadc3)是采样线程独占的, shell 并发访问会
             *   HAL_ADC_Start 失败, 严重时把采样线程正在做的那次转换搅乱。
             *   输出打开时该路是 1 ms 快采样, 最近一次原始码只有几 ms 新鲜度,
             *   而零点本身是个恒定的直流偏置 —— 用最近一次完全够。 */
            if (dc_avg_cnt[index] == 0U) {
                rt_kprintf("[DC zero] %s no samples yet (just turned on?), retry in 1s\r\n",
                           dc_channel_map[index].label);
                return;
            }
            raw = (int)dc_current_get_raw_code(index);
            dc_current_zero_set(index, (uint16_t)dc_current_get_raw_mv(index));
            if (dc_current_zero_save() == 0U) {
                rt_kprintf("[DC zero] %s zero updated (not saved)\r\n",
                           dc_channel_map[index].label);
                return;
            }
            rt_kprintf("[DC zero] %s zero = %u mV (raw=%u code, code=%u) saved\r\n",
                       dc_channel_map[index].label,
                       (unsigned)dc_zero_mv[index],
                       (unsigned)raw,
                       (unsigned)dc_zero_code[index]);
            return;
        }
        rt_kprintf("usage: dc zero [<1..%u> [force] | cal <ch> | show | save | clear]\r\n",
                   (unsigned)DC_CURRENT_CHANNEL_MAX);
        return;
    }

    if ((argc == 3) && (strcmp(argv[1], "mv") == 0)) {
        long ch = strtol(argv[2], RT_NULL, 10);

        if ((ch < 1) || (ch > (long)DC_CURRENT_CHANNEL_MAX)) {
            rt_kprintf("usage: dc mv <1..%u>\r\n",
                       (unsigned)DC_CURRENT_CHANNEL_MAX);
            return;
        }
        rt_kprintf("%s raw=%u code, INA180 out=%u mV\r\n",
                   dc_channel_map[(uint8_t)(ch - 1L)].label,
                   (unsigned)dc_current_get_raw_code((uint8_t)(ch - 1L)),
                   (unsigned)dc_current_get_raw_mv((uint8_t)(ch - 1L)));
        return;
    }

    rt_kprintf("usage: dc | dc mv <1..%u> | dc zero [<1..%u> [force] | show | "
               "save | clear]\r\n",
               (unsigned)DC_CURRENT_CHANNEL_MAX,
               (unsigned)DC_CURRENT_CHANNEL_MAX);
}
MSH_CMD_EXPORT(dc, DC current monitor and zero calibration);
