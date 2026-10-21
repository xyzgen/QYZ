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
 * 硬件 (hardware/new_board.net):
 *   每路 DC 输出 (JDn_OUT) 串一只 RE1206F1R005 分流电阻 (5 mΩ),
 *   再由 INA180A2 (增益 50 V/V) 做高边采样, 输出经 1K/100K 偏置网络
 *   送到 STM32 ADC 引脚 (24V_IADCx 网络)。
 *
 * 换算:  I = V_out / (增益 × 分流电阻)
 *              = (raw / 4095 × 3.3V) / (50 × 0.005Ω)
 *              = raw × 3.223 mA
 *   满量程 4095 -> 13.2 A, 1 LSB ≈ 3.2 mA。
 *
 * 通道与 ADC 实例的对应关系 (STM32F429 ADC 通道分布决定, 见 Core/Src/adc.c):
 *   ADC3 只能覆盖 PA0/PA1/PF6~PF10; PA5~PA7/PB0/PB1/PC4/PC5 只能走 ADC1/ADC2,
 *   而 ADC1 已被 PH/NTC 占用, 故这 3 路走 ADC2。
 * ========================================================================== */

#define DC_CURRENT_ADC_FULL_SCALE   4095.0f
#define DC_CURRENT_VREF             3.3f
#define DC_CURRENT_SHUNT_OHMS       0.005f
#define DC_CURRENT_INA180_GAIN      50.0f
/* INA180 失调 + ADC 噪声折算约 ±2 LSB, 低于此值按 0 处理 */
#define DC_CURRENT_DEADBAND_AMP     0.05f
/* 单通道过流判定阈值 (A), 仅本地告警打印, 云端报警需在平台侧配置属性 */
#define DC_CURRENT_OVERLOAD_AMP     10.0f

#define DC_CURRENT_SAMPLE_MS        1000U
#define DC_CURRENT_REPORT_MS        30000U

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

/* 读取指定通道电流 (安培). 未初始化或采样失败返回 -1.0f */
float dc_current_get(dc_current_channel_t channel);

/* 一次采完所有通道, out 长度至少 DC_CURRENT_CHANNEL_MAX. 返回成功通道数. */
int dc_current_read_all(float *out, uint8_t count);

/* 组装并上报当前值 (属性上报, 单位安培) */
void dc_current_report(void);

/* 通道是否处于过流状态 (基于最近一次采样) */
uint8_t dc_current_is_overload(dc_current_channel_t channel);

#ifdef __cplusplus
}
#endif

#endif /* __DC_CURRENT_H */
