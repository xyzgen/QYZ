#ifndef __SEWAGE_DRAIN_H
#define __SEWAGE_DRAIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 排污泵(DC3)"抽空"判定 (2026-11-06)
 *
 * 干抽时泵会"抽一下停一下", DC3 电流在 高/低 之间来回跳。
 * 本模块只做统计:
 *   - 看到"在抽"(> ARM) 之后又看到"停了"(< OFF) -> 记一次循环;
 *   - 循环次数 >= CYCLES 且已累计抽水 >= MIN_MS -> 判定抽空(返回 1)。
 *
 * ★ 默认只测量不跳步, 先把日志里的 amp/cycles 实测出来再启用。
 * ★ 换水 case 2 里代码本身每 60 s 会主动停泵 5 s, 那也会被记一次循环;
 *   所以 CYCLES 取 3 且要求 MIN_MS>=15 s —— 60 s 的主动停泵在 15 s 内凑不满 3 次。 */
void sewage_drain_begin(uint32_t now_ms);
/* commanded_on: 1 = 此刻是我们命令它抽的; 0 = 主动停泵(保活复位)期间。
 * 主动停泵期间的电流下降**不算**抽空循环, 也不判"泵停了"。 */
uint8_t sewage_drain_update(uint32_t now_ms, float amp, uint8_t commanded_on);
uint8_t sewage_drain_is_stalled(void);   /* 1 = 命令抽水但电流持续为 0 */
void sewage_drain_end(void);
uint8_t sewage_drain_cycles(void);

#ifdef __cplusplus
}
#endif

#endif /* __SEWAGE_DRAIN_H */
