#include "WaterTiming.h"
#include "Sensor.h"
#include "aiot_mqtt_data.h"
#include "rtthread.h"

/* ★ 2026-11: 这几个数字原来写死在这里, 现在来自设备配置(默认值不变) */
#define TIMING_PERCENT_MIN             (dev_cfg()->timing_percent_min)
#define TIMING_PERCENT_MAX             (dev_cfg()->timing_percent_max)
#define TIMING_JITTER_PCT              (dev_cfg()->timing_jitter_pct)
#define FINAL_RINSE_BASE_SEC           (dev_cfg()->change_final_rinse_sec)
#define CHANGE_STAGE1_BASE_SEC         (dev_cfg()->change_stage1_sec)
#define CHANGE_SECOND_DIV              (dev_cfg()->change_second_div)
#define CHANGE_FLOW_NUM                (dev_cfg()->change_flow_num)
#define CHANGE_FLOW_DEN                (dev_cfg()->change_flow_den)
#define CHANGE_SHORT_THRESHOLD_SEC     (dev_cfg()->change_short_threshold_sec)

/*
 * 本模块只负责“动作开始时生成时间计划”，不直接控制泵和阀门。
 * 水质越好，时间越靠近 90%；水质越差，时间越靠近 110%。在水质比例基础上
 * 再叠加 -2%~+2% 的小扰动，最后仍严格钳制在 90%~110%。
 */
static uint32_t timing_random_state = 0x6D2B79F5U;

static uint32_t timing_random(uint8_t stage_id)
{
    uint32_t x;

    timing_random_state ^= (uint32_t)rt_tick_get() + ((uint32_t)stage_id << 24);
    x = timing_random_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    timing_random_state = x;
    return x;
}

static uint32_t clamp_score(float value)
{
    if (value <= 0.0f) {
        return 0U;
    }
    if (value >= 100.0f) {
        return 100U;
    }
    return (uint32_t)(value + 0.5f);
}

/*
 * 计算水质差值分数：0 表示水质达到目标，100 表示偏差较大。
 * PH、温度、溶解氧、氨氮只统计数值有效的项目，再取平均值；某一项无效时
 * 不会拖累其他项目。全部无效时返回 50，对应中心时间约 100%。
 */
static uint8_t get_water_quality_score(void)
{
    uint32_t sum = 0U;
    uint32_t count = 0U;
    float deviation;

    if (PH_Value > 0.0f && PH_Value <= 14.0f &&
        aliot_data.TargetPH > 0.0f && aliot_data.TargetPH <= 14.0f) {
        deviation = PH_Value - aliot_data.TargetPH;
        if (deviation < 0.0f) {
            deviation = -deviation;
        }
        sum += clamp_score(deviation * 100.0f); /* PH 偏差达到 1.0 时按最差 100 分 */
        count++;
    }

    if (Sensor_WaterTemp_C > 0.0f && Sensor_WaterTemp_C <= 50.0f &&
        aliot_data.TargetTemperature > 0 && aliot_data.TargetTemperature <= 50) {
        deviation = Sensor_WaterTemp_C - (float)aliot_data.TargetTemperature;
        if (deviation < 0.0f) {
            deviation = -deviation;
        }
        sum += clamp_score(deviation * 20.0f); /* 温度偏差达到 5 摄氏度时按最差 */
        count++;
    }

    if (Sensor_DO_Value > 0.0f && Sensor_DO_Value <= 30.0f &&
        aliot_data.TargetDO > 0 && aliot_data.TargetDO <= 30) {
        if (Sensor_DO_Value >= (float)aliot_data.TargetDO) {
            sum += 0U;
        } else {
            deviation = ((float)aliot_data.TargetDO - Sensor_DO_Value) /
                        (float)aliot_data.TargetDO;
            sum += clamp_score(deviation * 100.0f);
        }
        count++;
    }

    if (Sensor_NH3N_Value >= 0.0f && Sensor_NH3N_Value <= 10.0f) {
        /* 氨氮 <=0.02 mg/L 视为良好，>=1.0 mg/L 视为最差。 */
        deviation = (Sensor_NH3N_Value - 0.02f) * (100.0f / 0.98f);
        sum += clamp_score(deviation);
        count++;
    }

    if (count == 0U) {
        return 50U; /* 没有有效传感器时采用中性值，不缩短也不延长基础时间。 */
    }
    return (uint8_t)(sum / count);
}

static uint8_t get_timing_percent(uint8_t quality_score, uint8_t stage_id)
{
    int32_t percent;
    int32_t jitter;

    /* 水质分数 0~100 线性映射成 90%~110%，再加入本阶段独立的 ±2% 扰动。 */
    percent = (int32_t)TIMING_PERCENT_MIN +
              ((int32_t)quality_score * 20 + 50) / 100;
    {
        int32_t span = (int32_t)TIMING_JITTER_PCT * 2 + 1;

        /* 扰动幅度可配: 0 = 完全不扰动(调试/对时用) */
        jitter = (int32_t)(timing_random(stage_id) % (uint32_t)span) - (int32_t)TIMING_JITTER_PCT;
    }
    percent += jitter;

    if (percent < (int32_t)TIMING_PERCENT_MIN) {
        percent = TIMING_PERCENT_MIN;
    } else if (percent > (int32_t)TIMING_PERCENT_MAX) {
        percent = TIMING_PERCENT_MAX;
    }
    return (uint8_t)percent;
}

static uint32_t apply_percent(uint32_t seconds, uint8_t percent)
{
    uint64_t adjusted = ((uint64_t)seconds * percent + 50U) / 100U;

    if (seconds > 0U && adjusted == 0U) {
        return 1U;
    }
    if (adjusted > 0xFFFFFFFFULL) {
        return 0xFFFFFFFFU;
    }
    return (uint32_t)adjusted;
}

static uint32_t add_saturated(uint32_t left, uint32_t right)
{
    if (left > 0xFFFFFFFFU - right) {
        return 0xFFFFFFFFU;
    }
    return left + right;
}

uint32_t WaterTiming_AdjustDuration(uint32_t base_seconds,
                                    uint8_t stage_id,
                                    uint8_t *percent_out)
{
    uint8_t percent = get_timing_percent(get_water_quality_score(), stage_id);

    if (percent_out != RT_NULL) {
        *percent_out = percent;
    }
    return apply_percent(base_seconds, percent);
}

void WaterTiming_BuildChangePlan(uint32_t received_full_time,
                                 WaterTimingChangePlan *plan)
{
    uint64_t corrected;
    uint32_t full_time;
    uint32_t first_base;
    uint32_t second_base;
    uint32_t third_base;
    uint32_t first;
    uint32_t second;
    uint32_t third;
    uint8_t quality;

    if (plan == RT_NULL) {
        return;
    }

    /*
     * 只对换水时间做流量修正：
     * 旧泵每升用时 2.4 秒，当前泵 11 L/min 即每升 60/11 秒，
     * 因此实际时间 = 云端旧时间 * (60/11) / 2.4 = 旧时间 * 25/11。
     * 使用整数四舍五入，避免 MCU 浮点误差。
     */
    corrected = ((uint64_t)received_full_time * (uint64_t)CHANGE_FLOW_NUM + (uint64_t)(CHANGE_FLOW_DEN / 2U)) / (uint64_t)CHANGE_FLOW_DEN;
    full_time = corrected > 0xFFFFFFFFULL ? 0xFFFFFFFFU : (uint32_t)corrected;

    quality = get_water_quality_score();
    plan->quality_percent = (uint8_t)(TIMING_PERCENT_MIN +
                                     ((uint32_t)quality * 20U + 50U) / 100U);
    plan->short_mode = (received_full_time > 0U && received_full_time < CHANGE_SHORT_THRESHOLD_SEC) ? 1U : 0U;

    if (plan->short_mode != 0U) {
        uint8_t percent = get_timing_percent(quality, 0U);

        plan->backwater_sec = 0U;
        plan->circulation_sec = 0U;
        plan->total_sec = apply_percent(full_time, percent);
        plan->final_rinse_sec = 0U;
        plan->quality_percent = percent;
        return;
    }

    /*
     * 排水计时拆成三个阶段：
     *   第一段：基础 120 秒，结束时打开回水阀；
     *   第二段：修正总时间的 1/10，结束时打开循环泵；
     *   第三段：使用剩余时间，结束时停止排水。
     * 每一段分别计算 90%~110%，随后重新相加为状态机使用的累计切换时刻。
     */
    first_base = CHANGE_STAGE1_BASE_SEC;
    second_base = full_time / CHANGE_SECOND_DIV;
    if (full_time > first_base + second_base) {
        third_base = full_time - first_base - second_base;
    } else {
        third_base = 0U;
    }

    first = apply_percent(first_base, get_timing_percent(quality, 1U));
    second = apply_percent(second_base, get_timing_percent(quality, 2U));
    third = apply_percent(third_base, get_timing_percent(quality, 3U));

    plan->backwater_sec = first;
    plan->circulation_sec = add_saturated(first, second);
    plan->total_sec = add_saturated(plan->circulation_sec, third);
    plan->final_rinse_sec = apply_percent(FINAL_RINSE_BASE_SEC,
                                          get_timing_percent(quality, 4U));
}
