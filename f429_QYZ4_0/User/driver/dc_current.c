/* QYZ4.0 新板 DC 口电流监测
 *
 * 采样方式: 软件触发单次转换, 逐通道轮询, 不使用 DMA 和中断.
 * 原因: 采样周期 1 s, 13 路单次转换合计约 1 ms, CPU 开销可忽略;
 *       避开 DMA2_Stream0(ADC1 已占用) 与新增 IRQ 带来的冲突风险.
 * 若后续需要更高采样率或波形采集, 再改为 scan + DMA 即可 (见交付说明).
 */
#include "dc_current.h"

#include <stdio.h>
#include <string.h>

#include "adc.h"
#include "aiot_mqtt_data.h"
#include "input_output.h"

#define DC_CURRENT_THREAD_STACK 1536U
#define DC_CURRENT_THREAD_PRIO  20U
#define DC_CURRENT_TIMESLICE    10U

typedef struct {
    ADC_HandleTypeDef *adc;
    uint8_t channel;      /* ADC_CHANNEL_x */
    const char *name;     /* 上报字段名 */
    const char *business; /* 业务说明 */
} dc_channel_map_t;

/* 通道表: 顺序与 dc_current_channel_t 一致 */
static const dc_channel_map_t dc_channel_map[DC_CURRENT_CHANNEL_MAX] = {
    { &hadc2, ADC_CHANNEL_9,  "DC1_current", "wash pump" },        /* 24V_IADC6  PB1 */
    { &hadc2, ADC_CHANNEL_8,  "DC2_current", "filter valve" },     /* 24V_IADC11 PB0 */
    { &hadc2, ADC_CHANNEL_15, "DC3_current", "sewage pump" },      /* 24V_IADC10 PC5 */
    { &hadc3, ADC_CHANNEL_1,  "DC4_current", "back water valve" }, /* 24V_IADC8  PA1 */
    { &hadc3, ADC_CHANNEL_0,  "DC5_current", "replenish valve" },  /* 24V_IADC7  PA0 */
    { &hadc3, ADC_CHANNEL_8,  "DC6_current", "backwash valve" },   /* 24V_IADC5  PF10 */
    { &hadc3, ADC_CHANNEL_7,  "DC7_current", "reserved" },         /* 24V_IADC4  PF9 */
    { &hadc3, ADC_CHANNEL_6,  "DC8_current", "reserved" },         /* 24V_IADC2  PF8 */
    { &hadc3, ADC_CHANNEL_5,  "DC9_current", "germicidal lamp" },  /* 24V_IADC1  PF7 */
};

static float dc_current_value[DC_CURRENT_CHANNEL_MAX];
static uint8_t dc_current_valid[DC_CURRENT_CHANNEL_MAX];
static uint8_t dc_current_ready;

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
        uint16_t raw = HAL_ADC_GetValue(adc);
        (void)HAL_ADC_Stop(adc);
        return (int)raw;
    }
}

/* 原始码 -> 安培 */
static float dc_current_code_to_amp(uint16_t code)
{
    float volts = ((float)code / DC_CURRENT_ADC_FULL_SCALE) * DC_CURRENT_VREF;
    float amps = volts / (DC_CURRENT_INA180_GAIN * DC_CURRENT_SHUNT_OHMS);

    if (amps < DC_CURRENT_DEADBAND_AMP) {
        amps = 0.0f;
    }
    return amps;
}

int dc_current_read_all(float *out, uint8_t count)
{
    uint8_t index;
    uint8_t done = 0U;

    if (out == RT_NULL || count > DC_CURRENT_CHANNEL_MAX) {
        return 0;
    }
    if (dc_current_ready == 0U) {
        return 0;
    }
    for (index = 0U; index < count; index++) {
        int raw = dc_current_read_raw(dc_channel_map[index].adc,
                                      dc_channel_map[index].channel);
        if (raw < 0) {
            dc_current_valid[index] = 0U;
            dc_current_value[index] = 0.0f;
            out[index] = -1.0f;
            continue;
        }
        out[index] = dc_current_code_to_amp((uint16_t)raw);
        dc_current_value[index] = out[index];
        dc_current_valid[index] = 1U;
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

uint8_t dc_current_is_overload(dc_current_channel_t channel)
{
    if (channel >= DC_CURRENT_CHANNEL_MAX || dc_current_valid[channel] == 0U) {
        return 0U;
    }
    return (dc_current_value[channel] > DC_CURRENT_OVERLOAD_AMP) ? 1U : 0U;
}

void dc_current_report(void)
{
    char payload[320];
    uint8_t index;
    uint8_t written = 0U;
    int offset;

    offset = snprintf(payload, sizeof(payload), "{");
    if (offset < 0 || (size_t)offset >= sizeof(payload)) {
        return;
    }
    for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
        int written_now;
        if (dc_current_valid[index] == 0U) {
            continue;   /* 无有效采样不上报该字段 */
        }
        written_now = snprintf(&payload[offset], sizeof(payload) - (size_t)offset,
                               "%s\"%s\":%.2f",
                               (written == 0U) ? "" : ",",
                               dc_channel_map[index].name, dc_current_value[index]);
        if (written_now < 0) {
            return;
        }
        offset += written_now;
        if ((size_t)offset >= sizeof(payload)) {
            return;
        }
        written++;
    }
    if (written == 0U) {
        return;     /* 无任何有效通道, 不上报空对象 */
    }
    {
        int tail = snprintf(&payload[offset], sizeof(payload) - (size_t)offset, "}");
        if (tail < 0 || (size_t)(offset + tail) >= sizeof(payload)) {
            return;
        }
        offset += tail;
    }
    Aliyun_Property_Reported(payload);
    rt_kprintf("[DC current] %s\r\n", payload);
}

static void dc_current_thread(void *parameter)
{
    float values[DC_CURRENT_CHANNEL_MAX];
    rt_tick_t last_report = rt_tick_get();
    uint8_t index;

    (void)parameter;

    rt_thread_mdelay(1000);

    while (1) {
        (void)dc_current_read_all(values, DC_CURRENT_CHANNEL_MAX);

        for (index = 0U; index < DC_CURRENT_CHANNEL_MAX; index++) {
            if (dc_current_valid[index] != 0U &&
                dc_current_value[index] > DC_CURRENT_OVERLOAD_AMP) {
                rt_kprintf("[DC current] %s overload: %.2f A\r\n",
                           dc_channel_map[index].name, dc_current_value[index]);
            }
        }

        if ((rt_tick_t)(rt_tick_get() - last_report) >=
            rt_tick_from_millisecond(DC_CURRENT_REPORT_MS)) {
            last_report = rt_tick_get();
            dc_current_report();
        }
        rt_thread_mdelay(DC_CURRENT_SAMPLE_MS);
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
    rt_kprintf("[DC current] monitoring started (%d channels)\r\n",
               (int)DC_CURRENT_CHANNEL_MAX);
    return RT_EOK;
}

INIT_APP_EXPORT(dc_current_init);
