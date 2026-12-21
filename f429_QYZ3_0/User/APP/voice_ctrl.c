#include "voice_ctrl.h"
#include "rtthread.h"
#include "aiot_mqtt_data.h"
#include "Sensor.h"
#include "input_output.h"
#include "Waterlevel.h"
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

/* 临时开关变量：置1后在判定灯光运行时间时，非灯光运行时间段也能运行灯光 */
/* 在灯光运行时间时自动置零，在用户语音命令改变灯光颜色时置1 */
uint8_t voice_light_temp_override = 0;

#define VOICE_PRIORITY      20
#define VOICE_STACK_SIZE    2048
#define VOICE_TIMESLICE     10

#define STRATEGY_ALL_DAYS   0x7F
#define STRATEGY_24H        0x59F000    /* 00:00 ~ 23:59 */

/* 1=每字节原样 dump（线程打印）；焊/线噪一眼可见 */
#ifndef VOICE_RAW_RX_LOG
#define VOICE_RAW_RX_LOG  1
#endif
#define VOICE_RAW_RING_SZ   512
#define VOICE_RAW_LINE_MAX  32   /* 每行最多字节数 */

#ifndef VOICE_DBG
#define VOICE_DBG  1
#endif

#if VOICE_RAW_RX_LOG
static uint8_t        voice_raw_ring[VOICE_RAW_RING_SZ];
static volatile uint16_t voice_raw_in;
static volatile uint16_t voice_raw_out;
static volatile uint32_t voice_raw_ovf; /* 环形满时顶掉旧数据次数 */

static void voice_raw_push_isr(uint8_t b)
{
    uint16_t n = (uint16_t)(voice_raw_in + 1U);
    if (n >= VOICE_RAW_RING_SZ)
        n = 0;
    if (n == voice_raw_out) {
        voice_raw_out++;
        if (voice_raw_out >= VOICE_RAW_RING_SZ)
            voice_raw_out = 0;
        voice_raw_ovf++;
    }
    voice_raw_ring[voice_raw_in] = b;
    voice_raw_in = n;
}

static void voice_raw_dump_thread(void *arg)
{
    char line[VOICE_RAW_LINE_MAX * 3U + 16U];
    (void)arg;

    for (;;) {
        rt_thread_mdelay(20);
        for (;;) {
            uint16_t in_v  = voice_raw_in;
            uint16_t out_v = voice_raw_out;
            if (out_v == in_v)
                break;
            uint16_t avail;
            if (in_v >= out_v)
                avail = (uint16_t)(in_v - out_v);
            else
                avail = (uint16_t)(VOICE_RAW_RING_SZ - out_v + in_v);
            uint16_t n = avail;
            if (n > VOICE_RAW_LINE_MAX)
                n = VOICE_RAW_LINE_MAX;
            int pos = 0;
            pos += snprintf(&line[pos], sizeof(line) - (size_t)pos, "raw ");
            for (uint16_t k = 0; k < n; k++) {
                uint16_t idx = (uint16_t)((out_v + k) % VOICE_RAW_RING_SZ);
                pos += snprintf(&line[pos], sizeof(line) - (size_t)pos, "%02X ",
                                (unsigned)voice_raw_ring[idx]);
            }
            //rt_kprintf("[voice] %s\r\n", line);
            voice_raw_out = (uint16_t)((out_v + n) % VOICE_RAW_RING_SZ);
        }
    }
}
#endif /* VOICE_RAW_RX_LOG */

/* ---------- 接收状态机 ---------- */
static uint8_t  rx_byte;
static uint8_t  frame_buf[VOICE_FRAME_MAX];
static uint8_t  frame_pos = 0;
/* 收满 8 字节后需再收 4 字节(=语音 12B,=主板 B2 回波丢弃 */
static uint8_t  frame_need12 = 0;
static rt_mq_t  voice_mq;

/* ISR 统计（仅递增，供线程侧打印诊断） */
static volatile uint32_t voice_rx_bytes_isr;
static volatile uint32_t voice_rx_frames_ok;
static volatile uint32_t voice_rx_bad_tail;
static volatile uint32_t voice_rx_mq_fail;
static volatile uint32_t voice_rx_drop_b2_echo;

static void voice_mq_post_isr(const uint8_t *buf, uint8_t len)
{
    uint8_t mqmsg[VOICE_MQ_MSG_LEN];

    if (len == 0U || len > VOICE_FRAME_MAX)
        return;
    mqmsg[0] = len;
    memcpy(&mqmsg[1], buf, len);
    if (rt_mq_send(voice_mq, mqmsg, VOICE_MQ_MSG_LEN) == RT_EOK)
        voice_rx_frames_ok++;
    else
        voice_rx_mq_fail++;
}

/* ---------- 多轮对话状态 ---------- */
static uint8_t   dialog_mode  = 0;      /* 0=无, 17=换水, 18=清洁 */
static uint8_t   cw_mode      = 0;      /* 19=按比例恢复, 20=最优水质 */
static uint8_t   cw_percent   = 0;      /* 换水比例 10~100 */
static uint32_t  cw_base_time = 0;      /* 10% 基准换水时长（首次云端下发时记录） */
static uint8_t   led2_grad_sel = 0;

#define VOICE_B2_PUSH_INTERVAL_MS  10000

/* 灯光：用“序列首值”触发渐变（与小程序/云端单值兼容） */
static const uint32_t led2_grad_markers[8] = {
    16742460u, /* seq0 首值 */
    661326u,   /* seq1 首值 */
    16751165u, /* seq2 首值 */
    52945u,    /* seq3 首值 */
    16766720u, /* seq4 首值 */
    16729344u, /* seq5 首值 */
    16711680u, /* seq6 首值 */
    660540u    /* seq7 首值 */
};

static uint8_t led2_find_grad_marker(uint32_t coord)
{
    for (uint8_t i = 0; i < 8; i++) {
        if (led2_grad_markers[i] == coord)
            return i;
    }
    return 0xFF;
}

static uint8_t voice_b2_xor10(const uint8_t *d)
{
    uint8_t x = 0;
    for (int i = 0; i < 10; i++)
        x ^= d[i];
    return x;
}

void voice_send_aquarium_b2(uint16_t ph_cent, int8_t temp_c, uint8_t filter_h, uint8_t flags)
{
    uint8_t f[VOICE_B2_FRAME_LEN];

    f[0] = VOICE_HEAD1;
    f[1] = VOICE_HEAD2;
    f[2] = 0x00;
    f[3] = VOICE_CMD_FROM_BOARD;
    f[4] = VOICE_B2_MAGIC;
    f[5] = (uint8_t)(ph_cent >> 8);
    f[6] = (uint8_t)(ph_cent & 0xFF);
    f[7] = (uint8_t)temp_c;
    f[8] = filter_h;
    f[9] = flags;
    f[10] = voice_b2_xor10(f);
    f[11] = VOICE_TAIL;

    HAL_UART_Transmit(&huart1, f, VOICE_B2_FRAME_LEN, 100);
}

void voice_aquarium_push_snapshot(void)
{
    uint16_t ph_cent;
    if (PH_Value >= 0.0f && PH_Value <= 14.0f)
        ph_cent = (uint16_t)(PH_Value * 100.0f + 0.5f);
    else
        ph_cent = 700;

    float wt = Sensor_WaterTemp_C;
    int8_t temp_c;
    if (wt < -40.0f || wt > 85.0f)
        temp_c = 25;
    else
        temp_c = (int8_t)(wt + (wt >= 0.0f ? 0.5f : -0.5f));

    uint32_t fh_sec = CGQ2_duration;
    uint8_t filter_h = (fh_sec >= 3600u * 255u) ? 255u : (uint8_t)(fh_sec / 3600u);

    uint8_t flags = 0;
    if (CGQ1)
        flags |= VOICE_AQU_FLAG_LOW_WATER;

    voice_send_aquarium_b2(ph_cent, temp_c, filter_h, flags);
}

static void voice_b2_thread(void *p)
{
    (void)p;
    rt_thread_mdelay(3000);
    while (1) {
        voice_aquarium_push_snapshot();
        rt_thread_mdelay(VOICE_B2_PUSH_INTERVAL_MS);
    }
}

static void voice_sync_all(void)
{
    rt_kprintf("[voice] sync all states...\r\n");

    voice_send_cmd(aliot_data.CirculationPump.CirculationPump ? 2 : 3);
    voice_send_cmd(aliot_data.LED2.LED2 ? 6 : 8);
    voice_send_cmd(aliot_data.Germicidal.Germicidal_lamp ? 9 : 10);
    voice_send_cmd(aliot_data.Temp5.Temp5 ? 11 : 12);
    voice_send_cmd(aliot_data.Temp6.Temp6 ? 13 : 14);
    voice_aquarium_push_snapshot();
}

/* ================================================================
*  主板 ← 语音板: 发送 0x82 帧（状态同步）
 *  校验和: (0x00 + 0x82 + cmd_id + 0x00) & 0xFF = cmd_id + 0x21
 * ================================================================ */
void voice_send_cmd(uint8_t cmd_id)
{
    uint8_t f[VOICE_FRAME_LEN];
    f[0] = VOICE_HEAD1;
    f[1] = VOICE_HEAD2;
    f[2] = 0x00;
    f[3] = VOICE_CMD_FROM_BOARD;
    f[4] = cmd_id;
    f[5] = 0x00;
    f[6] = (uint8_t)((0x00 + VOICE_CMD_FROM_BOARD + cmd_id + 0x00) & 0xFF);
    f[7] = VOICE_TAIL;
    HAL_UART_Transmit(&huart1, f, VOICE_FRAME_LEN, 100);
}

/* ================================================================
 *  水温查询回复帧 (12字节)
 * ================================================================ */
void voice_send_temp_reply(int8_t temp_c)
{
    uint8_t f[VOICE_REPLY_TEMP_FRAME_LEN];
    f[0] = VOICE_HEAD1;
    f[1] = VOICE_HEAD2;
    f[2] = 0x00;
    f[3] = VOICE_CMD_FROM_BOARD;
    f[4] = VOICE_REPLY_TEMP_MAGIC;
    f[5] = 0x00;
    f[6] = 0x00;
    f[7] = (uint8_t)temp_c;
    f[8] = 0x00;
    f[9] = 0x00;
    f[10] = (uint8_t)((0x00 + VOICE_CMD_FROM_BOARD + VOICE_REPLY_TEMP_MAGIC + 0x00) & 0xFF);
    f[11] = VOICE_TAIL;
    HAL_UART_Transmit(&huart1, f, VOICE_REPLY_TEMP_FRAME_LEN, 100);
}

/* ================================================================
 *  PH查询回复帧 (12字节)
 * ================================================================ */
void voice_send_ph_reply(uint16_t ph_cent)
{
    uint8_t f[VOICE_REPLY_PH_FRAME_LEN];
    f[0] = VOICE_HEAD1;
    f[1] = VOICE_HEAD2;
    f[2] = 0x00;
    f[3] = VOICE_CMD_FROM_BOARD;
    f[4] = VOICE_REPLY_PH_MAGIC;
    f[5] = (uint8_t)(ph_cent >> 8);
    f[6] = (uint8_t)(ph_cent & 0xFF);
    f[7] = 0x00;
    f[8] = 0x00;
    f[9] = 0x00;
    f[10] = (uint8_t)((0x00 + VOICE_CMD_FROM_BOARD + VOICE_REPLY_PH_MAGIC + 0x00) & 0xFF);
    f[11] = VOICE_TAIL;
    HAL_UART_Transmit(&huart1, f, VOICE_REPLY_PH_FRAME_LEN, 100);
}

/* ================================================================
 *  设置 "立即生效" 策略：全星期 + 全天候
 * ================================================================ */
static void set_immediate_strategy(uint8_t *days_mask, uint32_t *time_p1)
{
    *days_mask = STRATEGY_ALL_DAYS;
    *time_p1   = STRATEGY_24H;
}

/* ================================================================
*  命令处理（语音板 → 主板，cmd_type = 0x81）
 * ================================================================ */
static void handle_cmd(uint8_t id)
{
#if VOICE_DBG
    uint8_t  led2_before = aliot_data.LED2.LED2;
    uint32_t pwm_before  = aliot_data.LED2.pwm_light_data;
    uint32_t cor_before  = aliot_data.LED2.pwm_light_coordinate;
#endif
    switch (id) {

    /* ---------- 水泵 ---------- */
    case 2:
        aliot_data.CirculationPump.CirculationPump = 1;
        if (aliot_data.CirculationPump.Pump_gear == 0)
            aliot_data.CirculationPump.Pump_gear = 1;
        set_immediate_strategy(&aliot_data.CirculationPump.days_mask,
                               &aliot_data.CirculationPump.time_param_1);
        break;

    case 3:
        aliot_data.CirculationPump.CirculationPump = 0;
        break;

    case 4: {
        /* 提高档位 */
        if (!aliot_data.CirculationPump.CirculationPump) {
            voice_send_cmd(VOICE_REPLY_PUMP_OFF);  /* 请先打开水泵 */
        } else if (aliot_data.CirculationPump.Pump_gear >= 7) {
            voice_send_cmd(VOICE_REPLY_PUMP_MAX);  /* 已经是最高档位 */
        } else {
            aliot_data.CirculationPump.Pump_gear++;
            voice_send_cmd(VOICE_REPLY_PUMP_UP_OK);  /* 水泵档位已提高 */
        }
        break;
    }

    case 5: {
        /* 降低档位 */
        if (!aliot_data.CirculationPump.CirculationPump) {
            voice_send_cmd(VOICE_REPLY_PUMP_OFF);  /* 请先打开水泵 */
        } else if (aliot_data.CirculationPump.Pump_gear <= 1) {
            voice_send_cmd(VOICE_REPLY_PUMP_MIN);  /* 已经是最低档位 */
        } else {
            aliot_data.CirculationPump.Pump_gear--;
            voice_send_cmd(VOICE_REPLY_PUMP_DOWN_OK);  /* 水泵档位已降低 */
        }
        break;
    }

    /* ---------- 灯光 ---------- */
    case 6:
        aliot_data.LED2.LED2 = 1;
				if(aliot_data.LED2.pwm_light_coordinate == 0)
						aliot_data.LED2.pwm_light_coordinate = 0xFFFFFFu;  /* 白色 */
				set_immediate_strategy(&aliot_data.LED2.days_mask,
                               &aliot_data.LED2.time_param_1);
        break;

    case 7: {
        /* 切换模式：以“当前实际模式”为基准切到下一组，保证与小程序同步 */
        if (!aliot_data.LED2.LED2) {
            voice_send_cmd(VOICE_REPLY_LIGHT_OFF);  /* 请先打开灯光 */
        } else {
            uint8_t cur = led2_find_grad_marker(aliot_data.LED2.pwm_light_coordinate);
            if (cur != 0xFF) {
                led2_grad_sel = (uint8_t)((cur + 1U) & 7U);
            } else {
                led2_grad_sel = (uint8_t)((led2_grad_sel + 1U) & 7U);
            }
            aliot_data.LED2.LED2 = 1;
            aliot_data.LED2.pwm_light_data =
                (aliot_data.LED2.pwm_light_data & 0xFFFFFF00u) | 0x00u;
            aliot_data.LED2.pwm_light_coordinate = led2_grad_markers[led2_grad_sel];
            voice_send_cmd(VOICE_REPLY_LIGHT_MODE_OK);  /* 灯光模式已切换 */
        }
        break;
    }

    case 8:
        aliot_data.LED2.LED2 = 0;
        break;

    /* ---------- 杀菌灯 ---------- */
    case 9:
        aliot_data.Germicidal.Germicidal_lamp = 1;
        set_immediate_strategy(&aliot_data.Germicidal.days_mask,
                               &aliot_data.Germicidal.time_param_1);
        break;

    case 10:
        aliot_data.Germicidal.Germicidal_lamp = 0;
        break;

    /* ---------- 自定义五 (Temp5 / DC6) ---------- */
    case 11:
        aliot_data.Temp5.Temp5 = 1;
        set_immediate_strategy(&aliot_data.Temp5.days_mask,
                               &aliot_data.Temp5.time_param_1);
        break;

    case 12:
        aliot_data.Temp5.Temp5 = 0;
        break;

    /* ---------- 自定义六 (Temp6 / DC5) ---------- */
    case 13:
        aliot_data.Temp6.Temp6 = 1;
        set_immediate_strategy(&aliot_data.Temp6.days_mask,
                               &aliot_data.Temp6.time_param_1);
        break;

    case 14:
        aliot_data.Temp6.Temp6 = 0;
        break;

    /* ---------- 自定义七 (Temp7 / DC4) ---------- */;

    /* ---------- 换水/清洁控制（新协议命令码） ---------- */
    case VOICE_CMD_CHANGE_WATER:    /* 0x11: 打开换水 */
        dialog_mode = 17;
        cw_mode     = 0;
        cw_percent  = 0;
        if (cw_base_time == 0 && aliot_data.Change_Water.One_Change_Water_Time > 0)
            cw_base_time = aliot_data.Change_Water.One_Change_Water_Time;
        break;

    case VOICE_CMD_CLEAN:           /* 0x12: 打开清洁 */
        dialog_mode = 18;
        break;

    case VOICE_CMD_RATIO_CHANGE:    /* 0x13: 按比例换水 */
        cw_mode = 19;
        break;

    case VOICE_CMD_OPTIMAL_WATER:   /* 0x14: 最优水质 */
        cw_mode = 20;
        break;

    /* 换水比例: 0x15-0x1E (10%-100%) */
    case VOICE_CMD_RATIO_10:  cw_percent = 10;  break;
    case VOICE_CMD_RATIO_20:  cw_percent = 20;  break;
    case VOICE_CMD_RATIO_30:  cw_percent = 30;  break;
    case VOICE_CMD_RATIO_40:  cw_percent = 40;  break;
    case VOICE_CMD_RATIO_50:  cw_percent = 50;  break;
    case VOICE_CMD_RATIO_60:  cw_percent = 60;  break;
    case VOICE_CMD_RATIO_70:  cw_percent = 70;  break;
    case VOICE_CMD_RATIO_80:  cw_percent = 80;  break;
    case VOICE_CMD_RATIO_90:  cw_percent = 90;  break;
    case VOICE_CMD_RATIO_100: cw_percent = 100; break;

    /* 确认/取消: 0x1F/0x20 */
    case VOICE_CMD_NO:   /* 0x20: 否/取消 */
        dialog_mode = 0;
        cw_mode     = 0;
        cw_percent  = 0;
        break;

    case VOICE_CMD_YES: {  /* 0x1F: 是/确认 */
        if (dialog_mode == 17 && cw_base_time > 0) {
            if (cw_mode == 20) {
                float dev = PH_Value > 7.0f ? (PH_Value - 7.0f) : (7.0f - PH_Value);
                uint8_t pct = (uint8_t)(dev * 50);
                if (pct < 10) pct = 10;
                if (pct > 100) pct = 100;
                aliot_data.Change_Water.One_Change_Water_Time = cw_base_time * (pct / 10);
                rt_kprintf("[voice] optimal: PH=%.2f dev=%.2f pct=%d time=%d\r\n",
                           PH_Value, dev, pct, aliot_data.Change_Water.One_Change_Water_Time);
            } else if (cw_mode == 19 && cw_percent > 0) {
                aliot_data.Change_Water.One_Change_Water_Time = cw_base_time * (cw_percent / 10);
                rt_kprintf("[voice] ratio: %d%% time=%d\r\n",
                           cw_percent, aliot_data.Change_Water.One_Change_Water_Time);
            }
            aliot_data.Change_Water.ChangeWater = 1;
        } else if (dialog_mode == 18) {
            aliot_data.Rinse.RinsePump = 1;
        }
        dialog_mode = 0;
        cw_mode     = 0;
        cw_percent  = 0;
        break;
    }

    /* 停止换水/清洁 —— 语音模块 cmd_info 已配置 (0x3A/0x3B) */
    case VOICE_CMD_PAUSE_CHANGE:  /* 0x3A: 暂停/停止换水 */
        aliot_data.Change_Water.ChangeWater = 0;
        rt_kprintf("[voice] stop change water\r\n");
        break;

    case VOICE_CMD_PAUSE_CLEAN:  /* 0x3B: 暂停/停止清洁/反冲洗 */
        aliot_data.Rinse.RinsePump = 0;
        rt_kprintf("[voice] stop rinse\r\n");
        break;

    /* ---------- 温度/PH查询 ---------- */
    case VOICE_CMD_QUERY_TEMP: {  /* 0x60: 水温查询 */
        float wt = Sensor_WaterTemp_C;
        int8_t temp_c;
        if (wt < -40.0f || wt > 85.0f)
            temp_c = 25;
        else
            temp_c = (int8_t)(wt + (wt >= 0.0f ? 0.5f : -0.5f));
        voice_send_temp_reply(temp_c);
        rt_kprintf("[voice] query temp: %d°C\r\n", temp_c);
        break;
    }

    case VOICE_CMD_QUERY_PH: {  /* 0x61: PH/酸碱度查询 */
        uint16_t ph_cent;
        if (PH_Value >= 0.0f && PH_Value <= 14.0f)
            ph_cent = (uint16_t)(PH_Value * 100.0f + 0.5f);
        else
            ph_cent = 700;
        voice_send_ph_reply(ph_cent);
        rt_kprintf("[voice] query PH: %.2f\r\n", PH_Value);
        break;
    }

    /* ---------- 灯光颜色控制 ---------- */
    /* 颜色坐标值 (RGB格式: 0xRRGGBB) */
    /* 语音改变灯光颜色时置1临时开关（无论灯光开或关） */
    case VOICE_CMD_LIGHT_RED:     /* 0x80: 红色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0xFE0000u;  /* 红色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: RED\r\n");
        break;

    case VOICE_CMD_LIGHT_GREEN:   /* 0x81: 绿色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0x00FF00u;  /* 绿色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: GREEN\r\n");
        break;

    case VOICE_CMD_LIGHT_BLUE:    /* 0x82: 蓝色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0x0000FFu;  /* 蓝色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: BLUE\r\n");
        break;

    case VOICE_CMD_LIGHT_YELLOW:  /* 0x83: 黄色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0xFFFF00u;  /* 黄色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: YELLOW\r\n");
        break;

    case VOICE_CMD_LIGHT_WHITE:   /* 0x84: 白色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0xFFFFFFu;  /* 白色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: WHITE\r\n");
        break;

    case VOICE_CMD_LIGHT_ORANGE:  /* 0x85: 橙色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0xFF8000u;  /* 橙色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: ORANGE\r\n");
        break;

    case VOICE_CMD_LIGHT_PURPLE:  /* 0x86: 紫色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0x8000FFu;  /* 紫色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: PURPLE\r\n");
        break;

    case VOICE_CMD_LIGHT_PINK:    /* 0x87: 粉色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0xFF80FFu;  /* 粉色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: PINK\r\n");
        break;

    case VOICE_CMD_LIGHT_CYAN:    /* 0x88: 青色灯光 */
        aliot_data.LED2.LED2 = 1;
        aliot_data.LED2.pwm_light_coordinate = 0x00FFFFu;  /* 青色 */
        voice_light_temp_override = 1;  /* 语音改变灯光颜色，置1 */
        rt_kprintf("[voice] light color: CYAN\r\n");
        break;

    case VOICE_CMD_LIGHT_BRIGHTER: {  /* 0x89: 调亮灯光 */
        /* 增加亮度 */
        uint8_t brightness = (uint8_t)(aliot_data.LED2.pwm_light_data & 0xFFu);
        if (brightness < 100) brightness += 10;
        if (brightness > 100) brightness = 100;
        aliot_data.LED2.pwm_light_data = (aliot_data.LED2.pwm_light_data & 0xFFFFFF00u) | brightness;
        voice_light_temp_override = 1;  /* 语音改变灯光亮度，置1 */
        if (aliot_data.LED2.LED2) voice_send_cmd(VOICE_REPLY_LIGHT_BRIGHTER);
        rt_kprintf("[voice] light brighter: %d%%\r\n", brightness);
        break;
    }

    case VOICE_CMD_LIGHT_DIMMER: {  /* 0x8A: 调暗灯光 */
        /* 降低亮度 */
        uint8_t brightness = (uint8_t)(aliot_data.LED2.pwm_light_data & 0xFFu);
        if (brightness > 10) {
            brightness -= 10;
        } else {
            brightness = 10;  // 最低亮度保底
        }        
        aliot_data.LED2.pwm_light_data = (aliot_data.LED2.pwm_light_data & 0xFFFFFF00u) | brightness;
        voice_light_temp_override = 1;  /* 语音改变灯光亮度，置1 */
        if (aliot_data.LED2.LED2) voice_send_cmd(VOICE_REPLY_LIGHT_DIMMER);
        rt_kprintf("[voice] light dimmer: %d%%\r\n", brightness);
        break;
    }

case VOICE_CMD_POWER_ON_SYNC:  /* 0xFE: 语音板上电完成, 请求主板同步当前状态 */
        rt_kprintf("[voice] power-on sync request\r\n");
        voice_sync_all();
        break;

    default:
        rt_kprintf("[voice] unknown cmd: 0x%02X\r\n", id);
        break;
    }

    rt_kprintf("[voice] cmd=%d\r\n", id);
}

/* ================================================================
 *  UART1 接收完成回调 —— 字节级状态机组帧
 * ================================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        voice_rx_bytes_isr++;
#if VOICE_RAW_RX_LOG
        voice_raw_push_isr(rx_byte);
#endif
        if (frame_pos == 0) {
            frame_need12 = 0;
            if (rx_byte == VOICE_HEAD1)
                frame_buf[frame_pos++] = rx_byte;
        } else if (frame_pos == 1) {
            if (rx_byte == VOICE_HEAD2)
                frame_buf[frame_pos++] = rx_byte;
            else if (rx_byte != VOICE_HEAD1)
                frame_pos = 0;
        } else {
            frame_buf[frame_pos++] = rx_byte;
            if (frame_pos == 8) {
                if (frame_buf[7] == VOICE_TAIL) {
                    voice_mq_post_isr(frame_buf, VOICE_FRAME_LEN);
                    frame_pos = 0;
                    frame_need12 = 0;
                } else if (frame_buf[2] == 0x00U &&
                           frame_buf[3] == VOICE_CMD_FROM_VOICE) {
                    frame_need12 = 1;
                } else if (frame_buf[2] == 0x00U &&
                           frame_buf[3] == VOICE_CMD_FROM_BOARD &&
                           frame_buf[4] == VOICE_B2_MAGIC) {
/* 主板发出? B2 被串口 RX：凑满 12 字节后丢弃 */
                    frame_need12 = 2;
                } else {
                    voice_rx_bad_tail++;
                    frame_pos = 0;
                    frame_need12 = 0;
                }
            } else if (frame_pos == VOICE_FRAME_MAX) {
                if (frame_buf[VOICE_FRAME_MAX - 1U] == VOICE_TAIL) {
                    if (frame_need12 == 1U)
                        voice_mq_post_isr(frame_buf, VOICE_FRAME_MAX);
                    else if (frame_need12 == 2U)
                        voice_rx_drop_b2_echo++;
                } else
                    voice_rx_bad_tail++;
                frame_pos = 0;
                frame_need12 = 0;
            }
        }
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

/* ================================================================
 *  接收处理线程
 * ================================================================ */
#define VOICE_RX_HEARTBEAT_MS  15000

static void voice_entry(void *p)
{
    uint8_t mqmsg[VOICE_MQ_MSG_LEN];

    while (1) {
        rt_err_t r = rt_mq_recv(voice_mq, mqmsg, VOICE_MQ_MSG_LEN,
                                (rt_int32_t)rt_tick_from_millisecond(VOICE_RX_HEARTBEAT_MS));
        if (r == RT_EOK) {
            uint8_t len = mqmsg[0];
            uint8_t *frame = &mqmsg[1];

            if (len == VOICE_FRAME_LEN)
                rt_kprintf("[voice] rx %uB: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                           (unsigned)len,
                           frame[0], frame[1], frame[2], frame[3],
                           frame[4], frame[5], frame[6], frame[7]);
            else
                rt_kprintf("[voice] rx %uB: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                           (unsigned)len,
                           frame[0], frame[1], frame[2], frame[3],
                           frame[4], frame[5], frame[6], frame[7],
                           frame[8], frame[9], frame[10], frame[11]);

            if (len >= 5U && frame[3] == VOICE_CMD_FROM_VOICE)
                handle_cmd(frame[4]);
        } else if (r == -RT_ETIMEOUT) {
            rt_kprintf("[voice] hb %us: rx_b=%u ok=%u bad=%u b2echo=%u mq_fail=%u",
                       (unsigned)(VOICE_RX_HEARTBEAT_MS / 1000),
                       (unsigned)voice_rx_bytes_isr, (unsigned)voice_rx_frames_ok,
                       (unsigned)voice_rx_bad_tail, (unsigned)voice_rx_drop_b2_echo,
                       (unsigned)voice_rx_mq_fail);
#if VOICE_RAW_RX_LOG
            rt_kprintf(" raw_ovf=%u\r\n", (unsigned)voice_raw_ovf);
#else
            rt_kprintf("\r\n");
#endif
            if (voice_rx_bytes_isr == 0U)
                rt_kprintf("[voice] hint: no RX bytes, check PA10/GND/baud 9600\r\n");
            else if (voice_rx_drop_b2_echo > 0U && voice_rx_frames_ok == 0U)
                rt_kprintf("[voice] hint: B2 echo on RX line; fix wiring or isolation\r\n");
            else if (voice_rx_frames_ok == 0U && voice_rx_bad_tail > 0U)
                rt_kprintf("[voice] hint: tail!=FB; mis-sync or non-8/12 protocol\r\n");
        }
    }
}

/* ================================================================
 *  初始化
 * ================================================================ */
int voice_ctrl_init(void)
{
    voice_mq = rt_mq_create("voice_mq", VOICE_MQ_MSG_LEN, 16, RT_IPC_FLAG_FIFO);
    if (voice_mq == RT_NULL)
        return -RT_ERROR;

    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

    rt_thread_t tid = rt_thread_create("voice", voice_entry, RT_NULL,
                                       VOICE_STACK_SIZE, VOICE_PRIORITY,
                                       VOICE_TIMESLICE);
    if (tid != RT_NULL)
        rt_thread_startup(tid);

    rt_thread_t b2 = rt_thread_create("vb2", voice_b2_thread, RT_NULL,
                                      1024, VOICE_PRIORITY + 1, VOICE_TIMESLICE);
    if (b2 != RT_NULL)
        rt_thread_startup(b2);

#if VOICE_RAW_RX_LOG
    {
        rt_thread_t raw = rt_thread_create("vrxraw", voice_raw_dump_thread, RT_NULL,
                                            1024, VOICE_PRIORITY + 2, VOICE_TIMESLICE);
        if (raw != RT_NULL)
            rt_thread_startup(raw);
    }
#endif

    rt_kprintf("[voice] init ok, waiting for voice module... raw_rx_log=%d\r\n",
               (int)VOICE_RAW_RX_LOG);
    return RT_EOK;
}
INIT_APP_EXPORT(voice_ctrl_init);

/* ================================================================
 *  小程序同步设备状态到语音模块
 *  当小程序修改设备状态时调用，通知语音模块更新
 * ================================================================ */
void voice_sync_device_change(const char *device_key, uint8_t value)
{
    rt_kprintf("[voice] sync device change: %s = %d\r\n", device_key, value);
    
    /* 根据不同的设备键执行相应的同步逻辑 */
    if (strcmp(device_key, "LED2") == 0) {
        /* 小程序修改了灯光开关状态 */
        aliot_data.LED2.LED2 = value;
        /* 如果关闭灯光，同时清除临时开关 */
        if (value == 0) {
            voice_light_temp_override = 0;
        }
    } else if (strcmp(device_key, "pwm_light_coordinate") == 0) {
        /* 小程序修改了灯光颜色坐标 - 设置临时开关 */
        if (aliot_data.LED2.LED2) {
            voice_light_temp_override = 1;
        }
    } else if (strcmp(device_key, "LED1") == 0) {
        aliot_data.LED1.LED1 = value;
    } else if (strcmp(device_key, "CirculationPump") == 0) {
        aliot_data.CirculationPump.CirculationPump = value;
    } else if (strcmp(device_key, "Germicidal") == 0) {
        aliot_data.Germicidal.Germicidal_lamp = value;
    } else if (strcmp(device_key, "Temp5") == 0) {
        aliot_data.Temp5.Temp5 = value;
    } else if (strcmp(device_key, "Temp6") == 0) {
        aliot_data.Temp6.Temp6 = value;
    } else if (strcmp(device_key, "ChangeWater") == 0) {
        aliot_data.Change_Water.ChangeWater = value;
    } else if (strcmp(device_key, "RinsePump") == 0) {
        aliot_data.Rinse.RinsePump = value;
    } else if (strcmp(device_key, "WavePump") == 0) {
        aliot_data.WavePump.WavePump = value;
    }
}


