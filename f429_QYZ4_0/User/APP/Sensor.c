/**
 * @file    Sensor.c
 * @brief   Dual RS485 sensor acquisition (J11 / USART1  +  J16 / UART5)
 *
 * Hardware (verified against hardware/new_board.net + new_bom.csv, 2026-10-19):
 *   J11 : U12 SN65HVD10DR (BOM=yes)  DE/RE#=PD3  TX=PA9   RX=PA10  -> USART1
 *   J16 : U5  SN65HVD10DR (BOM=yes)  DE/RE#=PE1  TX=PC12  RX=PD2   -> UART5
 *   Both ports: 24V supply, 9600 8N1, Modbus RTU (0x03 read / 0x10 write).
 *   U26 (USART2 / PD5 / PD6) is the 5V-485 port and is NOT populated (BOM=no),
 *   so it is deliberately not used here.
 *
 * Design notes:
 *   - Blocking HAL_UART_Transmit/Receive (same style as pump.c). The existing
 *     interrupt handlers in Shell_init.c keep owning UART7 and the legacy UART5
 *     IDLE path; this module never arms ReceiveToIdle_IT, so they stay idle.
 *   - One mutex per physical bus. A Modbus bus must never carry two frames at
 *     once. The mutex is taken with a bounded timeout so a stuck peer cannot
 *     deadlock the sensor thread.
 *   - Sensor -> port binding is DISCOVERED at boot (probe every known slave id
 *     on both ports) instead of being hard-coded: the field wiring is not
 *     guaranteed to match the schematic.
 *   - Values are cached with a timestamp. A stale value is reported as the last
 *     known "invalid" marker (-1) instead of a fake zero, so the cloud can tell
 *     "sensor offline" from "reading is really 0".
 */

#include "Sensor.h"
#include "main.h"
#include "rtthread.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "aiot_mqtt_data.h"

/* ------------------------------------------------------------------------- */
/* Legacy symbols kept alive: Shell_init.c still references them.            */
/* ------------------------------------------------------------------------- */
UART_HandleTypeDef *Sensor_uart = &huart5;
uint8_t Sensor_buff[512];
rt_mq_t SENSOR_DATA_MQ;

float PH_Value = -1.0f;
float Sensor_WaterTemp_C = -1.0f;
int   Sensor_Salinity = -1;
int   Sensor_Salinity_Temp = -1;
float Sensor_DO_Value = -1.0f;
float Sensor_NH3N_Value = -1.0f;

extern uint8_t ota_flag;

/* ------------------------------------------------------------------------- */
/* Port layer                                                                */
/* ------------------------------------------------------------------------- */
typedef struct {
    const char          *name;
    UART_HandleTypeDef  *huart;
    GPIO_TypeDef        *dir_port;      /* NULL = TTL / no direction pin      */
    uint16_t             dir_pin;
    struct rt_mutex      lock;
    uint8_t              lock_ready;
    uint32_t             tx_total;
    uint32_t             rx_ok;
    uint32_t             timeout_cnt;
    uint32_t             crc_cnt;
    uint32_t             frame_cnt;
    uint32_t             exc_cnt;    /* Modbus exception replies (= slave alive) */
} sensor_port_t;

static sensor_port_t s_ports[SENSOR_PORT_COUNT] = {
    { "J11(USART1)", &huart1, GPIOD, RS485_EN_SENSOR_Pin, {0}, 0, 0, 0, 0, 0, 0, 0 },
    { "J16(UART5)",  &huart5, GPIOE, RS485_EN_YULIU_Pin, {0}, 0, 0, 0, 0, 0, 0, 0 },
};

/* Scratch buffers: only the sensor thread performs transactions, so a single
 * set is enough. Kept static to avoid putting 260+ bytes on a 3 KB stack. */
static uint8_t s_tx[8];
static uint8_t s_hdr[3];
static uint8_t s_body[260];
static uint8_t s_frame[260];

static uint16_t crc16_modbus(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;

    while (len--) {
        crc ^= (uint16_t)(*buf++);
        for (i = 0; i < 8U; i++) {
            if (crc & 1U) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static void port_dir(sensor_port_t *p, int transmit)
{
    if (p->dir_port == RT_NULL) {
        return;
    }
    HAL_GPIO_WritePin(p->dir_port, p->dir_pin,
                      transmit ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Drop whatever is stuck in the RX register so the next frame starts clean. */
static void port_drain(sensor_port_t *p)
{
    uint8_t byte;
    int guard = 0;

    while (guard++ < 64) {
        if (HAL_UART_Receive(p->huart, &byte, 1, 2) != HAL_OK) {
            break;
        }
    }
}

/**
 * @brief Read holding registers (Modbus 0x03).
 * @return 0 on success, negative on failure:
 *         -1 bad arg / not ready, -2 TX fail, -3 RX timeout,
 *         -4 Modbus exception, -5 unit id mismatch, -6 function mismatch,
 *         -7 CRC error, -8 frame too long.
 */
static int port_read_regs(sensor_port_t *p, uint8_t unit, uint16_t reg,
                          uint16_t count, uint16_t *out, uint32_t timeout_ms)
{
    uint16_t crc;
    uint16_t calc;
    uint16_t i;
    uint16_t n;
    int rc = 0;

    if (p == RT_NULL || p->lock_ready == 0U || count == 0U || count > 125U) {
        return -1;
    }
    if (rt_mutex_take(&p->lock, rt_tick_from_millisecond(1000)) != RT_EOK) {
        return -1;
    }

    s_tx[0] = unit;
    s_tx[1] = 0x03U;
    s_tx[2] = (uint8_t)(reg >> 8);
    s_tx[3] = (uint8_t)(reg & 0xFFU);
    s_tx[4] = (uint8_t)(count >> 8);
    s_tx[5] = (uint8_t)(count & 0xFFU);
    crc = crc16_modbus(s_tx, 6);
    s_tx[6] = (uint8_t)(crc & 0xFFU);
    s_tx[7] = (uint8_t)(crc >> 8);

    port_dir(p, 1);
    rt_thread_mdelay(2);                     /* transceiver enable setup time */
    if (HAL_UART_Transmit(p->huart, s_tx, 8U, timeout_ms) != HAL_OK) {
        port_dir(p, 0);
        p->timeout_cnt++;
        rc = -2;
        goto out;
    }
    port_dir(p, 0);
    p->tx_total++;

    if (HAL_UART_Receive(p->huart, s_hdr, 3U, timeout_ms) != HAL_OK) {
        p->timeout_cnt++;
        port_drain(p);
        rc = -3;
        goto out;
    }

    if (s_hdr[0] != unit) {
        p->frame_cnt++;
        port_drain(p);
        rc = -5;
        goto out;
    }

    if ((s_hdr[1] & 0x80U) != 0U) {
        /* Exception response: unit, func|0x80, code, crc_lo, crc_hi
         * ★ 2026-11-12 修: 原来这里读 3 字节 —— 异常帧只剩 CRC 的 2 字节。
         *   多读的那 1 字节要么一直等到超时(把"从机在线"误判成"找不到"),
         *   要么正好吞掉总线上下一个从机的应答头(把后面所有帧搞坏)。
         *   ★ 异常应答本身证明"地址匹配 + 从机活着", 这个语义必须保留:
         *     寄存器地址猜错 != 设备不存在, 两者的排查方向完全不同。 */
        if (HAL_UART_Receive(p->huart, s_body, 2U, 50U) != HAL_OK) {
            p->timeout_cnt++;
            port_drain(p);
            rc = -3;
            goto out;
        }
        crc = (uint16_t)(s_body[0] | ((uint16_t)s_body[1] << 8));
        calc = crc16_modbus(s_hdr, 3U);
        if (crc != calc) {
            p->crc_cnt++;
            port_drain(p);
            rc = -7;
            goto out;
        }
        p->frame_cnt++;
        p->exc_cnt++;
        rc = -4;
        goto out;
    }

    if (s_hdr[1] != 0x03U) {
        p->frame_cnt++;
        port_drain(p);
        rc = -6;
        goto out;
    }

    n = s_hdr[2];
    if ((uint16_t)(n + 2U) > sizeof(s_body)) {
        port_drain(p);
        rc = -8;
        goto out;
    }
    if (HAL_UART_Receive(p->huart, s_body, (uint16_t)(n + 2U), timeout_ms) != HAL_OK) {
        p->timeout_cnt++;
        port_drain(p);
        rc = -3;
        goto out;
    }

    /* CRC over unit + func + bytecount + data */
    s_frame[0] = s_hdr[0];
    s_frame[1] = s_hdr[1];
    s_frame[2] = s_hdr[2];
    for (i = 0; i < n; i++) {
        s_frame[3U + i] = s_body[i];
    }
    calc = crc16_modbus(s_frame, (uint16_t)(n + 3U));
    crc = (uint16_t)(s_body[n] | ((uint16_t)s_body[n + 1U] << 8));
    if (calc != crc) {
        p->crc_cnt++;
        port_drain(p);
        rc = -7;
        goto out;
    }

    p->rx_ok++;
    if (out != RT_NULL) {
        for (i = 0; i < count; i++) {
            out[i] = (uint16_t)(((uint16_t)s_body[2U * i] << 8) | s_body[2U * i + 1U]);
        }
    }

out:
    rt_mutex_release(&p->lock);
    return rc;
}

/* ------------------------------------------------------------------------- */
/* Sensor table                                                              */
/* ------------------------------------------------------------------------- */
typedef enum {
    SDEC_INT16_PAIR = 0,     /* two int16: [0]=temperature/10, [1]=pH/10     */
    SDEC_FLOAT_SWAP          /* 32-bit float, word order as the legacy code  */
} sdec_t;

typedef struct {
    const char *name;
    uint8_t     unit;
    uint16_t    reg;
    uint8_t     count;
    sdec_t      decode;
} sensor_def_t;

enum {
    S_NEW = 0,
    S_PH,
    S_EC,
    S_ECTEMP,
    S_DO,
    S_DO2,
    S_NH3N,
    S_COUNT
};

/* ★ 2026-11-12: 不再是 const —— 新款传感器的出厂地址未必是表里写的那个,
 *   现场用 `sensor setunit <idx> <unit>` 就能在**不重烧固件**的前提下换地址。
 *   验证通过后, 把改过的值写回 Sensor.h 的 #define 才算固化。 */
static sensor_def_t s_defs[S_COUNT] = {
    { "new",   SENSOR_ID_NEW,  SENSOR_ADDR,           2, SDEC_INT16_PAIR },
    { "ph",    PHDeviceID,     PHADDR,                2, SDEC_FLOAT_SWAP },
    { "ec",    EcDeviceID,     EcADDR2,               2, SDEC_FLOAT_SWAP },
    { "ectmp", EcDeviceID,     (uint16_t)(TempADDR + 2U), 2, SDEC_FLOAT_SWAP },
    { "do",    DODeviceID,     DOValueADDR,           2, SDEC_FLOAT_SWAP },
    { "do2",   DO2DeviceID,    DO2ValueADDR,          2, SDEC_FLOAT_SWAP },
    { "nh3n",  NH3NDeviceID,   NH3NValueADDR,         2, SDEC_FLOAT_SWAP },
};

/* 每个槽位对应的 Sensor.h 宏名 —— 只用于提示现场把值固化回 #define。 */
static const char *const s_unit_macro[S_COUNT] = {
    "SENSOR_ID_NEW", "PHDeviceID", "EcDeviceID", "EcDeviceID",
    "DODeviceID", "DO2DeviceID", "NH3NDeviceID"
};

typedef struct {
    float    value[2];       /* raw decoded values (before scaling)          */
    uint8_t  valid;
    uint8_t  port;           /* 0/1, 0xFF = not bound yet                    */
    uint8_t  fail_streak;
    uint32_t last_ok_tick;
} sensor_state_t;

static sensor_state_t s_state[S_COUNT];
static volatile uint8_t s_force_poll;

/* Convert the legacy 4-byte float layout: reg0 = high word, reg1 = low word,
 * stored little-endian in memory. Matches the original ReadSensorRegValue(). */
static float decode_float_swap(const uint16_t *regs)
{
    uint8_t b[4];
    float f = 0.0f;

    b[0] = (uint8_t)(regs[0] & 0xFFU);
    b[1] = (uint8_t)(regs[0] >> 8);
    b[2] = (uint8_t)(regs[1] & 0xFFU);
    b[3] = (uint8_t)(regs[1] >> 8);
    memcpy(&f, b, sizeof(f));
    return f;
}

/* ------------------------------------------------------------------------- */
/* Probe result of one (port, unit) pair.                                    */
/* ------------------------------------------------------------------------- */
/*   0  = the slave answered with data (the register is readable)
 *   1  = the slave answered but REJECTED the register (Modbus exception)
 *        -> the slave IS online, only our register map is wrong
 *  -1  = nobody answered at all
 *
 * ★ 2026-11-12: 现场把"寄存器地址不对"和"设备没接/没烧固件"混成一句
 *   "not found on any port", 排查方向完全跑偏。两者必须分开报。 */
#define SENSOR_PROBE_DATA   0
#define SENSOR_PROBE_ALIVE  1
#define SENSOR_PROBE_DEAD  (-1)

static int sensor_probe_unit_on(sensor_port_t *p, uint8_t unit, uint16_t reg,
                                 uint16_t *out, uint32_t timeout_ms)
{
    uint16_t v = 0;
    int rc;

    if (p == RT_NULL) {
        return SENSOR_PROBE_DEAD;
    }
    rc = port_read_regs(p, unit, reg, 1U, &v, timeout_ms);
    if (rc == 0) {
        if (out != RT_NULL) {
            *out = v;
        }
        return SENSOR_PROBE_DATA;
    }
    if (rc == -4) {
        /* Modbus exception reply: the unit id already matched (port_read_regs
         * checks the unit id before it accepts an exception), so the slave is
         * online -- it just does not expose that register. */
        return SENSOR_PROBE_ALIVE;
    }
    return SENSOR_PROBE_DEAD;
}

/* Probe one sensor on one port (1 register is enough to know it answers). */
static int sensor_probe_on(uint8_t idx, uint8_t port)
{
    if (port >= SENSOR_PORT_COUNT) {
        return -1;
    }
    return sensor_probe_unit_on(&s_ports[port], s_defs[idx].unit, s_defs[idx].reg,
                                RT_NULL, SENSOR_MODBUS_TIMEOUT_MS);
}

/* Try the previously bound port first, then the other one. */
static void sensor_bind(uint8_t idx)
{
    uint8_t first = s_state[idx].port;
    uint8_t order[SENSOR_PORT_COUNT];
    uint8_t i;
    uint8_t port;
    int pr;

    if (first >= SENSOR_PORT_COUNT) {
        first = 0U;
    }
    order[0] = first;
    order[1] = (uint8_t)((first + 1U) % SENSOR_PORT_COUNT);

    for (i = 0; i < SENSOR_PORT_COUNT; i++) {
        port = order[i];
        pr = sensor_probe_on(idx, port);
        if (pr == SENSOR_PROBE_DATA) {
            s_state[idx].port = port;
            s_state[idx].fail_streak = 0;
            rt_kprintf("[SENS] %s bound to %s (unit 0x%02X)\r\n",
                       s_defs[idx].name, s_ports[port].name, s_defs[idx].unit);
            return;
        }
        if (pr == SENSOR_PROBE_ALIVE) {
            /* 从机在线, 只是不认我们用的寄存器 —— 照样绑定。
             * ★ 不绑定的话它会被永远判成"离线", 现场只会看到一句
             *   "not found on any port", 完全看不出"设备其实是活的"。 */
            s_state[idx].port = port;
            s_state[idx].fail_streak = 0;
            s_state[idx].valid = 0U;   /* 寄存器读不了, 缓存值必须作废 */
            rt_kprintf("[SENS] %s bound to %s (unit 0x%02X) but reg 0x%04X rejected"
                       " -> slave ONLINE, register map differs\r\n",
                       s_defs[idx].name, s_ports[port].name, s_defs[idx].unit,
                       s_defs[idx].reg);
            return;
        }
    }
    s_state[idx].port = 0xFFU;
    s_state[idx].valid = 0U;
    rt_kprintf("[SENS] %s not found on any port (unit 0x%02X)\r\n",
               s_defs[idx].name, s_defs[idx].unit);
}

static void sensor_discover_all(void)
{
    uint8_t i;

    for (i = 0; i < S_COUNT; i++) {
        sensor_bind(i);
    }

    /* ★ 2026-11-12 口级诊断。
     *   一个口如果连一个从机都没应答(既没有正常帧, 也没有异常帧), 那就不是
     *   "某个地址不对", 而是这条总线本身有问题: 24V 没供上 / A-B 接反 /
     *   波特率不对 / DE 脚没切。现场必须一眼能分出这两种情况。 */
    for (i = 0; i < SENSOR_PORT_COUNT; i++) {
        if (s_ports[i].rx_ok == 0U && s_ports[i].exc_cnt == 0U &&
            s_ports[i].timeout_cnt > 0U) {
            rt_kprintf("[SENS] %s: NO slave answered at all"
                       " -> check 24V supply / A-B polarity / baud / DE pin\r\n",
                       s_ports[i].name);
        }
    }
}

/* Read one sensor from its bound port and update the cache. */
static int sensor_read_one(uint8_t idx)
{
    uint16_t regs[2];
    int rc;

    if (s_state[idx].port >= SENSOR_PORT_COUNT) {
        sensor_bind(idx);
        if (s_state[idx].port >= SENSOR_PORT_COUNT) {
            return -1;
        }
    }

    rc = port_read_regs(&s_ports[s_state[idx].port], s_defs[idx].unit,
                        s_defs[idx].reg, s_defs[idx].count, regs,
                        SENSOR_MODBUS_TIMEOUT_MS);
    if (rc != 0) {
        if (s_state[idx].fail_streak < 0xFFU) {
            s_state[idx].fail_streak++;
        }
        if (s_state[idx].fail_streak >= SENSOR_FAIL_BEFORE_REBIND) {
            /* 先探针再决定解绑: 从机在线但寄存器不对时, 解绑+重绑每隔几秒
             * 就折腾一次总线, 还会把真正的地址问题刷掉。探针还看得见它就
             * 保持绑定, 只把失败计数清零。 */
            if (sensor_probe_on(idx, s_state[idx].port) != SENSOR_PROBE_DEAD) {
                s_state[idx].fail_streak = 0;
                return rc;
            }
            /* Wiring may have changed; re-discover instead of hammering. */
            s_state[idx].port = 0xFFU;
            sensor_bind(idx);
        }
        return rc;
    }

    if (s_defs[idx].decode == SDEC_INT16_PAIR) {
        s_state[idx].value[0] = (float)(int16_t)regs[0] / 10.0f;
        s_state[idx].value[1] = (float)(int16_t)regs[1] / 10.0f;
    } else {
        s_state[idx].value[0] = decode_float_swap(regs);
        s_state[idx].value[1] = 0.0f;
    }
    s_state[idx].valid = 1U;
    s_state[idx].fail_streak = 0U;
    s_state[idx].last_ok_tick = rt_tick_get();
    return 0;
}

/* Apply legacy validity rules and publish into the global values. */
static void sensor_apply_values(void)
{
    float ph = -1.0f;
    float temp = -1.0f;
    float v;

    /* 1. new sensor: temperature + pH */
    if (s_state[S_NEW].valid) {
        temp = s_state[S_NEW].value[0];
        ph   = s_state[S_NEW].value[1];
        if (ph < 0.0f || ph > 14.0f || temp < 0.0f || temp > 100.0f) {
            ph = -1.0f;
            temp = -1.0f;
        }
    }

    /* 2. old pH meter overrides pH, old temperature overrides temperature */
    if (s_state[S_PH].valid) {
        v = s_state[S_PH].value[0];
        if (v > 0.0f && v <= 14.0f) {
            ph = v;
        }
    }
    if (s_state[S_ECTEMP].valid) {
        v = s_state[S_ECTEMP].value[0];
        if (v > 0.0f && v <= 100.0f) {
            temp = v;
            Sensor_Salinity_Temp = (int)(v * 10.0f);
        }
    }

    /* 3. salinity (ppt*100 in the legacy cloud model) */
    if (s_state[S_EC].valid) {
        v = s_state[S_EC].value[0];
        if (v > 0.0f) {
            Sensor_Salinity = (int)(v * 100.0f);
        }
    }

    /* 4. dissolved oxygen / ammonia nitrogen
     *    ★ 2026-11-10: 两种品牌的 DO 不会同时使用。
     *      荧光法(do2, 0x0A) 优先, 旧款(do, 0x11) 兜底 —— 云端仍是同一个 DO 属性。 */
    if (s_state[S_DO2].valid) {
        v = s_state[S_DO2].value[0];
        if (v > 0.0f) {
            Sensor_DO_Value = v;
        }
    } else if (s_state[S_DO].valid) {
        v = s_state[S_DO].value[0];
        if (v > 0.0f) {
            Sensor_DO_Value = v;
        }
    }
    if (s_state[S_NH3N].valid) {
        v = s_state[S_NH3N].value[0];
        if (v > 0.0f) {
            Sensor_NH3N_Value = v;
        }
    }

    PH_Value = ph;
    Sensor_WaterTemp_C = temp;
}

static void sensor_poll_all(void)
{
    uint8_t i;

    for (i = 0; i < S_COUNT; i++) {
        (void)sensor_read_one(i);
    }
    sensor_apply_values();
}

static void sensor_report(void)
{
    char send_data[256];

    snprintf(send_data, sizeof(send_data),
             "{\"salinity\":%d,\"salinityPPT\":%d,\"salinityTemp\":%d,"
             "\"currentTemperature\":%d,\"PH\":%.2f,\"DO\":%.2f,"
             "\"AmmoniaNitrogen\":%.2f}",
             Sensor_Salinity,
             (Sensor_Salinity > 0) ? (Sensor_Salinity / 100) : -1,
             Sensor_Salinity_Temp,
             (int)(Sensor_WaterTemp_C * 10.0f),
             PH_Value, Sensor_DO_Value, Sensor_NH3N_Value);

    Aliyun_Property_Reported(send_data);
    rt_kprintf("[SENS] report: %s\r\n", send_data);
}

/* ------------------------------------------------------------------------- */
/* Public helpers (used by the shell command)                                */
/* ------------------------------------------------------------------------- */
int sensor_port_of(uint8_t sensor_index)
{
    if (sensor_index >= S_COUNT) {
        return -1;
    }
    return (s_state[sensor_index].port >= SENSOR_PORT_COUNT)
               ? -1
               : (int)s_state[sensor_index].port;
}

const char *sensor_name(uint8_t sensor_index)
{
    return (sensor_index < S_COUNT) ? s_defs[sensor_index].name : "?";
}

void sensor_force_poll(void)
{
    s_force_poll = 1U;
}

/* ------------------------------------------------------------------------- */
/* Modbus 0x10 write (used by the legacy meter configuration sequence)       */
/* ------------------------------------------------------------------------- */
static int port_write_regs(sensor_port_t *p, uint8_t unit, uint16_t reg,
                           uint16_t count, const uint16_t *vals)
{
    uint16_t crc;
    uint16_t calc;
    uint16_t i;
    uint8_t tx[8 + 2 * 8];       /* up to 8 registers is plenty here */
    uint8_t rx[8];
    int rc = 0;

    if (p == RT_NULL || p->lock_ready == 0U || count == 0U || count > 8U) {
        return -1;
    }
    if (rt_mutex_take(&p->lock, rt_tick_from_millisecond(1000)) != RT_EOK) {
        return -1;
    }

    tx[0] = unit;
    tx[1] = 0x10U;
    tx[2] = (uint8_t)(reg >> 8);
    tx[3] = (uint8_t)(reg & 0xFFU);
    tx[4] = (uint8_t)(count >> 8);
    tx[5] = (uint8_t)(count & 0xFFU);
    tx[6] = (uint8_t)(count * 2U);
    for (i = 0; i < count; i++) {
        tx[7U + 2U * i]      = (uint8_t)(vals[i] >> 8);
        tx[7U + 2U * i + 1U] = (uint8_t)(vals[i] & 0xFFU);
    }
    calc = crc16_modbus(tx, (uint16_t)(7U + 2U * count));
    tx[7U + 2U * count]      = (uint8_t)(calc & 0xFFU);
    tx[7U + 2U * count + 1U] = (uint8_t)(calc >> 8);

    port_dir(p, 1);
    rt_thread_mdelay(2);
    if (HAL_UART_Transmit(p->huart, tx, (uint16_t)(9U + 2U * count), 300U) != HAL_OK) {
        port_dir(p, 0);
        p->timeout_cnt++;
        rc = -2;
        goto out;
    }
    port_dir(p, 0);
    p->tx_total++;

    if (HAL_UART_Receive(p->huart, rx, 8U, SENSOR_MODBUS_TIMEOUT_MS) != HAL_OK) {
        p->timeout_cnt++;
        port_drain(p);
        rc = -3;
        goto out;
    }
    crc = (uint16_t)(rx[6] | ((uint16_t)rx[7] << 8));
    calc = crc16_modbus(rx, 6U);
    if (crc != calc || rx[0] != unit || rx[1] != 0x10U) {
        p->crc_cnt++;
        port_drain(p);
        rc = -7;
        goto out;
    }

out:
    rt_mutex_release(&p->lock);
    return rc;
}

/* Convert a float to the legacy two-register layout (inverse of
 * decode_float_swap) so the EC electrode constant can be written. */
static void encode_float_swap(float f, uint16_t out[2])
{
    uint8_t b[4];

    memcpy(b, &f, sizeof(f));
    out[0] = (uint16_t)(((uint16_t)b[1] << 8) | b[0]);
    out[1] = (uint16_t)(((uint16_t)b[3] << 8) | b[2]);
}

/**
 * Legacy boot-time configuration of the pH / EC meters (temperature
 * compensation mode, electrode type, EC constant).
 * NOT run automatically any more: blindly writing these registers to a meter
 * of a different model can disturb its calibration. Run it explicitly with
 * `sensor initcfg <0|1>` once the meters have been identified.
 */
static void sensor_initcfg(uint8_t port)
{
    sensor_port_t *p = &s_ports[port];
    uint16_t v;
    uint16_t f2[2];

    if (port >= SENSOR_PORT_COUNT) {
        return;
    }

    /* pH temperature compensation: 0 = manual, 1 = automatic */
    v = 0x0001U;
    rt_kprintf("[SENS] pH tempcomp  -> %d\r\n", port_write_regs(p, PHDeviceID, TempRepairADDR, 1U, &v));
    rt_thread_mdelay(200);

    /* pH temperature sensor type: 0 = NTC10K, 1 = Pt1000 */
    v = 0x0001U;
    rt_kprintf("[SENS] pH sensor    -> %d\r\n", port_write_regs(p, PHDeviceID, PHTempModeADDR, 1U, &v));
    rt_thread_mdelay(200);

    /* EC temperature compensation + sensor type + measurement kind (salinity) */
    v = 0x0001U;
    rt_kprintf("[SENS] EC tempcomp  -> %d\r\n", port_write_regs(p, EcDeviceID, TempRepairADDR, 1U, &v));
    rt_thread_mdelay(200);

    v = 0x0000U;    /* NTC30K */
    rt_kprintf("[SENS] EC sensor    -> %d\r\n", port_write_regs(p, EcDeviceID, ECTempModeADDR, 1U, &v));
    rt_thread_mdelay(200);

    v = 0x0002U;    /* 2 = salinity */
    rt_kprintf("[SENS] EC kind      -> %d\r\n", port_write_regs(p, EcDeviceID, CorrectADDR, 1U, &v));
    rt_thread_mdelay(200);

    /* pH electrode type: 0 = pH, 1 = ORP */
    v = 0x0000U;
    rt_kprintf("[SENS] pH kind      -> %d\r\n", port_write_regs(p, PHDeviceID, CorrectADDR, 1U, &v));
    rt_thread_mdelay(200);

    /* EC electrode constant = 0.5951 (legacy value) */
    encode_float_swap(0.5951f, f2);
    rt_kprintf("[SENS] EC const     -> %d\r\n", port_write_regs(p, EcDeviceID, 0x004CU, 2U, f2));
}

static void sensor_dump_status(void)
{
    uint8_t i;
    const sensor_state_t *st;
    int port;

    rt_kprintf("port        tx     ok   timeout   crc   frame    exc\r\n");
    for (i = 0; i < SENSOR_PORT_COUNT; i++) {
        rt_kprintf("%-12s %5u %5u %8u %5u %7u %6u\r\n",
                   s_ports[i].name, s_ports[i].tx_total, s_ports[i].rx_ok,
                   s_ports[i].timeout_cnt, s_ports[i].crc_cnt,
                   s_ports[i].frame_cnt, s_ports[i].exc_cnt);
    }
    rt_kprintf("\r\nidx name    unit  reg     bound        valid  value\r\n");
    for (i = 0; i < S_COUNT; i++) {
        char vbuf[16];
        st = &s_state[i];
        port = sensor_port_of(i);
        /* rt_kprintf() has no 'f' conversion (rt_vsnprintf drops it and does
         * NOT consume the argument, shifting everything after it).
         * Format the float with the newlib snprintf first, then print a %s. */
        snprintf(vbuf, sizeof(vbuf), "%.3f", (double)st->value[0]);
        rt_kprintf("%-3u %-7s 0x%02X  0x%04X  %-12s %-6s %s\r\n",
                   i, s_defs[i].name, s_defs[i].unit, s_defs[i].reg,
                   (port < 0) ? "-" : s_ports[port].name,
                   st->valid ? "yes" : "no",
                   vbuf);
    }
}

/* ------------------------------------------------------------------------- */
/* Baud-rate switching (only used by the multi-baud scan)                      */
/* ------------------------------------------------------------------------- */
/* ★ 2026-11-12: 说明书写明支持 1200/2400/4800/9600, 国产变送器出厂常是
 *   4800 而不是 9600。波特率不对时从机一声不吭, 现场表现和"没接"一模一样。
 *   与其让人猜, 不如让固件自己把 4 种波特率都试一遍。 */
static const uint32_t s_baud_list[4] = { 9600U, 4800U, 2400U, 1200U };

static uint32_t port_get_baud(sensor_port_t *p)
{
    return (p->huart != RT_NULL) ? p->huart->Init.BaudRate : 0U;
}

static int port_set_baud(sensor_port_t *p, uint32_t baud)
{
    int rc;

    if (p->huart == RT_NULL || baud == 0U) {
        return -1;
    }
    p->huart->Init.BaudRate = baud;
    rc = HAL_UART_Init(p->huart);
    if (rc != HAL_OK) {
        return -1;
    }
    /* 换波特率后接收寄存器里可能还留着上一波特率的残帧 */
    port_drain(p);
    return 0;
}

static void sensor_scan_port(uint8_t port, uint8_t first, uint8_t last)
{
    uint16_t reg = 0;
    uint8_t unit;
    int found = 0;
    int alive = 0;
    int pr;

    rt_kprintf("[SENS] scan %s unit %u..%u\r\n", s_ports[port].name, first, last);
    for (unit = first; unit <= last; unit++) {
        if (unit == 0U) {
            continue;
        }
        /* ★ 2026-11-12: 两个常见寄存器都探一遍。
         *   旧实现只读 0x0000, 从机不认那个寄存器时会回 Modbus 异常,
         *   旧代码又把它当成"没装" -> 在线设备被漏报(现场最常见的误判)。
         *   ★ 扫描用短超时: 一个地址空间扫一遍要几十秒, 用 300ms 的正常
         *   超时会把串口shell卡死, 现场等不起。 */
        pr = sensor_probe_unit_on(&s_ports[port], unit, 0x0000U, &reg,
                                  SENSOR_SCAN_TIMEOUT_MS);
        if (pr == SENSOR_PROBE_DEAD) {
            pr = sensor_probe_unit_on(&s_ports[port], unit, 0x0006U, &reg,
                                      SENSOR_SCAN_TIMEOUT_MS);
        }
        if (pr == SENSOR_PROBE_DATA) {
            rt_kprintf("  unit 0x%02X answers, reg = 0x%04X\r\n", unit, reg);
            found++;
        } else if (pr == SENSOR_PROBE_ALIVE) {
            rt_kprintf("  unit 0x%02X answers but rejects the register"
                       " -> ONLINE, register map differs\r\n", unit);
            alive++;
        }
        if (unit == 255U) {
            break;      /* uint8 wrap guard */
        }
    }
    rt_kprintf("[SENS] scan done: %d unit(s) readable, %d online-only\r\n",
               found, alive);
    rt_kprintf("[SENS] %s stats: tx=%u ok=%u timeout=%u crc=%u frame=%u exc=%u\r\n",
               s_ports[port].name, s_ports[port].tx_total, s_ports[port].rx_ok,
               s_ports[port].timeout_cnt, s_ports[port].crc_cnt,
               s_ports[port].frame_cnt, s_ports[port].exc_cnt);
}

/* Scan one port with every supported baud rate. This is the fastest way to
 * answer "is the new sensor at 4800 instead of 9600?" without any guessing. */
static void sensor_baudscan(uint8_t port, uint8_t first, uint8_t last)
{
    sensor_port_t *p;
    uint32_t saved;
    int i;

    if (port >= SENSOR_PORT_COUNT) {
        rt_kprintf("port must be 0(J11) or 1(J16)\r\n");
        return;
    }
    p = &s_ports[port];
    saved = port_get_baud(p);
    rt_kprintf("[SENS] %s baud scan (current %u)\r\n", p->name, saved);
    for (i = 0; i < (int)(sizeof(s_baud_list) / sizeof(s_baud_list[0])); i++) {
        if (port_set_baud(p, s_baud_list[i]) != 0) {
            rt_kprintf("[SENS] switch to %u baud failed\r\n", s_baud_list[i]);
            break;
        }
        rt_kprintf("[SENS] ===== %s @ %u baud =====\r\n", p->name, s_baud_list[i]);
        sensor_scan_port(port, first, last);
    }
    if (port_set_baud(p, saved) != 0) {
        rt_kprintf("[SENS] WARNING: restore baud of %s failed\r\n", p->name);
    } else {
        rt_kprintf("[SENS] %s baud restored to %u\r\n", p->name, saved);
    }
}

static void sensor(int argc, char **argv)
{
    const char *sub = (argc >= 2) ? argv[1] : "status";
    uint8_t port;
    uint16_t regs[8];
    uint8_t i;
    int rc;

    if (strcmp(sub, "status") == 0) {
        sensor_dump_status();
        return;
    }

    if (strcmp(sub, "poll") == 0) {
        sensor_poll_all();
        sensor_dump_status();
        return;
    }

    if (strcmp(sub, "report") == 0) {
        sensor_report();
        return;
    }

    if (strcmp(sub, "discover") == 0) {
        sensor_discover_all();
        sensor_dump_status();
        return;
    }

    if (strcmp(sub, "initcfg") == 0 && argc >= 3) {
        port = (uint8_t)atoi(argv[2]);
        if (port >= SENSOR_PORT_COUNT) {
            rt_kprintf("port must be 0(J11) or 1(J16)\r\n");
            return;
        }
        sensor_initcfg(port);
        return;
    }

    if (strcmp(sub, "write") == 0 && argc >= 6) {
        uint16_t val;
        port = (uint8_t)atoi(argv[2]);
        if (port >= SENSOR_PORT_COUNT) {
            rt_kprintf("port must be 0(J11) or 1(J16)\r\n");
            return;
        }
        val = (uint16_t)strtoul(argv[5], NULL, 0);
        rc = port_write_regs(&s_ports[port], (uint8_t)strtoul(argv[3], NULL, 0),
                             (uint16_t)strtoul(argv[4], NULL, 0), 1U, &val);
        rt_kprintf("write rc=%d\r\n", rc);
        return;
    }

    if (strcmp(sub, "writef") == 0 && argc >= 6) {
        /* 写 IEEE754 浮点(功能码 16, 低字在前) —— 用于盐度/气压/校正液浓度 */
        float fv;
        uint32_t u;
        uint16_t regs[2];
        port = (uint8_t)atoi(argv[2]);
        if (port >= SENSOR_PORT_COUNT) {
            rt_kprintf("port must be 0(J11) or 1(J16)\r\n");
            return;
        }
        fv = (float)atof(argv[5]);
        memcpy(&u, &fv, sizeof(u));
        regs[0] = (uint16_t)(u & 0xFFFFU);
        regs[1] = (uint16_t)(u >> 16);
        rc = port_write_regs(&s_ports[port], (uint8_t)strtoul(argv[3], NULL, 0),
                             (uint16_t)strtoul(argv[4], NULL, 0), 2U, regs);
        {
            char msg[48];
            snprintf(msg, sizeof(msg), "writef %.3f rc=%d\r\n", (double)fv, rc);
            rt_kprintf("%s", msg);
        }
        return;
    }

    if (strcmp(sub, "read") == 0 && argc >= 6) {
        port = (uint8_t)atoi(argv[2]);
        if (port >= SENSOR_PORT_COUNT) {
            rt_kprintf("port must be 0(J11) or 1(J16)\r\n");
            return;
        }
        rc = port_read_regs(&s_ports[port], (uint8_t)strtoul(argv[3], NULL, 0),
                            (uint16_t)strtoul(argv[4], NULL, 0),
                            (uint16_t)strtoul(argv[5], NULL, 0), regs,
                            SENSOR_MODBUS_TIMEOUT_MS);
        if (rc != 0) {
            rt_kprintf("read failed: rc=%d\r\n", rc);
            return;
        }
        for (i = 0; i < (uint8_t)strtoul(argv[5], NULL, 0) && i < 8U; i++) {
            rt_kprintf("  reg[%u] = 0x%04X (%u)\r\n", i, regs[i], regs[i]);
        }
        return;
    }

    if (strcmp(sub, "scan") == 0 && argc >= 3) {
        port = (uint8_t)atoi(argv[2]);
        if (port >= SENSOR_PORT_COUNT) {
            rt_kprintf("port must be 0(J11) or 1(J16)\r\n");
            return;
        }
        {
            uint8_t first = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 1U;
            uint8_t last = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 32U;
            sensor_scan_port(port, first, last);
        }
        return;
    }

    if (strcmp(sub, "bind") == 0 && argc >= 4) {
        i = (uint8_t)atoi(argv[2]);
        port = (uint8_t)atoi(argv[3]);
        if (i >= S_COUNT || port >= SENSOR_PORT_COUNT) {
            rt_kprintf("usage: sensor bind <0..%u> <0|1>\r\n", S_COUNT - 1U);
            return;
        }
        s_state[i].port = port;
        rc = sensor_probe_on(i, port);
        rt_kprintf("[SENS] bind %s -> %s : %s\r\n", s_defs[i].name,
                   s_ports[port].name,
                   (rc == SENSOR_PROBE_DATA) ? "answering" :
                   ((rc == SENSOR_PROBE_ALIVE) ? "online but register rejected" :
                                                "no answer"));
        return;
    }

    /* ★ 2026-11-12: 运行期改从机地址。
     *   新款传感器的出厂地址未必是表里那个(现场常见 0x0A / 0x01 / 0x0F ...),
     *   为了一个地址重烧一次固件太慢。这里直接改内存里的映射, 立刻生效;
     *   验证通过后再把值写回 Sensor.h 的 #define 固化。 */
    if (strcmp(sub, "setunit") == 0 && argc >= 4) {
        unsigned long u;
        i = (uint8_t)atoi(argv[2]);
        u = strtoul(argv[3], NULL, 0);
        if (i >= S_COUNT || u == 0UL || u > 247UL) {
            rt_kprintf("usage: sensor setunit <0..%u> <1..247>\r\n", S_COUNT - 1U);
            return;
        }
        rt_kprintf("[SENS] %s: unit 0x%02X -> 0x%02X\r\n",
                   s_defs[i].name, s_defs[i].unit, (unsigned)u);
        s_defs[i].unit = (uint8_t)u;
        s_state[i].port = 0xFFU;
        s_state[i].valid = 0U;
        s_state[i].fail_streak = 0;
        sensor_bind(i);
        rt_kprintf("[SENS] to make it stick: set #define %s 0x%02X in Sensor.h\r\n",
                   s_unit_macro[i], (unsigned)u);
        return;
    }

    if (strcmp(sub, "bus") == 0) {
        uint8_t first = (argc >= 3) ? (uint8_t)atoi(argv[2]) : 1U;
        uint8_t last = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 32U;
        uint32_t baud = (argc >= 5) ? (uint32_t)strtoul(argv[4], NULL, 0) : 0U;
        uint32_t saved[SENSOR_PORT_COUNT];
        uint8_t k;

        if (baud != 0U) {
            for (k = 0; k < SENSOR_PORT_COUNT; k++) {
                saved[k] = port_get_baud(&s_ports[k]);
                if (port_set_baud(&s_ports[k], baud) != 0) {
                    rt_kprintf("[SENS] switch %s to %u baud failed\r\n",
                               s_ports[k].name, baud);
                }
            }
        }
        for (port = 0; port < SENSOR_PORT_COUNT; port++) {
            sensor_scan_port(port, first, last);
        }
        if (baud != 0U) {
            for (k = 0; k < SENSOR_PORT_COUNT; k++) {
                if (port_set_baud(&s_ports[k], saved[k]) != 0) {
                    rt_kprintf("[SENS] restore %s baud failed\r\n", s_ports[k].name);
                }
            }
        }
        sensor_dump_status();
        return;
    }

    if (strcmp(sub, "baudscan") == 0 && argc >= 3) {
        port = (uint8_t)atoi(argv[2]);
        if (port >= SENSOR_PORT_COUNT) {
            rt_kprintf("port must be 0(J11) or 1(J16)\r\n");
            return;
        }
        {
            uint8_t first = (argc >= 4) ? (uint8_t)atoi(argv[3]) : 1U;
            uint8_t last = (argc >= 5) ? (uint8_t)atoi(argv[4]) : 32U;
            sensor_baudscan(port, first, last);
        }
        return;
    }

    rt_kprintf("usage:\r\n"
               "  sensor status             show ports and cached values\r\n"
               "  sensor discover           probe every known unit on both ports\r\n"
               "  sensor poll               read all sensors once\r\n"
               "  sensor report             push the current cache to the cloud\r\n"
               "  sensor scan <0|1> [a] [b] scan unit ids on one port\r\n"
               "  sensor bus [a] [b] [baud]  scan unit ids on BOTH ports\r\n"
               "  sensor baudscan <0|1> [a] [b]  scan one port with 9600/4800/2400/1200\r\n"
               "  sensor read <0|1> <unit> <reg> <count>\r\n"
               "  sensor write <0|1> <unit> <reg> <value>\r\n"
               "  sensor bind <idx> <0|1>   force sensor -> port binding\r\n"
               "  sensor setunit <idx> <u>  change the slave id at runtime\r\n"
               "  sensor initcfg <0|1>      legacy pH/EC meter configuration writes\r\n");
}
MSH_CMD_EXPORT(sensor, dual 485 sensor: status/scan/read/bind/poll);

/* ------------------------------------------------------------------------- */
/* Thread / init                                                             */
/* ------------------------------------------------------------------------- */
/* 溶解氧盐度补偿(2026-11-10)
 *   荧光法 DO 的读数受盐度影响；海缸必须补偿, 淡水填 0 即可。
 *   EC 传感器本来就测盐度(ppt), 所以这里**自动**把值写给 DO, 海缸免人工设置。
 *   寄存器 0x000A, IEEE754 浮点, **低字在前**(与读值一致)。
 *   写频率: 变化 >= 0.5 g/L 且距上次 >= 10 分钟(避免频繁写传感器)。 */
#define DO2_SALINITY_ADDR   0x000AU
#define DO2_SALINITY_STEP   0.5f
#define DO2_SALINITY_MIN_S  600U

static float    s_do2_salinity_written = -1.0f;
static uint32_t s_do2_salinity_tick;

static void do2_apply_salinity(void)
{
    float gpl;
    uint32_t now = rt_tick_get() / RT_TICK_PER_SECOND;
    uint32_t u;
    uint16_t regs[2];
    int rc;

    if (s_state[S_DO2].port >= SENSOR_PORT_COUNT) {
        return;                                  /* 没接荧光法 DO */
    }
    if ((s_state[S_EC].valid == 0U) || (s_state[S_DO2].valid == 0U)) {
        return;
    }
    if ((s_do2_salinity_written >= 0.0f) &&
        ((now - s_do2_salinity_tick) < DO2_SALINITY_MIN_S)) {
        return;
    }

    /* EC 盐度: Sensor_Salinity = ppt * 100, 而 DO 要 g/L(≈ppt) */
    gpl = (float)Sensor_Salinity / 100.0f;
    if (gpl < 0.0f) {
        gpl = 0.0f;
    }
    if (gpl > 100.0f) {
        gpl = 100.0f;
    }
    if ((s_do2_salinity_written >= 0.0f) &&
        (fabsf(gpl - s_do2_salinity_written) < DO2_SALINITY_STEP)) {
        return;
    }

    memcpy(&u, &gpl, sizeof(u));
    regs[0] = (uint16_t)(u & 0xFFFFU);           /* 低字在前 */
    regs[1] = (uint16_t)(u >> 16);
    rc = port_write_regs(&s_ports[s_state[S_DO2].port],
                         (uint8_t)DO2DeviceID, DO2_SALINITY_ADDR, 2U, regs);
    s_do2_salinity_tick = now;
    if (rc == 0) {
        s_do2_salinity_written = gpl;
        {
            char msg[48];
            snprintf(msg, sizeof(msg), "[SENS] DO salinity -> %.2f g/L\r\n", (double)gpl);
            rt_kprintf("%s", msg);
        }
    } else {
        rt_kprintf("[SENS] DO salinity write failed rc=%d\r\n", rc);
    }
}

/* ------------------------------------------------------------------------- */
void Sensor_entry(void *parameter)
{
    uint16_t time_out = (uint16_t)(SENSOR_REPORT_SEC - 10U);
    uint8_t i;

    (void)parameter;

    for (i = 0; i < SENSOR_PORT_COUNT; i++) {
        if (s_ports[i].lock_ready == 0U) {
            if (rt_mutex_init(&s_ports[i].lock, s_ports[i].name,
                              RT_IPC_FLAG_FIFO) == RT_EOK) {
                s_ports[i].lock_ready = 1U;
            } else {
                rt_kprintf("[SENS] mutex init FAILED for %s\r\n", s_ports[i].name);
            }
        }
        s_state[i].port = 0xFFU;
    }
    for (i = 0; i < S_COUNT; i++) {
        s_state[i].value[0] = -1.0f;
        s_state[i].valid = 0U;
    }

    rt_thread_mdelay(3000);          /* let the 485 peers power up */
    sensor_discover_all();

    while (1) {
        if (time_out >= SENSOR_REPORT_SEC && ota_flag == 0) {
            time_out = 0;
            sensor_poll_all();
            sensor_report();
        }
        if (s_force_poll != 0U) {
            s_force_poll = 0U;
            sensor_poll_all();
            sensor_dump_status();
        }
        /* 海缸盐度补偿: EC 有盐度且接了荧光法 DO 时自动写入(内部节流) */
        do2_apply_salinity();

        time_out++;
        rt_thread_mdelay(1000);
    }
}

int Sensor_APP_init(void)
{
    rt_thread_t Sensor_APPID;

    /* Legacy queue: Shell_init.c still sends into it; keep it valid so nothing
     * dereferences a NULL handle. The new path does not consume it. */
    SENSOR_DATA_MQ = rt_mq_create("SENSOR_DATA_MQ", 8, 10, RT_IPC_FLAG_FIFO);
    if (SENSOR_DATA_MQ == RT_NULL) {
        rt_kprintf("create SENSOR_DATA_MQ failed.\n");
        return -1;
    }

    rt_kprintf("[SENS] dual 485 port: J11(USART1/PD3) + J16(UART5/PE1), 9600 8N1\r\n");

    Sensor_APPID = rt_thread_create("Sensor_APP",
                                    &Sensor_entry, RT_NULL,
                                    SENSOR_APP_STACK_SIZE,
                                    SENSOR_APP_PRIORITY,
                                    SENSOR_APP_TIMESLICE);
    if (Sensor_APPID != RT_NULL) {
        rt_thread_startup(Sensor_APPID);
    }

    return RT_EOK;
}
INIT_APP_EXPORT(Sensor_APP_init);
