#include "pump.h"
#include "fu6866_modbus.h"
#include "input_output.h"
#include "rtthread.h"
#include "rthw.h"
#include "sys_config.h"
#include <stdlib.h>
#include <string.h>

/* One worker owns both HAL UARTs. Callers only change requests under a short
 * IRQ lock. A stop during the 5s valve delay therefore cancels the start. */
static volatile uint8_t requested[2];
static volatile uint8_t fault_latched;
static volatile uint8_t protect_active;
static uint32_t protect_until;
static pump_status_t status[2];
static UART_HandleTypeDef *const ports[2] = { &huart2, &huart6 };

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

static int exchange(unsigned index, uint8_t percent, int read, uint16_t regs[3], uint8_t *exception)
{
    uint8_t tx[8], rx[11], extra;
    size_t len;
    UART_HandleTypeDef *uart = ports[index];
    int ret;
    *exception = 0;
    if (read) fu_read_request(tx); else fu_write_request(tx, percent);
    if (quiet(uart) || HAL_UART_Transmit(uart, tx, 8, 40) != HAL_OK) return -3;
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

static void trip(unsigned index, int error)
{
    rt_base_t key;
    power_enable(0); /* VM feeds the two motor bridges, not JD outputs. */
    key = rt_hw_interrupt_disable();
    requested[0] = requested[1] = 0;
    fault_latched = 1;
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

static void publish_status(unsigned index, const pump_status_t *value)
{
    rt_base_t key = rt_hw_interrupt_disable();
    status[index] = *value;
    rt_hw_interrupt_enable(key);
}

static void PUMP_entry(void *parameter)
{
    uint8_t targets[2], previous1 = 0, powered = 0, initialized[2] = {0, 0};
    uint8_t errors[2] = {0, 0};
    uint32_t valve_at = 0, power_at = 0, query_at[2] = {0, 0};
    unsigned i;
    rt_base_t key;
    (void)parameter;
    power_enable(0);
    Back_water_Down;
    for (;;) {
        uint32_t now = HAL_GetTick();
        key = rt_hw_interrupt_disable();
        targets[0] = effective_request(0, now); targets[1] = requested[1];
        rt_hw_interrupt_enable(key);
        if (fault_latched) {
            power_enable(0); powered = 0;
            initialized[0] = initialized[1] = 0;
            previous1 = 0;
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
            ret = exchange(i, desired, read, regs, &exception);
            value.last_error = ret;
            value.exception_code = exception;
            if (ret == FU_OK) {
                errors[i] = 0;
                if (read) {
                    value.rpm = regs[0];
                    value.voltage_current_raw = regs[1];
                    value.chip_fault = regs[2];
                    value.last_feedback_ms = HAL_GetTick();
                    value.feedback_valid = 1;
                    query_at[i] = HAL_GetTick();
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
            if (ret == FU_EXCEPTION || errors[i] >= 3 || (read && ret == FU_OK && value.chip_fault)) {
                trip(i, ret != FU_OK ? ret : -4);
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
                power_enable(0); powered = 0;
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
    rt_thread_t thread = rt_thread_create("PUMP", PUMP_entry, RT_NULL,
                            PUMP_STACK_SIZE, PUMP_PRIORITY, PUMP_TIMESLICE);
    if (!thread) return -RT_ENOMEM;
    return rt_thread_startup(thread);
}
INIT_APP_EXPORT(pump_init);

void pump(int argc, char **argv)
{
    unsigned i;
    if (argc == 2 && !strcmp(argv[1], "clear")) {
        rt_kprintf("clear=%d\n", pump_clear_fault()); return;
    }
    if (argc == 3) {
        long number = strtol(argv[1], RT_NULL, 10);
        long power = strtol(argv[2], RT_NULL, 10);
        if (power < 0 || power > 1000 || number < 1 || number > 2) {
            rt_kprintf("usage: pump [1|2 power(0..1000)] | clear\n"); return;
        }
        request((unsigned)number - 1, (uint16_t)power);
    }
    for (i = 1; i <= 2; ++i) {
        pump_status_t v;
        pump_get_status(i, &v);
        rt_kprintf("pump%u request=%u ack=%u(valid=%u) online=%u rpm=%u feedback=%u rawVI=%04x fault=%04x err=%d exception=%u latch=%u\n",
            i, v.requested_percent, v.acknowledged_percent, v.command_valid, v.online,
            v.rpm, v.feedback_valid, v.voltage_current_raw, v.chip_fault, v.last_error,
            v.exception_code, v.fault_latched);
    }
}
MSH_CMD_EXPORT(pump, FU6866 status and control);
