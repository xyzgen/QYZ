#ifndef __PUMP_H
#define __PUMP_H
#include "main.h"
#define PUMP_PRIORITY 15
#define PUMP_STACK_SIZE 1536
#define PUMP_TIMESLICE 10
typedef struct {
    uint8_t requested_percent, acknowledged_percent, command_valid;
    uint8_t online, feedback_valid, exception_code, fault_latched;
    uint16_t rpm, voltage_current_raw, chip_fault;
    uint32_t last_feedback_ms;
    int last_error;
} pump_status_t;
void ctrl_pump1_power(uint16_t power);
void ctrl_pump2_power(uint16_t power);
void pump1(uint16_t power);
void pump2(uint16_t power);
void CirPump_StartProtect(uint32_t seconds);
int pump_get_status(unsigned pump_number, pump_status_t *out);
int pump_clear_fault(void);
#endif
