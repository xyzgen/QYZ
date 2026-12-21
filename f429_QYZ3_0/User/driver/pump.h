#ifndef __PUMP_H
#define __PUMP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define PUMP_PRIORITY      15
#define PUMP_STACK_SIZE    500
#define PUMP_TIMESLICE     10
	
void ctrl_pump1_power(uint16_t power);		
void ctrl_pump2_power(uint16_t power);

void pump1(uint16_t power);
void pump2(uint16_t power);


#ifdef __cplusplus
}
#endif

#endif /* __PUMP_H */

