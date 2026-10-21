#ifndef __LED_H
#define __LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void Ctrl_LED1_RGB(uint8_t R,uint8_t G,uint8_t B);		//通道 1 LED
void Ctrl_LED2_RGB(uint8_t R,uint8_t G,uint8_t B);		//通道 2 LED
void Ctrl_LED_RGB(uint8_t R,uint8_t G,uint8_t B);		//通道 1，2  LED
void Ctrl_LED_Fan(uint8_t power);
void Ctrl_LED_WY(uint8_t W,uint8_t Y);
#ifdef __cplusplus
}
#endif

#endif /* __LED_H */

