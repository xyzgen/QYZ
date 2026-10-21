/* ==========================================================================
 * [DEPRECATED / 未参与 V4 编译] 本文件不在 f429_flsh4_0.uvprojx 里, 不会编进固件.
 * 灯光驱动在 V4 已整体 stub 成 unavailable() 空实现(新板没有灯光输出).
 * 仅作迁移参考, 不要在这里加功能.
 * ==========================================================================
/* V4 has no confirmed replacement for the old five-color lighting/fan.
 * Preserve business API, reject hardware output explicitly, never touch timers. */
#include "LED.h"
#include "rtthread.h"
static void unavailable(void)
{
    static uint8_t reported;
    if (!reported) {
        reported = 1;
        rt_kprintf("[board] lighting/fan unavailable: V4 output hardware unconfirmed\n");
    }
}
void Ctrl_LED1_RGB(uint8_t r,uint8_t g,uint8_t b)
{ (void)r; (void)g; (void)b; unavailable(); }
void Ctrl_LED2_RGB(uint8_t r,uint8_t g,uint8_t b)
{ (void)r; (void)g; (void)b; unavailable(); }
void Ctrl_LED_RGB(uint8_t r,uint8_t g,uint8_t b)
{ (void)r; (void)g; (void)b; unavailable(); }
void Ctrl_LED_WY(uint8_t w,uint8_t y) { (void)w; (void)y; unavailable(); }
void Ctrl_LED_Fan(uint8_t power) { (void)power; unavailable(); }
