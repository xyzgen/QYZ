#ifndef FU6866_MODBUS_H
#define FU6866_MODBUS_H
#include <stdint.h>
#include <stddef.h>

/* User-confirmed FishV4.0Desktop protocol; each UART has its own slave 1. */
enum { FU_OK = 0, FU_BAD_FRAME = -1, FU_EXCEPTION = -2 };
uint16_t fu_crc16(const uint8_t *data, size_t len);
uint8_t fu_power_percent(uint16_t legacy_power);
void fu_write_request(uint8_t frame[8], uint8_t percent);
void fu_read_request(uint8_t frame[8]);
int fu_parse_write(const uint8_t *frame, size_t len, uint8_t percent, uint8_t *exception);
int fu_parse_read(const uint8_t *frame, size_t len, uint16_t regs[3], uint8_t *exception);
#endif
