#include "fu6866_modbus.h"

uint16_t fu_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xffff;
    size_t i;
    unsigned bit;
    for (i = 0; i < len; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1) ? 0xa001 : 0));
    }
    return crc;
}

uint8_t fu_power_percent(uint16_t power)
{
    if (power > 1000) power = 1000;
    /* Preserve every nonzero request; existing application uses 400..1000. */
    return power ? (uint8_t)((power + 9u) / 10u) : 0;
}

static void finish(uint8_t frame[8])
{
    uint16_t crc = fu_crc16(frame, 6);
    frame[6] = (uint8_t)crc;
    frame[7] = (uint8_t)(crc >> 8);
}

void fu_write_request(uint8_t frame[8], uint8_t percent)
{
    frame[0] = 1; frame[1] = 6;
    frame[2] = 0; frame[3] = 0; frame[4] = 0;
    frame[5] = percent > 100 ? 100 : percent;
    finish(frame);
}

void fu_read_request(uint8_t frame[8])
{
    frame[0] = 1; frame[1] = 4;
    frame[2] = 0; frame[3] = 0; frame[4] = 0; frame[5] = 3;
    finish(frame);
}

static int validate(const uint8_t *f, size_t len, uint8_t function, uint8_t *exception)
{
    uint16_t crc;
    if (exception) *exception = 0;
    if (!f || len < 5 || f[0] != 1) return FU_BAD_FRAME;
    crc = fu_crc16(f, len - 2);
    if (f[len-2] != (uint8_t)crc || f[len-1] != (uint8_t)(crc >> 8)) return FU_BAD_FRAME;
    if (f[1] == (uint8_t)(function | 0x80) && len == 5 && f[2]) {
        if (exception) *exception = f[2];
        return FU_EXCEPTION;
    }
    return f[1] == function ? FU_OK : FU_BAD_FRAME;
}

int fu_parse_write(const uint8_t *f, size_t len, uint8_t percent, uint8_t *exception)
{
    int result = validate(f, len, 6, exception);
    if (result != FU_OK) return result;
    if (percent > 100 || len != 8 || f[2] || f[3] || f[4] || f[5] != percent)
        return FU_BAD_FRAME;
    return FU_OK;
}

int fu_parse_read(const uint8_t *f, size_t len, uint16_t regs[3], uint8_t *exception)
{
    unsigned i;
    int result = validate(f, len, 4, exception);
    if (result != FU_OK) return result;
    if (!regs || len != 11 || f[2] != 6) return FU_BAD_FRAME;
    for (i = 0; i < 3; ++i) regs[i] = (uint16_t)((f[3+i*2] << 8) | f[4+i*2]);
    return FU_OK;
}
