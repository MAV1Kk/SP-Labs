#include "bmp180.h"

#define REG_CALIBRATION 0xaau
#define REG_ID 0xd0u
#define REG_CONTROL 0xf4u
#define REG_RESULT 0xf6u

static uint16_t u16_be(const uint8_t *bytes)
{
    return (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

static int32_t s16_be(const uint8_t *bytes)
{
    uint16_t value = u16_be(bytes);
    return value < 32768u ? value : (int32_t)value - 65536;
}

Bmp180Status bmp180_probe(Bmp180 *sensor)
{
    uint8_t id = 0;
    Bmp180Status status = sensor->bus.read(sensor->bus.context, BMP180_ADDRESS, REG_ID, &id, 1);
    if (status != BMP180_OK) return status;
    sensor->chip_id = id;
    if (id != BMP180_CHIP_ID) return BMP180_BAD_ID;

    uint8_t b[22];
    status = sensor->bus.read(sensor->bus.context, BMP180_ADDRESS, REG_CALIBRATION, b, sizeof(b));
    if (status != BMP180_OK) return status;
    Bmp180Calibration cal = {
        .ac1 = s16_be(b), .ac2 = s16_be(b+2), .ac3 = s16_be(b+4),
        .ac4 = u16_be(b+6), .ac5 = u16_be(b+8), .ac6 = u16_be(b+10),
        .b1 = s16_be(b+12), .b2 = s16_be(b+14), .mb = s16_be(b+16),
        .mc = s16_be(b+18), .md = s16_be(b+20)
    };
    if (cal.ac4 == 0u || cal.ac4 == UINT16_MAX || cal.ac5 == 0u || cal.ac5 == UINT16_MAX) {
        return BMP180_BAD_CALIBRATION;
    }
    sensor->calibration = cal;
    return BMP180_OK;
}

Bmp180Status bmp180_begin_temperature(const Bmp180 *sensor)
{
    return sensor->bus.write(sensor->bus.context, BMP180_ADDRESS, REG_CONTROL, 0x2eu);
}

Bmp180Status bmp180_read_temperature(const Bmp180 *sensor, uint16_t *uncompensated)
{
    uint8_t b[2];
    Bmp180Status status = sensor->bus.read(sensor->bus.context, BMP180_ADDRESS, REG_RESULT, b, sizeof(b));
    if (status == BMP180_OK) *uncompensated = u16_be(b);
    return status;
}

Bmp180Status bmp180_begin_pressure(const Bmp180 *sensor, uint8_t oss)
{
    if (oss > 3u) return BMP180_RANGE;
    return sensor->bus.write(sensor->bus.context, BMP180_ADDRESS, REG_CONTROL, (uint8_t)(0x34u | (oss << 6)));
}

Bmp180Status bmp180_read_pressure(const Bmp180 *sensor, uint8_t oss, uint32_t *uncompensated)
{
    if (oss > 3u) return BMP180_RANGE;
    uint8_t b[3];
    Bmp180Status status = sensor->bus.read(sensor->bus.context, BMP180_ADDRESS, REG_RESULT, b, sizeof(b));
    if (status == BMP180_OK) {
        *uncompensated = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) >> (8u - oss);
    }
    return status;
}

Bmp180Status bmp180_compensate(const Bmp180Calibration *cal, uint16_t raw_temp, uint32_t raw_pressure,
                               uint8_t oss, Bmp180Sample *sample)
{
    if (oss > 3u || raw_pressure >= (UINT32_C(1) << (16u + oss))) return BMP180_RANGE;
    /* Bosch BMP180 data sheet, Figure 4. Widen before multiplication and validate
       intermediate results for corrupted register data. */
    int32_t x1 = (int32_t)((((int64_t)raw_temp - cal->ac6) * cal->ac5) >> 15);
    int32_t denominator = x1 + cal->md;
    if (denominator == 0) return BMP180_BAD_CALIBRATION;
    int32_t x2 = (cal->mc * 2048) / denominator;
    int32_t b5 = x1 + x2;
    int32_t temperature = (b5 + 8) >> 4;
    if (temperature < -400 || temperature > 850) return BMP180_RANGE;

    int32_t b6 = b5 - 4000;
    int32_t square = (b6 * b6) >> 12;
    x1 = (int32_t)(((int64_t)cal->b2 * square) >> 11);
    x2 = (int32_t)(((int64_t)cal->ac2 * b6) >> 11);
    int32_t b3 = (int32_t)((((int64_t)cal->ac1 * 4 + x1 + x2) * (1u << oss) + 2) >> 2);
    x1 = (int32_t)(((int64_t)cal->ac3 * b6) >> 13);
    x2 = (int32_t)(((int64_t)cal->b1 * square) >> 16);
    int32_t x3 = (x1 + x2 + 2) >> 2;
    if (x3 <= -32768) return BMP180_BAD_CALIBRATION;
    uint32_t b4 = (uint32_t)(((uint64_t)cal->ac4 * (uint32_t)(x3 + 32768)) >> 15);
    if (b4 == 0) return BMP180_BAD_CALIBRATION;
    int64_t b7 = ((int64_t)raw_pressure - b3) * (50000u >> oss);
    if (b7 <= 0) return BMP180_RANGE;
    int64_t coarse = (b7 < INT64_C(0x80000000)) ? (2 * b7) / b4 : (b7 / b4) * 2;
    if (coarse > 125000 || coarse < 20000) return BMP180_RANGE;

    int32_t pressure = (int32_t)coarse;
    x1 = (pressure >> 8) * (pressure >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * pressure) >> 16;
    pressure += (x1 + x2 + 3791) >> 4;
    if (pressure < 30000 || pressure > 110000) return BMP180_RANGE;
    *sample = (Bmp180Sample){ .pressure_pa = pressure, .temperature_dC = temperature };
    return BMP180_OK;
}
