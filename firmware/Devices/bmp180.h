#ifndef SEALSLOPE_BMP180_H
#define SEALSLOPE_BMP180_H

#include <stdint.h>

#define BMP180_ADDRESS 0x77u
#define BMP180_CHIP_ID 0x55u
#define BMP180_PRESSURE_OSS 1u

typedef enum {
    BMP180_OK, BMP180_NACK, BMP180_TIMEOUT, BMP180_IO,
    BMP180_BAD_ID, BMP180_BAD_CALIBRATION, BMP180_RANGE
} Bmp180Status;

typedef struct {
    void *context;
    Bmp180Status (*read)(void *context, uint8_t address, uint8_t reg, uint8_t *bytes, uint16_t count);
    Bmp180Status (*write)(void *context, uint8_t address, uint8_t reg, uint8_t value);
} Bmp180Bus;

typedef struct {
    int32_t ac1, ac2, ac3;
    uint32_t ac4, ac5, ac6;
    int32_t b1, b2, mb, mc, md;
} Bmp180Calibration;

typedef struct {
    Bmp180Bus bus;
    Bmp180Calibration calibration;
    uint8_t chip_id;
} Bmp180;

typedef struct {
    int32_t pressure_pa;
    int32_t temperature_dC;
} Bmp180Sample;

Bmp180Status bmp180_probe(Bmp180 *sensor);
Bmp180Status bmp180_begin_temperature(const Bmp180 *sensor);
Bmp180Status bmp180_read_temperature(const Bmp180 *sensor, uint16_t *uncompensated);
Bmp180Status bmp180_begin_pressure(const Bmp180 *sensor, uint8_t oss);
Bmp180Status bmp180_read_pressure(const Bmp180 *sensor, uint8_t oss, uint32_t *uncompensated);
Bmp180Status bmp180_compensate(const Bmp180Calibration *cal, uint16_t raw_temp, uint32_t raw_pressure,
                               uint8_t oss, Bmp180Sample *sample);

#endif
