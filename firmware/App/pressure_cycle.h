#ifndef SEALSLOPE_PRESSURE_CYCLE_H
#define SEALSLOPE_PRESSURE_CYCLE_H

#include <stdbool.h>
#include <stdint.h>
#include "bmp180.h"

typedef enum { PRESSURE_IDLE, PRESSURE_TEMP_WAIT, PRESSURE_VALUE_WAIT } PressurePhase;

typedef struct {
    Bmp180 sensor;
    uint32_t next_release;
    uint32_t ready_at;
    uint32_t sample_time;
    uint32_t raw_pressure;
    uint16_t raw_temperature;
    bool online;
    PressurePhase phase;
} PressureCycle;

typedef struct {
    Bmp180Sample sample;
    Bmp180Status status;
    uint32_t sample_time;
} PressureEvent;

bool pressure_cycle_update(PressureCycle *cycle, uint32_t (*now_ms)(void), PressureEvent *event);
bool time_reached(uint32_t time, uint32_t deadline);

#endif
