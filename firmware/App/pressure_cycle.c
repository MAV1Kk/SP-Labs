#include "pressure_cycle.h"

#define PRESSURE_PERIOD_MS 100u
#define TEMP_WAIT_MS 6u
#define PRESSURE_WAIT_MS 9u

bool time_reached(uint32_t time, uint32_t deadline)
{
    return time - deadline < UINT32_C(0x80000000);
}

bool pressure_cycle_update(PressureCycle *cycle, uint32_t (*now_ms)(void), PressureEvent *event)
{
    uint32_t now = now_ms();
    Bmp180Status status;
    if (cycle->phase == PRESSURE_IDLE) {
        if (!time_reached(now, cycle->next_release)) return false;
        cycle->sample_time = cycle->next_release;
        do {
            cycle->next_release += PRESSURE_PERIOD_MS;
        } while (time_reached(now, cycle->next_release));
        status = cycle->online ? BMP180_OK : bmp180_probe(&cycle->sensor);
        if (status == BMP180_OK) status = bmp180_begin_temperature(&cycle->sensor);
        if (status == BMP180_OK) {
            cycle->online = true;
            cycle->phase = PRESSURE_TEMP_WAIT;
            cycle->ready_at = now_ms() + TEMP_WAIT_MS;
            return false;
        }
    } else {
        if (!time_reached(now, cycle->ready_at)) return false;
        if (cycle->phase == PRESSURE_TEMP_WAIT) {
            status = bmp180_read_temperature(&cycle->sensor, &cycle->raw_temperature);
            if (status == BMP180_OK) status = bmp180_begin_pressure(&cycle->sensor, BMP180_PRESSURE_OSS);
            if (status == BMP180_OK) {
                cycle->phase = PRESSURE_VALUE_WAIT;
                cycle->ready_at = now_ms() + PRESSURE_WAIT_MS;
                return false;
            }
        } else {
            status = bmp180_read_pressure(&cycle->sensor, BMP180_PRESSURE_OSS, &cycle->raw_pressure);
            if (status == BMP180_OK) {
                status = bmp180_compensate(&cycle->sensor.calibration, cycle->raw_temperature,
                    cycle->raw_pressure, BMP180_PRESSURE_OSS, &event->sample);
            }
        }
    }
    cycle->online = status == BMP180_OK;
    cycle->phase = PRESSURE_IDLE;
    event->status = status;
    event->sample_time = cycle->sample_time;
    return true;
}
