#include "sensor_check.h"

#include <stdarg.h>
#include <stdio.h>
#include "board_io.h"
#include "inputs.h"
#include "pressure_cycle.h"

static void log_line(const char *format, ...)
{
    char line[128];
    va_list args;
    va_start(args, format);
    int size = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (size > 0 && (size_t)size < sizeof(line)) board_console_write(line, (uint16_t)size);
}

void sensor_check_run(void)
{
    const Bmp180Bus bus = board_pressure_bus();
    PressureCycle cycle = { .sensor.bus = bus };
    KeyFilter key = {0};
    LimitFilter dial = {0};
    uint16_t raw = 0;
    uint16_t filtered = 0;
    uint32_t adc_samples = 0;
    uint32_t key_events = 0;
    uint32_t pressure_samples = 0;
    uint32_t errors = 0;
    uint32_t base = board_ms();
    uint32_t next_key = base;
    uint32_t next_adc = base;
    uint32_t next_log = base + 1000;
    bool calibrated = board_adc_prepare();
    bool adc_ok = calibrated && board_adc_read(&raw);
    Bmp180Status probe = bmp180_probe(&cycle.sensor);
    cycle.online = probe == BMP180_OK;
    cycle.next_release = board_ms() + 100u;

    log_line("BOOT SealSlope Lab02\r\n");
    log_line("SELF bmp=%u id=%02x adc=%u raw=%u key=%u\r\n",
             (unsigned)probe, (unsigned)cycle.sensor.chip_id, (unsigned)adc_ok,
             (unsigned)raw, (unsigned)board_key_pressed());

    for (;;) {
        uint32_t now = board_ms();
        if (time_reached(now, next_key)) {
            next_key += 5u;
            if (key_press_event(&key, board_key_pressed(), now)) {
                board_toggle_led();
                log_line("KEY t=%lu event=%lu\r\n", (unsigned long)now, (unsigned long)++key_events);
            }
        }
        if (time_reached(now, next_adc)) {
            next_adc += 50u;
            adc_ok = board_adc_read(&raw);
            if (adc_ok) {
                filtered = limit_push(&dial, raw);
                ++adc_samples;
            }
        }
        PressureEvent event;
        if (pressure_cycle_update(&cycle, board_ms, &event)) {
            if (event.status == BMP180_OK) {
                ++pressure_samples;
                if (pressure_samples == 1u || pressure_samples % 10u == 0u) {
                    log_line("BMP t=%lu p=%ld temp=%ld ut=%u up=%lu\r\n",
                            (unsigned long)event.sample_time, (long)event.sample.pressure_pa,
                            (long)event.sample.temperature_dC, (unsigned)cycle.raw_temperature,
                            (unsigned long)cycle.raw_pressure);
                }
            } else {
                ++errors;
                if (errors <= 3u || errors % 10u == 0u) {
                    log_line("BMP_ERR t=%lu status=%u count=%lu\r\n", (unsigned long)event.sample_time,
                             (unsigned)event.status, (unsigned long)errors);
                }
            }
        }
        uint8_t command;
        if (board_console_receive(&command) && command == 'X') {
            uint8_t value = 0;
            Bmp180Status status = bus.read(bus.context, 0x76, 0xd0, &value, 1u);
            log_line("PROBE addr=76 status=%u\r\n", (unsigned)status);
        }
        if (time_reached(now, next_log)) {
            next_log += 1000u;
            log_line("LIVE t=%lu adc=%u median=%u limit=%u adc_n=%lu bmp_n=%lu key_n=%lu err=%lu\r\n",
                     (unsigned long)now, (unsigned)raw, (unsigned)filtered, (unsigned)limit_pa_s(filtered),
                     (unsigned long)adc_samples, (unsigned long)pressure_samples,
                     (unsigned long)key_events, (unsigned long)errors);
        }
    }
}
