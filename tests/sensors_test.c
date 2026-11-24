#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bmp180.h"
#include "inputs.h"
#include "pressure_cycle.h"

static const Bmp180Calibration example_cal = {
    408, -72, -14383, 32741, 32757, 23153, 6190, 4, -32768, -8711, 2868
};

typedef struct {
    uint8_t id;
    uint8_t command;
    uint16_t reads;
    uint16_t writes;
    Bmp180Status error;
} FakeBus;

static uint32_t tick_ms;

static uint32_t fake_clock(void) { return tick_ms; }

static void put_word(uint8_t *b, int32_t value)
{
    uint16_t word = (uint16_t)value;
    b[0] = (uint8_t)(word >> 8);
    b[1] = (uint8_t)word;
}

static Bmp180Status fake_read(void *context, uint8_t address, uint8_t reg, uint8_t *b, uint16_t size)
{
    FakeBus *f = context;
    ++f->reads;
    assert(address == BMP180_ADDRESS);
    if (f->error != BMP180_OK) return f->error;
    if (reg == 0xd0) {
        assert(size == 1);
        b[0] = f->id;
    } else if (reg == 0xaa) {
        assert(size == 22);
        const int32_t words[] = { example_cal.ac1, example_cal.ac2, example_cal.ac3,
            (int32_t)example_cal.ac4, (int32_t)example_cal.ac5, (int32_t)example_cal.ac6,
            example_cal.b1, example_cal.b2, example_cal.mb, example_cal.mc, example_cal.md };
        for (unsigned i = 0; i < sizeof(words) / sizeof(words[0]); ++i) put_word(b + 2u*i, words[i]);
    } else if (reg == 0xf6 && f->command == 0x2e) {
        assert(size == 2);
        put_word(b, 27898);
    } else {
        assert(reg == 0xf6 && size == 3 && (f->command == 0x34 || f->command == 0x74));
        put_word(b, 23843);
        b[2] = 0;
    }
    return BMP180_OK;
}

static Bmp180Status fake_write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    FakeBus *f = context;
    ++f->writes;
    assert(address == BMP180_ADDRESS && reg == 0xf4);
    if (f->error != BMP180_OK) return f->error;
    f->command = value;
    return BMP180_OK;
}

static Bmp180 make_sensor(FakeBus *fake)
{
    return (Bmp180){.bus = {.context = fake, .read = fake_read, .write = fake_write}};
}

static void test_compensation(void)
{
    Bmp180Sample sample;
    assert(bmp180_compensate(&example_cal, 27898, 23843, 0, &sample) == BMP180_OK);
    assert(sample.temperature_dC == 150 && sample.pressure_pa == 69964);
    assert(bmp180_compensate(&example_cal, 27898, 47686, 1, &sample) == BMP180_OK);
    assert(sample.temperature_dC == 150 && sample.pressure_pa == 69962);
    assert(bmp180_compensate(&example_cal, 27898, 23843, 4, &sample) == BMP180_RANGE);
    assert(bmp180_compensate(&example_cal, 0, 23843, 1, &sample) == BMP180_RANGE);
    Bmp180Calibration invalid = example_cal;
    invalid.ac4 = 0;
    assert(bmp180_compensate(&invalid, 27898, 23843, 0, &sample) == BMP180_BAD_CALIBRATION);
    invalid.md = 0;
    assert(bmp180_compensate(&invalid, (uint16_t)invalid.ac6, 23843, 0, &sample) == BMP180_BAD_CALIBRATION);
}

static void test_captured_bmp180_vectors(void)
{
    /* Sigrok: AA → 01 98 FF B8 C7 D1 7F E5 7F F5 5A 71 18 2E 00 04
       80 00 DD F9 0B 34. This model uses the Bosch example coefficients. */
    Bmp180Sample sample;
    assert(bmp180_compensate(&example_cal, 0x70e3u, 0x873780u >> 7, 1, &sample) == BMP180_OK);
    assert(sample.pressure_pa == 103999 && sample.temperature_dC == 230);
    assert(bmp180_compensate(&example_cal, 0x6cf4u, 0x81c780u >> 7, 1, &sample) == BMP180_OK);
    assert(sample.pressure_pa == 97998 && sample.temperature_dC == 150);
}

static void test_bus_sequence(void)
{
    FakeBus fake = {.id = BMP180_CHIP_ID};
    Bmp180 sensor = make_sensor(&fake);
    uint16_t ut;
    uint32_t up;
    assert(bmp180_probe(&sensor) == BMP180_OK && fake.reads == 2);
    assert(sensor.calibration.ac2 == -72 && sensor.calibration.ac4 == 32741);
    assert(bmp180_begin_temperature(&sensor) == BMP180_OK && fake.command == 0x2e);
    assert(bmp180_read_temperature(&sensor, &ut) == BMP180_OK && ut == 27898);
    assert(bmp180_begin_pressure(&sensor, 0) == BMP180_OK && fake.command == 0x34);
    assert(bmp180_read_pressure(&sensor, 0, &up) == BMP180_OK && up == 23843);
    assert(bmp180_begin_pressure(&sensor, 3) == BMP180_OK && fake.command == 0xf4);
    assert(bmp180_begin_pressure(&sensor, 4) == BMP180_RANGE);
    assert(bmp180_read_pressure(&sensor, 4, &up) == BMP180_RANGE);
    fake.id = 0x54;
    assert(bmp180_probe(&sensor) == BMP180_BAD_ID);
    fake.error = BMP180_NACK;
    assert(bmp180_probe(&sensor) == BMP180_NACK);
    fake.error = BMP180_TIMEOUT;
    assert(bmp180_read_temperature(&sensor, &ut) == BMP180_TIMEOUT);
    assert(bmp180_read_pressure(&sensor, 0, &up) == BMP180_TIMEOUT);
    assert(bmp180_begin_temperature(&sensor) == BMP180_TIMEOUT);
}

static void test_cycle(void)
{
    FakeBus fake = {.id = BMP180_CHIP_ID};
    PressureCycle cycle = {.sensor = make_sensor(&fake), .next_release = 100};
    PressureEvent event;
    tick_ms = 99;
    assert(!pressure_cycle_update(&cycle, fake_clock, &event));
    tick_ms = 100;
    assert(!pressure_cycle_update(&cycle, fake_clock, &event) && fake.command == 0x2e);
    tick_ms = 105;
    assert(!pressure_cycle_update(&cycle, fake_clock, &event) && fake.command == 0x2e);
    tick_ms = 106;
    assert(!pressure_cycle_update(&cycle, fake_clock, &event) && fake.command == 0x74);
    tick_ms = 115;
    assert(pressure_cycle_update(&cycle, fake_clock, &event) && event.status == BMP180_OK);
    assert(event.sample_time == 100 && event.sample.pressure_pa == 69962);
    tick_ms = 200;
    fake.error = BMP180_NACK;
    assert(pressure_cycle_update(&cycle, fake_clock, &event) && event.status == BMP180_NACK);
    fake.error = BMP180_OK;
    tick_ms = 300;
    assert(!pressure_cycle_update(&cycle, fake_clock, &event) && cycle.online);
    assert(time_reached(3, UINT32_MAX - 2) && !time_reached(UINT32_MAX - 2, 3));
}

static void test_controls(void)
{
    KeyFilter key = {0};
    assert(!key_press_event(&key, true, 1));
    assert(!key_press_event(&key, false, 5));
    assert(!key_press_event(&key, true, 10));
    assert(!key_press_event(&key, true, 39));
    assert(key_press_event(&key, true, 40));
    assert(!key_press_event(&key, true, 70));
    assert(!key_press_event(&key, false, 80));
    assert(!key_press_event(&key, false, 111));
    assert(!key_press_event(&key, true, 125));
    assert(key_press_event(&key, true, 155));

    LimitFilter dial = {0};
    assert(limit_push(&dial, 2048) == 2048);
    assert(limit_push(&dial, 0) == 2048);
    assert(limit_push(&dial, 4095) == 2048);
    assert(limit_push(&dial, 4095) == 4095);
    assert(limit_pa_s(0) == 20 && limit_pa_s(2048) == 110 && limit_pa_s(4095) == 200);
    assert(limit_pa_s(UINT16_MAX) == 200);
}

int main(void)
{
    test_compensation();
    test_captured_bmp180_vectors();
    test_bus_sequence();
    test_cycle();
    test_controls();
    puts("PASS compensation, register sequence, I2C errors, sampling and controls");
    return 0;
}
