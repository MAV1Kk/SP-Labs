#include "wokwi-api.h"
#include <stddef.h>

typedef struct {
    uint32_t at_us;
    float dial_v;
    bool pressed;
} Step;

static const Step steps[] = {
    {2000000, 2.5f, false},
    {4000000, 5.0f, false},
    {4801000, 5.0f, true},
    {4805000, 5.0f, false},
    {4809000, 5.0f, true},
    {4814000, 5.0f, false},
    {4818000, 5.0f, true},
    {5400000, 5.0f, false},
    {6000000, 2.5f, false},
    {7200000, 2.5f, true},
    {7400000, 2.5f, false},
};

static pin_t dial;
static pin_t key;
static timer_t timer;
static uint32_t step;

static void advance(void *data)
{
    (void)data;
    Step now = steps[step++];
    pin_dac_write(dial, now.dial_v);
    pin_mode(key, now.pressed ? OUTPUT_LOW : INPUT);
    if (step < sizeof(steps) / sizeof(steps[0])) {
        timer_start(timer, steps[step].at_us - now.at_us, false);
    }
}

void chip_init(void)
{
    dial = pin_init("DIAL", ANALOG);
    key = pin_init("TEST", INPUT);
    pin_dac_write(dial, 0.0f);
    const timer_config_t config = {.callback = advance, .user_data = NULL};
    timer = timer_init(&config);
    timer_start(timer, steps[0].at_us, false);
}
