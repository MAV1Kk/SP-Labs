#include "inputs.h"

bool key_press_event(KeyFilter *filter, bool pressed, uint32_t now_ms)
{
    if (pressed != filter->candidate) {
        filter->candidate = pressed;
        filter->candidate_since = now_ms;
    }
    if (filter->settled != pressed && now_ms - filter->candidate_since >= KEY_SETTLE_MS) {
        filter->settled = pressed;
        return pressed;
    }
    return false;
}

static void order(uint16_t *a, uint16_t *b)
{
    if (*a > *b) {
        uint16_t tmp = *a;
        *a = *b;
        *b = tmp;
    }
}

uint16_t limit_push(LimitFilter *filter, uint16_t raw)
{
    if (!filter->initialized) {
        filter->samples[0] = raw;
        filter->samples[1] = raw;
        filter->samples[2] = raw;
        filter->initialized = true;
    }
    filter->samples[filter->next] = raw;
    filter->next = (filter->next + 1u) % 3u;
    uint16_t a = filter->samples[0];
    uint16_t b = filter->samples[1];
    uint16_t c = filter->samples[2];
    order(&a, &b);
    order(&b, &c);
    order(&a, &b);
    return b;
}

uint16_t limit_pa_s(uint16_t adc)
{
    if (adc > ADC_FULL_SCALE) adc = ADC_FULL_SCALE;
    return (uint16_t)(20u + ((uint32_t)adc * 180u + ADC_FULL_SCALE / 2u) / ADC_FULL_SCALE);
}
