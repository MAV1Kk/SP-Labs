#ifndef SEALSLOPE_INPUTS_H
#define SEALSLOPE_INPUTS_H

#include <stdbool.h>
#include <stdint.h>

#define KEY_SETTLE_MS 30u
#define ADC_FULL_SCALE 4095u

typedef struct {
    uint32_t candidate_since;
    bool candidate;
    bool settled;
} KeyFilter;

typedef struct {
    uint16_t samples[3];
    uint8_t next;
    bool initialized;
} LimitFilter;

bool key_press_event(KeyFilter *filter, bool pressed, uint32_t now_ms);
uint16_t limit_push(LimitFilter *filter, uint16_t raw);
uint16_t limit_pa_s(uint16_t adc);

#endif
