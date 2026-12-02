#ifndef SEALSLOPE_TRIAL_H
#define SEALSLOPE_TRIAL_H

#include <stdbool.h>
#include <stdint.h>
#include "bmp180.h"

#define SEAL_SETTLING_MS 2000u
#define SEAL_HOLD_MS 8000u
#define SEAL_HOLD_MAX_SAMPLES 80u
#define SEAL_HOLD_MIN_SAMPLES 76u

typedef enum { SEAL_IDLE, SEAL_SETTLING, SEAL_HOLD } SealState;
typedef enum { SEAL_PASS = 1, SEAL_FAIL, SEAL_INVALID, SEAL_CANCELLED } SealVerdict;
typedef enum { SEAL_LIMIT, SEAL_TOO_FEW, SEAL_RESIDUAL, SEAL_TEMPERATURE, SEAL_SENSOR, SEAL_OPERATOR } SealReason;

typedef struct {
    uint32_t id;
    int32_t reference_pa;
    int32_t slope_pa_s;
    uint16_t residual_pa;
    uint16_t samples;
    int16_t temperature_dC;
    uint16_t limit_pa_s;
    uint8_t verdict;
    uint8_t reason;
} SealResult;

typedef struct {
    int32_t pressure_pa;
    uint16_t offset_ms;
} SealPoint;

typedef struct {
    SealState state;
    uint32_t started_ms;
    uint32_t hold_start_ms;
    uint32_t next_id;
    uint32_t result_ms;
    SealResult result;
    bool result_pending;
    bool sensor_ready;
    uint8_t good;
    uint8_t bad;
    int32_t reference[10];
    uint8_t reference_count;
    uint8_t reference_next;
    SealPoint hold[SEAL_HOLD_MAX_SAMPLES];
    int16_t low_temperature;
    int16_t high_temperature;
} SealTrial;

bool seal_trial_start(SealTrial *trial, uint32_t now, uint16_t limit);
bool seal_trial_cancel(SealTrial *trial, uint32_t now);
void seal_trial_sample(SealTrial *trial, uint32_t time, Bmp180Status status, const Bmp180Sample *sample);
void seal_trial_time(SealTrial *trial, uint32_t now);
const char *seal_verdict_name(uint8_t value);
const char *seal_reason_name(uint8_t value);

#endif
