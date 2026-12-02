#include "trial.h"

#define MAX_RESIDUAL_PA 30u
#define MAX_TEMP_DRIFT_DC 5

static void finish(SealTrial *trial, uint32_t now, SealVerdict verdict, SealReason reason)
{
    trial->result.verdict = (uint8_t)verdict;
    trial->result.reason = (uint8_t)reason;
    trial->result_ms = now;
    trial->result_pending = true;
    trial->state = SEAL_IDLE;
}

bool seal_trial_start(SealTrial *trial, uint32_t now, uint16_t limit)
{
    if (trial->state != SEAL_IDLE || !trial->sensor_ready || trial->result_pending) return false;
    trial->state = SEAL_SETTLING;
    trial->started_ms = now;
    trial->reference_count = 0;
    trial->reference_next = 0;
    trial->result = (SealResult){.id = ++trial->next_id, .limit_pa_s = limit};
    return true;
}

bool seal_trial_cancel(SealTrial *trial, uint32_t now)
{
    if (trial->state == SEAL_IDLE) return false;
    finish(trial, now, SEAL_CANCELLED, SEAL_OPERATOR);
    return true;
}

void seal_trial_sample(SealTrial *trial, uint32_t time, Bmp180Status status, const Bmp180Sample *sample)
{
    if (status != BMP180_OK) {
        trial->good = 0;
        if (trial->bad < 3u) ++trial->bad;
        if (trial->bad >= 3u) {
            trial->sensor_ready = false;
            if (trial->state != SEAL_IDLE) finish(trial, time, SEAL_INVALID, SEAL_SENSOR);
        }
        return;
    }
    trial->bad = 0;
    if (trial->good < 3u) ++trial->good;
    if (trial->good >= 3u) trial->sensor_ready = true;

    if (trial->state == SEAL_SETTLING && time - trial->started_ms < SEAL_SETTLING_MS) {
        trial->reference[trial->reference_next] = sample->pressure_pa;
        trial->reference_next = (trial->reference_next + 1u) % 10u;
        if (trial->reference_count < 10u) ++trial->reference_count;
    } else if (trial->state == SEAL_HOLD && time - trial->hold_start_ms < SEAL_HOLD_MS &&
               trial->result.samples < SEAL_HOLD_MAX_SAMPLES) {
        uint16_t index = trial->result.samples++;
        trial->hold[index] = (SealPoint){sample->pressure_pa, (uint16_t)(time - trial->hold_start_ms)};
        int16_t temp = (int16_t)sample->temperature_dC;
        if (index == 0 || temp < trial->low_temperature) trial->low_temperature = temp;
        if (index == 0 || temp > trial->high_temperature) trial->high_temperature = temp;
        trial->result.temperature_dC = temp;
    }
}

static int64_t divide_nearest(int64_t value, int64_t divisor)
{
    if (value < 0) return (value - divisor / 2) / divisor;
    return (value + divisor / 2) / divisor;
}

static uint16_t residual_rms(uint64_t squared, uint16_t count)
{
    uint32_t lo = 0u, hi = UINT16_MAX;
    while (lo < hi) {
        uint32_t mid = (lo + hi + 1u) / 2u;
        if ((uint64_t)mid * mid * count <= squared) lo = mid;
        else hi = mid - 1u;
    }
    return (uint16_t)lo;
}

static void evaluate(SealTrial *trial, uint32_t now)
{
    const uint16_t count = trial->result.samples;
    if (count < SEAL_HOLD_MIN_SAMPLES) {
        finish(trial, now, SEAL_INVALID, SEAL_TOO_FEW);
        return;
    }
    int64_t sum_x = 0, sum_y = 0, sum_x2 = 0, sum_xy = 0;
    for (uint16_t i = 0; i < count; ++i) {
        int32_t x = trial->hold[i].offset_ms;
        int32_t y = trial->hold[i].pressure_pa - trial->result.reference_pa;
        sum_x += x;
        sum_y += y;
        sum_x2 += (int64_t)x * x;
        sum_xy += (int64_t)x * y;
    }
    int64_t sxx = (int64_t)count * sum_x2 - sum_x * sum_x;
    if (sxx <= 0) {
        finish(trial, now, SEAL_INVALID, SEAL_TOO_FEW);
        return;
    }
    int64_t sxy = (int64_t)count * sum_xy - sum_x * sum_y;
    int64_t rate = sxy * 1000;
    uint64_t squared = 0;
    for (uint16_t i = 0; i < count; ++i) {
        int64_t x = trial->hold[i].offset_ms;
        int64_t y = trial->hold[i].pressure_pa - trial->result.reference_pa;
        int64_t predicted = divide_nearest(sum_y * sxx + sxy * ((int64_t)count * x - sum_x), (int64_t)count * sxx);
        int64_t error = y - predicted;
        squared += (uint64_t)(error * error);
    }
    trial->result.slope_pa_s = (int32_t)divide_nearest(rate, sxx);
    trial->result.residual_pa = residual_rms(squared, count);
    if (trial->high_temperature - trial->low_temperature > MAX_TEMP_DRIFT_DC) {
        finish(trial, now, SEAL_INVALID, SEAL_TEMPERATURE);
    } else if (squared > (uint64_t)count * MAX_RESIDUAL_PA * MAX_RESIDUAL_PA) {
        finish(trial, now, SEAL_INVALID, SEAL_RESIDUAL);
    } else {
        bool above_limit = rate < -(int64_t)trial->result.limit_pa_s * sxx;
        finish(trial, now, above_limit ? SEAL_FAIL : SEAL_PASS, SEAL_LIMIT);
    }
}

void seal_trial_time(SealTrial *trial, uint32_t now)
{
    if (trial->state == SEAL_SETTLING && now - trial->started_ms >= SEAL_SETTLING_MS) {
        if (trial->reference_count < 10u) {
            finish(trial, now, SEAL_INVALID, SEAL_TOO_FEW);
        } else {
            int32_t sum = 0;
            for (unsigned i = 0; i < 10u; ++i) sum += trial->reference[i];
            trial->result.reference_pa = (sum + 5) / 10;
            trial->hold_start_ms = trial->started_ms + SEAL_SETTLING_MS;
            trial->state = SEAL_HOLD;
        }
    } else if (trial->state == SEAL_HOLD && now - trial->hold_start_ms >= SEAL_HOLD_MS) {
        evaluate(trial, now);
    }
}

const char *seal_verdict_name(uint8_t value)
{
    switch (value) {
    case SEAL_PASS: return "PASS";
    case SEAL_FAIL: return "FAIL";
    case SEAL_INVALID: return "INVALID";
    case SEAL_CANCELLED: return "CANCELLED";
    default: return "UNKNOWN";
    }
}

const char *seal_reason_name(uint8_t value)
{
    switch (value) {
    case SEAL_LIMIT: return "limit";
    case SEAL_TOO_FEW: return "samples";
    case SEAL_RESIDUAL: return "residual";
    case SEAL_TEMPERATURE: return "temperature";
    case SEAL_SENSOR: return "sensor";
    case SEAL_OPERATOR: return "operator";
    default: return "unknown";
    }
}
