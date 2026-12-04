#ifndef SEAL_QP_H
#define SEAL_QP_H

#include <stdbool.h>
#include <stdint.h>
#include "pressure_cycle.h"
#include "seal_rtos.h"
#include "trial.h"

typedef enum { PERF_KEY, PERF_ADC, PERF_BMP } DeviceTiming;

void seal_qp_run(void);
void seal_qp_tick(void);
void seal_qp_uart_irq(void);
void seal_qp_qstats(SealLog log);
void seal_controller_init(void);
void seal_controller_key(uint32_t candidate);
void seal_controller_dial(bool valid, uint16_t raw, uint16_t limit);
void seal_controller_sample(const PressureEvent *event);
SealState seal_controller_step(void);
void seal_controller_console(void);
void seal_controller_timing(DeviceTiming device, uint16_t start, uint32_t tick, uint32_t missed, bool released);

#endif
