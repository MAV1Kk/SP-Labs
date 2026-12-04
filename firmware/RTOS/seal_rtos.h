#ifndef SEAL_RTOS_H
#define SEAL_RTOS_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*SealLog)(const char *, ...);

bool seal_kernel_active(void);
void seal_tick_irq(void);
void seal_kernel_prepare(void);
void seal_kernel_start(void);
void seal_task_report(SealLog log, bool stacks_only);
void seal_rtos_fatal(const char *message);

#endif
