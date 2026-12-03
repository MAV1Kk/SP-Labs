#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>

#ifndef SEAL_TICK_HZ
#define SEAL_TICK_HZ 1000
#endif
#ifndef SEAL_HEAP_TEST
#define SEAL_HEAP_TEST 0
#endif
#ifndef SEAL_STACK_CHECK
#define SEAL_STACK_CHECK 2
#endif

void seal_kernel_fault(unsigned reason);
uint32_t seal_runtime_us(void);
void seal_trace_switch(unsigned priority);

#define configCPU_CLOCK_HZ                     48000000UL
#define configTICK_RATE_HZ                     SEAL_TICK_HZ
#define configTICK_TYPE_WIDTH_IN_BITS          TICK_TYPE_WIDTH_32_BITS
#define configUSE_PREEMPTION                   1
#define configUSE_TIME_SLICING                 0
#define configUSE_IDLE_HOOK                    0
#define configUSE_TICK_HOOK                    1
#define configMAX_PRIORITIES                   6
#define configMINIMAL_STACK_SIZE               96
#define configMAX_TASK_NAME_LEN                10
#define configUSE_TASK_NOTIFICATIONS           1
#define configUSE_MUTEXES                      1
#define configSUPPORT_STATIC_ALLOCATION        1
#define configSUPPORT_DYNAMIC_ALLOCATION       SEAL_HEAP_TEST
#define configTOTAL_HEAP_SIZE                  256
#define configUSE_MALLOC_FAILED_HOOK           SEAL_HEAP_TEST
#define configCHECK_FOR_STACK_OVERFLOW         SEAL_STACK_CHECK
#define configGENERATE_RUN_TIME_STATS          1
#define configUSE_TRACE_FACILITY               1
#define configUSE_STATS_FORMATTING_FUNCTIONS  0
#define configENABLE_MPU                       0
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configASSERT(condition) do { if (!(condition)) seal_kernel_fault(1); } while (0)
#define traceTASK_SWITCHED_IN()                seal_trace_switch((unsigned)pxCurrentTCB->uxPriority)
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() ((void)0)
#define portGET_RUN_TIME_COUNTER_VALUE()       seal_runtime_us()
#define INCLUDE_xTaskDelayUntil                1
#define INCLUDE_vTaskDelay                     1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetSchedulerState         1

#endif
