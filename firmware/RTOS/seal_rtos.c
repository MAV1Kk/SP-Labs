#include "seal_rtos.h"

#include "main.h"
#include "board_io.h"
#include "FreeRTOS.h"
#include "task.h"

extern void xPortSysTickHandler(void);

static volatile bool kernel_active;
static volatile uint32_t elapsed_us;
static volatile uint16_t last_tick_counter;
static uint32_t tick_total_us;
static uint32_t tick_count;
static uint16_t tick_max_us;

bool seal_kernel_active(void)
{
    return kernel_active;
}

uint32_t seal_runtime_us(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t elapsed = elapsed_us + (uint16_t)(board_us16() - last_tick_counter);
    __set_PRIMASK(primask);
    return elapsed;
}

void seal_tick_irq(void)
{
    uint16_t now = board_us16();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    elapsed_us += (uint16_t)(now - last_tick_counter);
    last_tick_counter = now;
    __set_PRIMASK(primask);
    for (unsigned ms = 0; ms < 1000u / configTICK_RATE_HZ; ++ms) HAL_IncTick();
    xPortSysTickHandler();
    uint16_t duration = (uint16_t)(board_us16() - now);
    tick_total_us += duration;
    ++tick_count;
    if (duration > tick_max_us) tick_max_us = duration;
}

void vApplicationTickHook(void)
{
#ifdef SEAL_QP
    extern void seal_qp_tick(void);
    seal_qp_tick();
#endif
}

void seal_rtos_fatal(const char *message)
{
    __disable_irq();
    while (*message) {
        while (!(USART2->ISR & USART_ISR_TXE_TXFNF)) { }
        USART2->TDR = (unsigned char)*message++;
    }
    for (;;) { }
}

void seal_kernel_fault(unsigned reason)
{
    (void)reason;
    seal_rtos_fatal("FATAL kernel contract\r\n");
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    seal_rtos_fatal("FATAL stack overflow\r\n");
}

#if SEAL_HEAP_TEST
void vApplicationMallocFailedHook(void)
{
    seal_rtos_fatal("FATAL heap exhausted\r\n");
}
#endif

void vApplicationGetIdleTaskMemory(StaticTask_t **control, StackType_t **stack,
                                   configSTACK_DEPTH_TYPE *words)
{
    static StaticTask_t idle_control;
    static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
    *control = &idle_control;
    *stack = idle_stack;
    *words = configMINIMAL_STACK_SIZE;
}

void seal_trace_switch(unsigned priority)
{
    unsigned bits = priority > 1u ? priority - 1u : priority;
    GPIOA->BSRR = ((bits & 3u) << 9u) | (((~bits) & 3u) << (16u + 9u));
}

void seal_kernel_prepare(void)
{
    GPIO_InitTypeDef trace = {.Pin = GPIO_PIN_9 | GPIO_PIN_10, .Mode = GPIO_MODE_OUTPUT_PP};
    HAL_GPIO_Init(GPIOA, &trace);
    last_tick_counter = board_us16();
    kernel_active = true;
}

void seal_kernel_start(void)
{
    seal_kernel_prepare();
    vTaskStartScheduler();
    seal_rtos_fatal("FATAL scheduler returned\r\n");
}

void seal_task_report(SealLog log, bool stacks_only)
{
    static TaskStatus_t tasks[8];
    uint32_t window;
    UBaseType_t n = uxTaskGetSystemState(tasks, 8u, &window);
    for (UBaseType_t i = 0; i < n; ++i) {
        if (!stacks_only) {
            log("TASK name=%s cpu_us=%lu window_us=%lu prio=%u\r\n", tasks[i].pcTaskName,
                (unsigned long)tasks[i].ulRunTimeCounter, (unsigned long)window,
                (unsigned)tasks[i].uxCurrentPriority);
        }
        log("STACK task=%s free_min_words=%u\r\n", tasks[i].pcTaskName,
            (unsigned)tasks[i].usStackHighWaterMark);
    }
    log("STACK msp_used_bytes=%lu\r\n", (unsigned long)board_stack_peak());
    log("HEAP os_total=0 os_used=0\r\n");
    log("TICK n=%lu total_us=%lu max_us=%u hz=%u\r\n", (unsigned long)tick_count,
        (unsigned long)tick_total_us, (unsigned)tick_max_us, (unsigned)configTICK_RATE_HZ);
}
