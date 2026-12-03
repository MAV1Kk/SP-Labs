#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "board_io.h"
#include "seal_rtos.h"

#include <stdio.h>
#include <string.h>

#ifndef SEAL_EXPERIMENT
#define SEAL_EXPERIMENT 0
#endif

#define ROUNDS 32u
#define MS(n) pdMS_TO_TICKS(n)

static StaticTask_t control[4];
static StackType_t task_stack[4][192];
static TaskHandle_t receiver, middle, low, coordinator;
static StaticSemaphore_t mutex_buffer, semaphore_buffer;
static SemaphoreHandle_t locks[2];
static volatile unsigned selected;
static volatile uint32_t wait_us, context_us, unblocked_at;
static volatile uint32_t polls, starvation;
static volatile uint32_t irq_at;
static volatile bool irq_enabled;
static volatile uint8_t stack_sink;

static void print_metric(const char *label, unsigned trial, uint32_t start, uint32_t end)
{
    char line[95];
    int n = snprintf(line, sizeof(line), "BENCH kind=%s i=%u start=%lu end=%lu us=%lu\r\n",
                     label, trial, (unsigned long)start, (unsigned long)end, (unsigned long)(end - start));
    if (n > 0 && n < (int)sizeof(line)) board_console_write(line, (uint16_t)n);
}

static void spin_us(uint32_t duration)
{
    uint32_t start = seal_runtime_us();
    while (seal_runtime_us() - start < duration) { }
}

void seal_experiment_uart_irq(void)
{
    if (!irq_enabled) return;
    BaseType_t wake = pdFALSE;
    irq_at = seal_runtime_us();
    vTaskNotifyGiveFromISR(receiver, &wake);
    portYIELD_FROM_ISR(wake);
}

static void measure_high(void *argument)
{
    (void)argument;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t now = seal_runtime_us();
        if (irq_enabled) {
            context_us = now - irq_at;
            unblocked_at = now;
        } else if (selected < 2u) {
            configASSERT(xSemaphoreTake(locks[selected], portMAX_DELAY) == pdTRUE);
            wait_us = seal_runtime_us() - now;
            configASSERT(xSemaphoreGive(locks[selected]) == pdTRUE);
        } else {
            context_us = now - unblocked_at;
        }
        xTaskNotifyGive(coordinator);
    }
}

static void interference(void *argument)
{
    (void)argument;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        spin_us(15u * 1000u);
    }
}

static void lock_owner(void *argument)
{
    (void)argument;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        SemaphoreHandle_t lock = locks[selected];
        configASSERT(xSemaphoreTake(lock, portMAX_DELAY) == pdTRUE);
        xTaskNotifyGive(coordinator);
        spin_us(5000u);
        configASSERT(xSemaphoreGive(lock) == pdTRUE);
    }
}

static void count_low(void *argument)
{
    (void)argument;
    for (;;) {
        ++polls;
        vTaskDelay(1u);
    }
}

__attribute__((noinline)) static void consume_stack(unsigned depth)
{
    volatile uint8_t area[32];
    for (unsigned i = 0; i < sizeof(area); ++i) area[i] = (uint8_t)(i + depth);
    if (depth) consume_stack(depth - 1u);
    stack_sink ^= area[depth % sizeof(area)];
}

static void stack_trial(void *argument)
{
    (void)argument;
    consume_stack(14u);
    print_metric("stack-returned", 0u, 0u, (uint32_t)uxTaskGetStackHighWaterMark(NULL));
    for (;;) vTaskDelay(1u);
}

static void regular_bench(void *argument)
{
    (void)argument;
    (void)board_console_write("BENCH_READY\r\n", 13u);
    for (unsigned mode = 0; mode < 2u; ++mode) {
        selected = mode;
        for (unsigned i = 0; i < ROUNDS; ++i) {
            xTaskNotifyGive(low);
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            xTaskNotifyGive(receiver);
            xTaskNotifyGive(middle);
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            print_metric(mode ? "semaphore" : "mutex", i, 0u, wait_us);
            vTaskDelay(MS(30u));
        }
    }
    selected = 2u;
    for (unsigned i = 0; i < ROUNDS; ++i) {
        unblocked_at = seal_runtime_us();
        xTaskNotifyGive(receiver);
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        print_metric("notify", i, 0u, context_us);
        vTaskDelay(MS(10u));
    }

    StaticQueue_t queue;
    uint32_t storage[8];
    QueueHandle_t fifo = xQueueCreateStatic(8u, sizeof(uint32_t), (uint8_t *)storage, &queue);
    unsigned drops = 0;
    for (uint32_t i = 0; i < 50u; ++i) if (xQueueSend(fifo, &i, 0u) != pdPASS) ++drops;
    print_metric("queue-drop", 50u, 0u, drops);

    irq_enabled = true;
    for (unsigned i = 0; i < ROUNDS; ++i) {
        if (ulTaskNotifyTake(pdTRUE, MS(2500u)) == 0u) break;
        uint8_t discard;
        while (board_console_receive(&discard)) { }
        print_metric("isr", i, unblocked_at - context_us, unblocked_at);
    }
    irq_enabled = false;
    board_console_write("BENCH_DONE\r\n", 12u);
    for (;;) vTaskDelay(MS(1000u));
}

static void starvation_bench(void *argument)
{
    (void)argument;
    vTaskDelay(MS(30u));
    uint32_t before = polls;
    spin_us(200u * 1000u);
    starvation = polls - before;
    print_metric("starve-low-releases", 0u, 0u, starvation);
    vTaskDelay(MS(200u));
    print_metric("recovery-low-releases", 0u, before, polls);
    board_console_write("BENCH_DONE\r\n", 12u);
    for (;;) vTaskDelay(MS(1000u));
}

static void heap_bench(void *argument)
{
    (void)argument;
    (void)pvPortMalloc(512u);
    seal_rtos_fatal("FATAL heap hook did not run\r\n");
}

static TaskHandle_t create_task(unsigned slot, TaskFunction_t entry, const char *name, unsigned priority)
{
    TaskHandle_t task = xTaskCreateStatic(entry, name, 192u, NULL, priority, task_stack[slot], &control[slot]);
    configASSERT(task);
    return task;
}

void seal_experiment_run(void)
{
    (void)board_pressure_bus();
    board_console_prepare();
    const char banner[] = "BOOT SealSlope OS experiment\r\n";
    board_console_write(banner, sizeof(banner) - 1u);
    if (SEAL_EXPERIMENT == 1) {
        locks[0] = xSemaphoreCreateMutexStatic(&mutex_buffer);
        locks[1] = xSemaphoreCreateBinaryStatic(&semaphore_buffer);
        configASSERT(xSemaphoreGive(locks[1]) == pdTRUE);
        receiver = create_task(0, measure_high, "High", 5u);
        static StackType_t benchmark_stack[352];
        coordinator = xTaskCreateStatic(regular_bench, "Bench", 352u, NULL, 4u,
                                          benchmark_stack, &control[1]);
        configASSERT(coordinator);
        middle = create_task(2, interference, "Middle", 3u);
        low = create_task(3, lock_owner, "Low", 2u);
    } else if (SEAL_EXPERIMENT == 2) {
        static StackType_t protected_test_region[256];
        TaskHandle_t short_task = xTaskCreateStatic(stack_trial, "Short", 80u, NULL, 2u,
                                                      &protected_test_region[176], &control[0]);
        configASSERT(short_task);
    } else if (SEAL_EXPERIMENT == 3) {
        (void)create_task(0, starvation_bench, "Busy", 4u);
        (void)create_task(1, count_low, "Low", 2u);
    } else {
        (void)create_task(0, heap_bench, "Heap", 2u);
    }
    seal_kernel_start();
}
