#include "seal_loop.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "board_io.h"
#include "inputs.h"
#include "journal.h"
#include "journal_flash.h"
#include "pressure_cycle.h"
#include "trial.h"

#ifdef SEAL_RTOS
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "seal_rtos.h"
#ifdef SEAL_QP
#include "seal_qp.h"
#endif
#endif

#ifndef BUILD_ID
#define BUILD_ID "local"
#endif

typedef struct {
    uint64_t sum;
    uint32_t count;
    uint16_t min;
    uint16_t max;
} Timing;

typedef enum { T_KEY, T_ADC, T_BMP, T_TRIAL, T_JOURNAL, T_UART, T_LOOP, T_COUNT } Task;

typedef struct {
    SealTrial trial;
    SealJournal journal;
#ifndef SEAL_QP
    PressureCycle pressure;
    KeyFilter key;
    LimitFilter dial;
#endif
    Timing timing[T_COUNT];
    Timing key_period, adc_period, bmp_period;
    uint32_t busy_window;
    uint32_t next_key, next_adc, next_live, next_export;
    uint32_t previous_key, previous_adc, previous_bmp;
    uint32_t key_count, adc_count, bmp_count, bmp_errors, commits, flash_errors;
    uint32_t missed_key, missed_adc, missed_bmp;
    uint16_t raw_adc, limit;
    Bmp180Sample last_sample;
    SealResult export_entries[JOURNAL_KEEP];
    uint8_t export_count;
    uint8_t export_index;
    uint8_t command_length;
    uint16_t page_offset;
    char command[24];
    bool command_overflow, export_active, adc_valid, led;
    bool pages_active;
} SealLoop;

static SealLoop loop;

#if defined(SEAL_RTOS) && !defined(SEAL_QP)
typedef enum { INPUT_DIAL, INPUT_KEY } InputKind;
typedef struct {
    uint32_t time;
    uint32_t candidate;
    uint16_t raw;
    uint16_t limit;
    InputKind kind;
    bool valid;
} InputEvent;

static QueueHandle_t inputs, pressure_results;
static StaticQueue_t inputs_control, pressure_control;
static uint8_t input_storage[8 * sizeof(InputEvent)];
static uint8_t pressure_storage[4 * sizeof(PressureEvent)];
static uint32_t input_dropped, sample_dropped;
static UBaseType_t input_peak, pressure_peak;

static void note_queue_peak(QueueHandle_t queue, UBaseType_t *peak)
{
    UBaseType_t count = uxQueueMessagesWaiting(queue);
    if (count > *peak) *peak = count;
}
#endif

#ifdef SEAL_RTOS
static char *append_decimal(char *write, char *end, unsigned long value)
{
    char reversed[10];
    unsigned count = 0;
    do {
        reversed[count++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    while (count && write != end) *write++ = reversed[--count];
    return write;
}

static unsigned format_line(char *line, unsigned capacity, const char *format, va_list args)
{
    char *write = line;
    char *end = line + capacity;
    while (*format && write != end) {
        if (*format != '%') {
            *write++ = *format++;
            continue;
        }
        ++format;
        bool is_long = *format == 'l';
        if (is_long) ++format;
        switch (*format++) {
        case 's': {
            const char *value = va_arg(args, const char *);
            while (*value && write != end) *write++ = *value++;
            break;
        }
        case 'u':
            write = append_decimal(write, end, is_long ? va_arg(args, unsigned long) : va_arg(args, unsigned));
            break;
        case 'd': {
            long value = is_long ? va_arg(args, long) : va_arg(args, int);
            unsigned long magnitude = (unsigned long)value;
            if (value < 0) {
                *write++ = '-';
                magnitude = 0ul - magnitude;
            }
            write = append_decimal(write, end, magnitude);
            break;
        }
        default:
            return 0;
        }
    }
    return write == end ? 0u : (unsigned)(write - line);
}
#endif

static void log_line(const char *format, ...)
{
    char line[144];
    va_list args;
    va_start(args, format);
#ifdef SEAL_RTOS
    int size = (int)format_line(line, sizeof(line), format, args);
#else
    int size = vsnprintf(line, sizeof(line), format, args);
#endif
    va_end(args);
    if (size > 0 && (size_t)size < sizeof(line)) board_console_write(line, (uint16_t)size);
}

static void add_timing(Timing *t, uint16_t elapsed)
{
    if (t->count == 0 || elapsed < t->min) t->min = elapsed;
    if (elapsed > t->max) t->max = elapsed;
    t->sum += elapsed;
    ++t->count;
}

static void service_time(Task task, uint16_t start)
{
    uint16_t elapsed = (uint16_t)(board_us16() - start);
#ifdef SEAL_RTOS
    taskENTER_CRITICAL();
#endif
    add_timing(&loop.timing[task], elapsed);
    if (task != T_LOOP) loop.busy_window += elapsed;
#ifdef SEAL_RTOS
    taskEXIT_CRITICAL();
#endif
}

#ifndef SEAL_QP
static bool release(uint32_t now, uint32_t *next, uint32_t period, uint32_t *missed)
{
    if (!time_reached(now, *next)) return false;
    uint32_t overdue = (now - *next) / period;
    *next += (overdue + 1u) * period;
    *missed += overdue;
    return true;
}

#endif

static void add_period(Timing *stat, uint32_t *previous, uint32_t now)
{
    if (*previous != 0u) {
        uint32_t delta = now - *previous;
        add_timing(stat, delta < UINT16_MAX ? (uint16_t)delta : UINT16_MAX);
    }
    *previous = now;
}

static void emit_result(const char *type, const SealResult *r, uint32_t now)
{
    log_line("%s t=%lu trial=%lu reference=%ld slope=%ld residual=%u valid=%u limit=%u result=%s why=%s\r\n",
             type, (unsigned long)now, (unsigned long)r->id, (long)r->reference_pa, (long)r->slope_pa_s,
             (unsigned)r->residual_pa, (unsigned)r->samples, (unsigned)r->limit_pa_s,
             seal_verdict_name(r->verdict), seal_reason_name(r->reason));
}

static bool do_action(bool start, uint32_t now)
{
    if (start) {
        return loop.adc_valid && seal_trial_start(&loop.trial, now, loop.limit);
    }
    return seal_trial_cancel(&loop.trial, now);
}

static void on_key(uint32_t now, uint32_t candidate)
{
    board_key_probe();
    bool started = loop.trial.state == SEAL_IDLE;
    bool accepted = do_action(started, now);
    log_line("KEY t=%lu n=%lu action=%s accepted=%u candidate=%lu\r\n",
             (unsigned long)now, (unsigned long)++loop.key_count, started ? "START" : "CANCEL",
             (unsigned)accepted, (unsigned long)candidate);
}

#ifndef SEAL_QP
static void process_key(uint32_t now)
{
    if (!release(now, &loop.next_key, 5u, &loop.missed_key)) return;
    uint16_t start = board_us16();
    add_period(&loop.key_period, &loop.previous_key, now);
    if (key_press_event(&loop.key, board_key_pressed(), now)) {
#ifdef SEAL_RTOS
        InputEvent event = {.kind = INPUT_KEY, .time = now, .candidate = loop.key.candidate_since};
        if (xQueueSend(inputs, &event, 0u) != pdPASS) ++input_dropped;
        note_queue_peak(inputs, &input_peak);
#else
        on_key(now, loop.key.candidate_since);
#endif
    }
    service_time(T_KEY, start);
}

static void process_adc(uint32_t now)
{
    if (!release(now, &loop.next_adc, 50u, &loop.missed_adc)) return;
    uint16_t start = board_us16();
    add_period(&loop.adc_period, &loop.previous_adc, now);
#ifdef SEAL_RTOS
    InputEvent event = {.kind = INPUT_DIAL, .time = now};
    event.valid = board_adc_read(&event.raw);
    if (event.valid) event.limit = limit_pa_s(limit_push(&loop.dial, event.raw));
    if (xQueueSend(inputs, &event, 0u) != pdPASS) ++input_dropped;
    note_queue_peak(inputs, &input_peak);
#else
    loop.adc_valid = board_adc_read(&loop.raw_adc);
    if (loop.adc_valid) {
        loop.limit = limit_pa_s(limit_push(&loop.dial, loop.raw_adc));
        ++loop.adc_count;
    }
#endif
    service_time(T_ADC, start);
}

#endif

static void on_pressure(const PressureEvent *event)
{
    bool previous_state = loop.trial.sensor_ready;
    uint32_t now = board_ms();
    seal_trial_sample(&loop.trial, event->sample_time, event->status, &event->sample);
    if (loop.trial.result_pending && loop.trial.result.reason == SEAL_SENSOR) loop.trial.result_ms = now;
    if (event->status == BMP180_OK) {
        loop.last_sample = event->sample;
        if (++loop.bmp_count == 1u) {
            log_line("FIRST t=%lu p=%ld temp=%ld adc=%u\r\n", (unsigned long)now,
                     (long)loop.last_sample.pressure_pa, (long)loop.last_sample.temperature_dC,
                     (unsigned)loop.raw_adc);
        }
    } else {
        ++loop.bmp_errors;
    }
    if (previous_state != loop.trial.sensor_ready) {
        log_line("SENSOR t=%lu ready=%u status=%u\r\n", (unsigned long)now,
                 (unsigned)loop.trial.sensor_ready, (unsigned)event->status);
    }
}

#ifndef SEAL_QP
static void process_pressure(void)
{
    uint16_t start = board_us16();
    uint32_t previous_release = loop.pressure.next_release;
    PressurePhase previous_phase = loop.pressure.phase;
    PressureEvent event = {0};
    bool completed = pressure_cycle_update(&loop.pressure, board_ms, &event);
    if (completed) {
#ifdef SEAL_RTOS
        if (xQueueSend(pressure_results, &event, 0u) != pdPASS) ++sample_dropped;
        note_queue_peak(pressure_results, &pressure_peak);
#else
        on_pressure(&event);
#endif
    }
    if (previous_release != loop.pressure.next_release) {
        loop.missed_bmp += (loop.pressure.next_release - previous_release) / 100u - 1u;
        add_period(&loop.bmp_period, &loop.previous_bmp, loop.pressure.sample_time);
    }
    if (completed || previous_phase != loop.pressure.phase) service_time(T_BMP, start);
}

#endif

static void process_trial(uint32_t now)
{
    uint16_t start = board_us16();
    SealState previous = loop.trial.state;
    seal_trial_time(&loop.trial, now);
    if (previous != loop.trial.state || loop.trial.result_pending) service_time(T_TRIAL, start);
    SealState state = loop.trial.state;
    bool desired = state == SEAL_SETTLING || (state == SEAL_HOLD && ((now - loop.trial.hold_start_ms) / 250u) % 2u == 0u);
    if (desired != loop.led) {
        loop.led = desired;
        board_led(desired);
    }
    if (loop.trial.result_pending && journal_begin(&loop.journal, &loop.trial.result)) {
#ifdef SEAL_QP_MUTEX
        extern void seal_qp_diag_flash_lock(bool take);
        seal_qp_diag_flash_lock(true);
#endif
        uint16_t output_start = board_us16();
        emit_result("RESULT", &loop.trial.result, loop.trial.result_ms);
        service_time(T_UART, output_start);
        loop.trial.result_pending = false;
    }
}

static void process_storage(uint32_t now)
{
    if (loop.journal.step != JOURNAL_WRITING && loop.journal.step != JOURNAL_ERASING) return;
    uint16_t start = board_us16();
    board_store_probe(true);
    JournalStep step = journal_step(&loop.journal);
    board_store_probe(false);
    service_time(T_JOURNAL, start);
    if (step == JOURNAL_DONE || step == JOURNAL_FAILED) {
#ifdef SEAL_QP_MUTEX
        extern void seal_qp_diag_flash_lock(bool take);
        seal_qp_diag_flash_lock(false);
#endif
        if (step == JOURNAL_DONE) ++loop.commits;
        else ++loop.flash_errors;
        log_line("STORE t=%lu id=%lu ok=%u n=%u\r\n", (unsigned long)now,
                 (unsigned long)loop.journal.pending.value.id, (unsigned)(step == JOURNAL_DONE),
                 (unsigned)loop.journal.recent_count);
    }
}

static void print_timing(const char *name, const Timing *t, const char *unit)
{
    log_line("STAT name=%s unit=%s n=%lu min=%u avg=%lu max=%u\r\n", name, unit,
             (unsigned long)t->count, (unsigned)t->min,
             (unsigned long)(t->count ? t->sum / t->count : 0), (unsigned)t->max);
}

static void print_stats(void)
{
    static const char *const labels[] = {"key", "adc", "bmp", "trial", "journal", "uart", "loop"};
    for (unsigned i = 0; i < T_COUNT; ++i) print_timing(labels[i], &loop.timing[i], "us");
    print_timing("key_period", &loop.key_period, "ms");
    print_timing("adc_period", &loop.adc_period, "ms");
    print_timing("bmp_period", &loop.bmp_period, "ms");
    log_line("MEM stack=%lu heap=%lu\r\n", (unsigned long)board_stack_peak(), (unsigned long)board_heap_bytes());
}

static void process_command(uint32_t now)
{
    const char *cmd = loop.command;
    if (loop.command_overflow) {
        log_line("ACK t=%lu cmd=OVERFLOW ok=0\r\n", (unsigned long)now);
    } else if (strcmp(cmd, "START") == 0 || strcmp(cmd, "CANCEL") == 0) {
        bool accepted = do_action(cmd[0] == 'S', now);
        log_line("ACK t=%lu cmd=%s ok=%u\r\n", (unsigned long)now, cmd, (unsigned)accepted);
    } else if (strcmp(cmd, "STATUS") == 0) {
        log_line("ACK t=%lu cmd=STATUS state=%u ready=%u adc=%u limit=%u locked=%u\r\n", (unsigned long)now,
                 (unsigned)loop.trial.state, (unsigned)loop.trial.sensor_ready, (unsigned)loop.raw_adc,
                 (unsigned)loop.limit, (unsigned)loop.trial.result.limit_pa_s);
    } else if (strcmp(cmd, "DUMP") == 0) {
        bool available = !loop.export_active;
        if (available) {
            loop.export_active = true;
            loop.export_index = 0;
            loop.export_count = 0;
            for (uint8_t i = 0; i < loop.journal.recent_count; ++i) {
                if (journal_at(&loop.journal, i, &loop.export_entries[loop.export_count])) {
                    ++loop.export_count;
                }
            }
            loop.next_export = now;
        }
        log_line("ACK t=%lu cmd=DUMP ok=%u n=%u\r\n", (unsigned long)now, (unsigned)available, (unsigned)loop.export_count);
    } else if (strcmp(cmd, "PAGES") == 0 && !loop.pages_active) {
        loop.pages_active = true;
        loop.page_offset = 0;
    } else if (strcmp(cmd, "STATS") == 0) {
        print_stats();
#ifdef SEAL_RTOS
    } else if (strcmp(cmd, "TASKS") == 0 || strcmp(cmd, "STACK") == 0 || strcmp(cmd, "QSTAT") == 0) {
        if (cmd[0] != 'Q') seal_task_report(log_line, cmd[1] == 'T');
#ifdef SEAL_QP
        seal_qp_qstats(log_line);
#else
        log_line("QSTAT input_drop=%lu sample_drop=%lu tx_drop=%lu input_peak=%u pressure_peak=%u\r\n",
                 (unsigned long)input_dropped, (unsigned long)sample_dropped,
                 (unsigned long)board_console_tx_dropped(), (unsigned)input_peak, (unsigned)pressure_peak);
#endif
#endif
    } else if (cmd[0] != '\0') {
        log_line("ACK t=%lu cmd=UNKNOWN ok=0\r\n", (unsigned long)now);
    }
}

static void send_page_chunk(void)
{
    static const char hex[] = "0123456789abcdef";
    uint8_t bytes[32];
    char encoded[65];
    loop.journal.media.read(loop.journal.media.context, loop.page_offset, bytes, sizeof(bytes));
    for (unsigned i = 0; i < sizeof(bytes); ++i) {
        encoded[2u*i] = hex[bytes[i] >> 4];
        encoded[2u*i+1u] = hex[bytes[i] & 15u];
    }
    encoded[sizeof(encoded)-1u] = '\0';
    log_line("PAGE off=%u data=%s\r\n", (unsigned)loop.page_offset, encoded);
    loop.page_offset += sizeof(bytes);
    if (loop.page_offset >= 2u * JOURNAL_PAGE_BYTES) {
        loop.pages_active = false;
        log_line("PAGE_END\r\n");
    }
}

static void process_uart(uint32_t now)
{
#ifdef SEAL_RTOS
    if (!board_console_room(1152u)) return;
#endif
    uint16_t start = board_us16();
    uint8_t byte;
    bool worked = false;
    for (unsigned n = 0; n < 16u && board_console_receive(&byte); ++n) {
        worked = true;
        if (byte == '\r' || byte == '\n') {
            loop.command[loop.command_length] = '\0';
            process_command(board_ms());
            loop.command_length = 0;
            loop.command_overflow = false;
        } else if (loop.command_length < sizeof(loop.command) - 1u) {
            loop.command[loop.command_length++] = (char)byte;
        } else {
            loop.command_overflow = true;
        }
    }
    if (loop.export_active && time_reached(now, loop.next_export)) {
        worked = true;
        loop.next_export = now + 20u;
        if (loop.export_index < loop.export_count) {
            emit_result("ENTRY", &loop.export_entries[loop.export_index++], now);
        } else {
            loop.export_active = false;
            log_line("DUMP_END t=%lu n=%u\r\n", (unsigned long)now, (unsigned)loop.export_index);
        }
    }
    if (loop.pages_active && !loop.export_active) {
        send_page_chunk();
        worked = true;
    }
    if (worked) service_time(T_UART, start);
}

static void process_live(uint32_t now)
{
    if (!time_reached(now, loop.next_live)) return;
    uint32_t slot = loop.next_live;
    loop.next_live += 1000u;
    uint16_t start = board_us16();
    log_line("LIVE t=%lu p=%ld temp=%ld a=%lu b=%lu e=%lu k=%lu store=%lu se=%lu slot=%lu\r\n", (unsigned long)now,
             (long)loop.last_sample.pressure_pa, (long)loop.last_sample.temperature_dC,
             (unsigned long)loop.adc_count, (unsigned long)loop.bmp_count, (unsigned long)loop.bmp_errors,
             (unsigned long)loop.key_count, (unsigned long)loop.commits, (unsigned long)loop.flash_errors, (unsigned long)slot);
#ifdef SEAL_RTOS
    taskENTER_CRITICAL();
    uint32_t busy = loop.busy_window;
    loop.busy_window = 0;
    taskEXIT_CRITICAL();
#else
    uint32_t busy = loop.busy_window;
#endif
    log_line("LOAD busy=%lu mk=%lu ma=%lu mb=%lu ore=%lu drop=%lu\r\n", (unsigned long)busy,
             (unsigned long)loop.missed_key, (unsigned long)loop.missed_adc, (unsigned long)loop.missed_bmp,
             (unsigned long)board_console_overruns(), (unsigned long)board_console_dropped());
#ifndef SEAL_RTOS
    loop.busy_window = 0;
#endif
    service_time(T_UART, start);
}

#if defined(SEAL_RTOS) && !defined(SEAL_QP)
static void input_task(void *context)
{
    (void)context;
    TickType_t release_tick = xTaskGetTickCount();
    for (;;) {
        uint32_t now = board_ms();
        process_key(now);
        process_adc(now);
        (void)xTaskDelayUntil(&release_tick, pdMS_TO_TICKS(5u) ? pdMS_TO_TICKS(5u) : 1u);
    }
}

static void pressure_task(void *context)
{
    (void)context;
    for (;;) {
        process_pressure();
        uint32_t due = loop.pressure.phase == PRESSURE_IDLE ? loop.pressure.next_release : loop.pressure.ready_at;
        uint32_t now = board_ms();
        uint32_t wait = time_reached(now, due) ? 1u : due - now;
        TickType_t ticks = pdMS_TO_TICKS(wait);
        vTaskDelay(ticks ? ticks : 1u);
    }
}

static void core_task(void *context)
{
    (void)context;
    for (;;) {
        uint16_t begin = board_us16();
        InputEvent event;
        PressureEvent sample;
        while (xQueueReceive(inputs, &event, 0u) == pdPASS) {
            if (event.kind == INPUT_KEY) on_key(board_ms(), event.candidate);
            else {
                loop.adc_valid = event.valid;
                if (event.valid) {
                    loop.raw_adc = event.raw;
                    loop.limit = event.limit;
                    ++loop.adc_count;
                }
            }
        }
        while (xQueueReceive(pressure_results, &sample, 0u) == pdPASS) on_pressure(&sample);
        process_trial(board_ms());
        process_storage(board_ms());
        process_uart(board_ms());
        process_live(board_ms());
        service_time(T_LOOP, begin);
        vTaskDelay(1u);
    }
}

static void start_product_tasks(void)
{
    static StaticTask_t control[3];
    static StackType_t input_stack[112], pressure_stack[176], core_stack[216];
    inputs = xQueueCreateStatic(8u, sizeof(InputEvent), input_storage, &inputs_control);
    pressure_results = xQueueCreateStatic(4u, sizeof(PressureEvent), pressure_storage, &pressure_control);
    configASSERT(xTaskCreateStatic(input_task, "Input", 112u, NULL, 4u, input_stack, &control[0]));
    configASSERT(xTaskCreateStatic(pressure_task, "Pressure", 176u, NULL, 3u, pressure_stack, &control[1]));
    configASSERT(xTaskCreateStatic(core_task, "Seal", 216u, NULL, 2u, core_stack, &control[2]));
    seal_kernel_start();
}
#endif

#ifdef SEAL_QP
void seal_controller_init(void)
{
    board_probe_prepare();
    (void)board_adc_prepare_async();
    journal_load(&loop.journal, board_journal_flash());
    loop.trial.next_id = loop.journal.last_id;
    loop.next_live = board_ms() + 1000u;
    log_line("BOOT SealSlope Lab05 build=%s journal=%u\r\n", BUILD_ID, (unsigned)loop.journal.recent_count);
}

void seal_controller_key(uint32_t candidate)
{
    on_key(board_ms(), candidate);
}

void seal_controller_dial(bool valid, uint16_t raw, uint16_t limit)
{
    loop.adc_valid = valid;
    if (valid) {
        loop.raw_adc = raw;
        loop.limit = limit;
        ++loop.adc_count;
    }
}

void seal_controller_sample(const PressureEvent *event)
{
    on_pressure(event);
}

void seal_controller_console(void)
{
    process_uart(board_ms());
}

SealState seal_controller_step(void)
{
    uint16_t start = board_us16();
    uint32_t now = board_ms();
    process_trial(now);
    process_storage(now);
    process_uart(now);
    process_live(now);
    service_time(T_LOOP, start);
    return loop.trial.state;
}

void seal_controller_timing(DeviceTiming device, uint16_t start, uint32_t tick, uint32_t missed, bool released)
{
    static const Task kind[] = {T_KEY, T_ADC, T_BMP};
    Timing *const periods[] = {&loop.key_period, &loop.adc_period, &loop.bmp_period};
    uint32_t *const previous[] = {&loop.previous_key, &loop.previous_adc, &loop.previous_bmp};
    uint32_t *const skips[] = {&loop.missed_key, &loop.missed_adc, &loop.missed_bmp};
    if (released) {
        taskENTER_CRITICAL();
        add_period(periods[device], previous[device], tick);
        *skips[device] += missed;
        taskEXIT_CRITICAL();
    }
    service_time(kind[device], start);
}
#else
void seal_loop_run(void)
{
    board_probe_prepare();
    board_console_prepare();
    loop.pressure.sensor.bus = board_pressure_bus();
    (void)board_adc_prepare();
    journal_load(&loop.journal, board_journal_flash());
    loop.trial.next_id = loop.journal.last_id;
    uint32_t now = board_ms();
    loop.next_key = now;
    loop.next_adc = now;
    loop.next_live = now + 1000u;
    loop.pressure.next_release = now + 100u;
#ifdef SEAL_RTOS
    log_line("BOOT SealSlope Lab04 build=%s journal=%u\r\n", BUILD_ID, (unsigned)loop.journal.recent_count);
    start_product_tasks();
#else
    log_line("BOOT SealSlope Lab03 build=%s journal=%u\r\n", BUILD_ID, (unsigned)loop.journal.recent_count);
    for (;;) {
        uint16_t begin = board_us16();
        now = board_ms();
        process_key(now);
        process_adc(now);
        process_pressure();
        process_trial(board_ms());
        process_storage(board_ms());
        process_uart(board_ms());
        process_live(board_ms());
        service_time(T_LOOP, begin);
    }
#endif
}

#endif
