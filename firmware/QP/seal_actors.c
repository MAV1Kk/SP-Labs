#include "seal_qp.h"

#include "board_io.h"
#include "inputs.h"
#include "qp_port.h"

enum {
    INPUT_TICK = Q_USER_SIG,
    ADC_TIMED_RESULT,
    BMP_TICK,
    SEAL_TICK,
    KEY_READY,
    DIAL_READY,
    BMP_READY,
    UART_READY
};

typedef struct {
    QEvt super;
    union {
        uint32_t candidate;
        struct { uint16_t raw, limit; bool valid; } dial;
        PressureEvent pressure;
    } value;
} DeviceEvent;

typedef struct {
    QActive super;
    QTimeEvt tick;
    QTimeEvt adc_result;
    KeyFilter key;
    LimitFilter dial;
    uint32_t next_button, next_adc;
} InputActor;

typedef struct {
    QActive super;
    QTimeEvt tick;
    PressureCycle cycle;
} PressureActor;

typedef struct {
    QActive super;
    QTimeEvt tick;
} SealActor;

static InputActor inputs;
static PressureActor pressure;
static SealActor seal;
static QEvtPtr input_queue[6], pressure_queue[6], seal_queue[14];
static QF_MPOOL_EL(DeviceEvent) pool_storage[12];
static QEvt uart_ready;
static StackType_t input_stack[124], pressure_stack[192], seal_stack[236];
static uint32_t key_drop, pressure_drop, dial_drop;
static volatile bool dispatch_ready;
static volatile uint32_t irq_post, irq_drop;
static volatile bool uart_data, uart_notice_pending;
static volatile UBaseType_t queue_peaks[3];

#ifdef SEAL_QP_MUTEX
#include "semphr.h"

static StaticSemaphore_t diagnostic_lock_storage;
static SemaphoreHandle_t diagnostic_lock;
static uint32_t wait_count, wait_max, wait_timeout;

void seal_qp_diag_flash_lock(bool take)
{
    if (take) {
        (void)xSemaphoreTake(diagnostic_lock, portMAX_DELAY);
    } else {
        (void)xSemaphoreGive(diagnostic_lock);
    }
}
#endif

static void measure_queues_isr(void)
{
    const QActive *actors[] = {&inputs.super, &pressure.super, &seal.super};
    for (unsigned i = 0; i < sizeof(actors)/sizeof(actors[0]); ++i) {
        UBaseType_t count = uxQueueMessagesWaitingFromISR(actors[i]->eQueue);
        if (count > queue_peaks[i]) queue_peaks[i] = count;
    }
}

void seal_qp_tick_observe(void)
{
    if (!dispatch_ready) return;
    if (uart_data && !uart_notice_pending) {
        uart_data = false;
        uart_notice_pending = true;
        BaseType_t wake = pdFALSE;
        if (QACTIVE_POST_X_FROM_ISR(&seal.super, &uart_ready, 3u, &wake, NULL)) {
            ++irq_post;
        } else {
            uart_notice_pending = false;
            uart_data = true;
            ++irq_drop;
        }
        portYIELD_FROM_ISR(wake);
    }
    measure_queues_isr();
}

void seal_qp_qstats(SealLog log)
{
    log("QSTAT key_drop=%lu pressure_drop=%lu dial_drop=%lu tx_drop=%lu\r\n",
        (unsigned long)key_drop, (unsigned long)pressure_drop, (unsigned long)dial_drop,
        (unsigned long)board_console_tx_dropped());
    log("QSTAT input_peak=%u pressure_peak=%u seal_peak=%u pool_min=%u pool_total=%u\r\n",
        (unsigned)queue_peaks[0], (unsigned)queue_peaks[1], (unsigned)queue_peaks[2],
        (unsigned)QF_getPoolMin(1u), (unsigned)(sizeof(pool_storage) / sizeof(pool_storage[0])));
    log("QSTAT irq_post=%lu irq_drop=%lu\r\n", (unsigned long)irq_post, (unsigned long)irq_drop);
#ifdef SEAL_QP_MUTEX
    log("QSTAT wait_n=%lu wait_max_us=%lu wait_timeout=%lu\r\n",
        (unsigned long)wait_count, (unsigned long)wait_max, (unsigned long)wait_timeout);
#endif
}

void seal_qp_post_uart_irq(void)
{
    uart_data = true;
}

static uint32_t skip_to_future(uint32_t *next, uint32_t now, uint32_t period)
{
    uint32_t skipped = (now - *next) / period;
    *next += (skipped + 1u) * period;
    return skipped;
}

static uint32_t timeout_ticks(uint32_t ms)
{
    return (ms * SEAL_TICK_HZ + 999u) / 1000u;
}

static void send_device_event(DeviceEvent *event, uint32_t *drops)
{
    if (!event || !QACTIVE_POST_X(&seal.super, &event->super, 2u, NULL)) ++*drops;
}

static QState input_open(InputActor *me, QEvt const *e);
static QState input_pressed(InputActor *me, QEvt const *e);

static void input_adc_result(InputActor *me, bool expected)
{
    uint16_t raw = 0;
    bool valid = expected && board_adc_collect_async(&raw);
    DeviceEvent *event = Q_NEW_X(DeviceEvent, 0u, DIAL_READY);
    if (event) {
        event->value.dial.valid = valid;
        event->value.dial.raw = raw;
        event->value.dial.limit = valid ? limit_pa_s(limit_push(&me->dial, raw)) : 0u;
    }
    send_device_event(event, &dial_drop);
}

static QState input_read(InputActor *me, bool already_pressed)
{
    uint16_t start = board_us16();
    uint32_t now = board_ms();
    uint32_t skipped = skip_to_future(&me->next_button, now, 5u);
    if (key_press_event(&me->key, board_key_pressed(), now)) {
        DeviceEvent *event = Q_NEW_X(DeviceEvent, 0u, KEY_READY);
        if (event) event->value.candidate = me->key.candidate_since;
        send_device_event(event, &key_drop);
    }
    seal_controller_timing(PERF_KEY, start, now, skipped, true);

    if (time_reached(now, me->next_adc)) {
        start = board_us16();
        skipped = skip_to_future(&me->next_adc, now, 50u);
        if (board_adc_begin_async()) (void)QTimeEvt_rearm(&me->adc_result, 1u);
        else input_adc_result(me, false);
        seal_controller_timing(PERF_ADC, start, now, skipped, true);
    }

    if (me->key.settled != already_pressed) {
        return me->key.settled ? Q_TRAN(&input_pressed) : Q_TRAN(&input_open);
    }
    return Q_HANDLED();
}

static QState input_open(InputActor *me, QEvt const *e)
{
    if (e->sig == ADC_TIMED_RESULT) {
        input_adc_result(me, true);
        return Q_HANDLED();
    }
    return e->sig == INPUT_TICK ? input_read(me, false) : Q_SUPER(&QHsm_top);
}

static QState input_pressed(InputActor *me, QEvt const *e)
{
    if (e->sig == ADC_TIMED_RESULT) {
        input_adc_result(me, true);
        return Q_HANDLED();
    }
    return e->sig == INPUT_TICK ? input_read(me, true) : Q_SUPER(&QHsm_top);
}

static QState input_initial(InputActor *me, QEvt const *e)
{
    (void)e;
    uint32_t now = board_ms();
    me->next_button = now + 1u;
    me->next_adc = now + 1u;
    QTimeEvt_ctorX(&me->adc_result, &me->super, ADC_TIMED_RESULT, 0u);
    QTimeEvt_armX(&me->tick, 1u, timeout_ticks(5u));
    return Q_TRAN(&input_open);
}

static QState pressure_fault(PressureActor *me, QEvt const *e);
static QState pressure_wait(PressureActor *me, QEvt const *e);
static QState pressure_temperature(PressureActor *me, QEvt const *e);
static QState pressure_value(PressureActor *me, QEvt const *e);

static QState pressure_read(PressureActor *me, PressurePhase previous, bool offline)
{
    uint16_t start = board_us16();
    uint32_t previous_release = me->cycle.next_release;
    PressureEvent sample = {0};
#ifdef SEAL_QP_MUTEX
    uint32_t requested = seal_runtime_us();
    BaseType_t locked = xSemaphoreTake(diagnostic_lock, pdMS_TO_TICKS(90u));
    uint32_t waited = seal_runtime_us() - requested;
    ++wait_count;
    if (waited > wait_max) wait_max = waited;
    if (locked != pdTRUE) {
        ++wait_timeout;
        (void)QTimeEvt_rearm(&me->tick, 1u);
        return Q_HANDLED();
    }
#endif
    if (pressure_cycle_update(&me->cycle, board_ms, &sample)) {
        DeviceEvent *event = Q_NEW_X(DeviceEvent, 0u, BMP_READY);
        if (event) event->value.pressure = sample;
        send_device_event(event, &pressure_drop);
    }
#ifdef SEAL_QP_MUTEX
    (void)xSemaphoreGive(diagnostic_lock);
#endif
    PressurePhase current = me->cycle.phase;
    uint32_t due = current == PRESSURE_IDLE ? me->cycle.next_release : me->cycle.ready_at;
    uint32_t now = board_ms();
    (void)QTimeEvt_rearm(&me->tick, timeout_ticks(time_reached(now, due) ? 1u : due - now));
    bool released = previous_release != me->cycle.next_release;
    seal_controller_timing(PERF_BMP, start, me->cycle.sample_time,
                           released ? (me->cycle.next_release - previous_release)/100u - 1u : 0u, released);

    bool failed = !me->cycle.online;
    if (current == previous && failed == offline) return Q_HANDLED();
    if (failed) return Q_TRAN(&pressure_fault);
    if (current == PRESSURE_TEMP_WAIT) return Q_TRAN(&pressure_temperature);
    if (current == PRESSURE_VALUE_WAIT) return Q_TRAN(&pressure_value);
    return Q_TRAN(&pressure_wait);
}

static QState pressure_online(PressureActor *me, QEvt const *e)
{
    (void)e;
    return Q_SUPER(&QHsm_top);
}

static QState pressure_wait(PressureActor *me, QEvt const *e)
{
    return e->sig == BMP_TICK ? pressure_read(me, PRESSURE_IDLE, false) : Q_SUPER(&pressure_online);
}

static QState pressure_temperature(PressureActor *me, QEvt const *e)
{
    return e->sig == BMP_TICK ? pressure_read(me, PRESSURE_TEMP_WAIT, false) : Q_SUPER(&pressure_online);
}

static QState pressure_value(PressureActor *me, QEvt const *e)
{
    return e->sig == BMP_TICK ? pressure_read(me, PRESSURE_VALUE_WAIT, false) : Q_SUPER(&pressure_online);
}

static QState pressure_fault(PressureActor *me, QEvt const *e)
{
    return e->sig == BMP_TICK ? pressure_read(me, PRESSURE_IDLE, true) : Q_SUPER(&QHsm_top);
}

static QState pressure_initial(PressureActor *me, QEvt const *e)
{
    (void)e;
    me->cycle.next_release = board_ms() + 100u;
    QTimeEvt_armX(&me->tick, timeout_ticks(100u), 0u);
    return Q_TRAN(&pressure_fault);
}

static QState seal_idle(SealActor *me, QEvt const *e);
static QState seal_settling(SealActor *me, QEvt const *e);
static QState seal_hold(SealActor *me, QEvt const *e);

static QState seal_dispatch(SealActor *me, QEvt const *e, SealState current)
{
    if (e->sig == UART_READY) uart_notice_pending = false;
    const DeviceEvent *device = (const DeviceEvent *)e;
    if (e->sig == KEY_READY) seal_controller_key(device->value.candidate);
    if (e->sig == DIAL_READY) seal_controller_dial(device->value.dial.valid, device->value.dial.raw, device->value.dial.limit);
    if (e->sig == BMP_READY) seal_controller_sample(&device->value.pressure);
    SealState next = seal_controller_step();
    if (e->sig == SEAL_TICK) (void)QTimeEvt_rearm(&me->tick, 1u);
    if (next == current) return Q_HANDLED();
    if (next == SEAL_SETTLING) return Q_TRAN(&seal_settling);
    if (next == SEAL_HOLD) return Q_TRAN(&seal_hold);
    return Q_TRAN(&seal_idle);
}

static QState seal_parent(SealActor *me, QEvt const *e)
{
    (void)e;
    return Q_SUPER(&QHsm_top);
}

static bool seal_user_event(QEvt const *e)
{
    return e->sig >= SEAL_TICK && e->sig <= UART_READY;
}

static QState seal_idle(SealActor *me, QEvt const *e)
{
    return seal_user_event(e) ? seal_dispatch(me, e, SEAL_IDLE) : Q_SUPER(&seal_parent);
}

static QState seal_running(SealActor *me, QEvt const *e)
{
    (void)e;
    return Q_SUPER(&seal_parent);
}

static QState seal_settling(SealActor *me, QEvt const *e)
{
    return seal_user_event(e) ? seal_dispatch(me, e, SEAL_SETTLING) : Q_SUPER(&seal_running);
}

static QState seal_hold(SealActor *me, QEvt const *e)
{
    return seal_user_event(e) ? seal_dispatch(me, e, SEAL_HOLD) : Q_SUPER(&seal_running);
}

static QState seal_initial(SealActor *me, QEvt const *e)
{
    (void)e;
    QTimeEvt_armX(&me->tick, 1u, 0u);
    return Q_TRAN(&seal_idle);
}

#define COUNT(items) (sizeof(items) / sizeof((items)[0]))

static void start_actor(QActive *actor, QStateHandler initial, QTimeEvt *time, enum_t signal, const char *name,
                        uint8_t priority, QEvtPtr *queue, unsigned queue_len, StackType_t *stack, unsigned stack_bytes)
{
    QActive_ctor(actor, initial);
    QTimeEvt_ctorX(time, actor, signal, 0u);
    QActive_setAttr(actor, TASK_NAME_ATTR, name);
    QActive_start(actor, ((QPrioSpec)priority << 8u) | priority, queue, queue_len, stack, stack_bytes, NULL);
}

void seal_qp_run(void)
{
    pressure.cycle.sensor.bus = board_pressure_bus();
    board_console_prepare();
    QF_init();
#ifdef SEAL_QP_MUTEX
    diagnostic_lock = xSemaphoreCreateMutexStatic(&diagnostic_lock_storage);
#endif
    QF_poolInit(pool_storage, sizeof(pool_storage), sizeof(DeviceEvent));
    seal_controller_init();
    start_actor(&seal.super, Q_STATE_CAST(&seal_initial), &seal.tick, SEAL_TICK, "Seal", 2u,
                seal_queue, COUNT(seal_queue), seal_stack, sizeof(seal_stack));
    start_actor(&pressure.super, Q_STATE_CAST(&pressure_initial), &pressure.tick, BMP_TICK, "Pressure", 3u,
                pressure_queue, COUNT(pressure_queue), pressure_stack, sizeof(pressure_stack));
    start_actor(&inputs.super, Q_STATE_CAST(&input_initial), &inputs.tick, INPUT_TICK, "Input", 4u,
                input_queue, COUNT(input_queue), input_stack, sizeof(input_stack));
    QEvt_ctor(&uart_ready, UART_READY);
    dispatch_ready = true;
    (void)QF_run();
    seal_rtos_fatal("FATAL QF_run returned\r\n");
}
