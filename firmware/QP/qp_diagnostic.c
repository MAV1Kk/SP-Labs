#include "board_io.h"
#include "qp_port.h"
#include "seal_rtos.h"

#include <stdio.h>
#include <string.h>

enum {
    ROUND_TICK = Q_USER_SIG, LOG_REQ, GET_REQ, LOG_DONE, GET_DONE,
    FINISH_IO, NOISE, BURST, CHECK, BUSY, OP_TIMEOUT, OP_DONE, OP_CANCEL, OP_HALTED
};

typedef struct {
    QEvt super;
    uint32_t at;
    unsigned token;
    unsigned variant;
} TimedEvent;

typedef struct {
    QActive super;
    QTimeEvt clock;
    QTimeEvt done;
    uint32_t began;
    unsigned round;
    unsigned received;
    unsigned token;
    unsigned variant;
    bool timed_out;
} BenchActor;

static BenchActor client, worker, noise;
static QEvtPtr client_queue[6], worker_queue[8], noise_queue[4];
static StackType_t client_stack[360], worker_stack[236], noise_stack[180];
static QF_MPOOL_EL(TimedEvent) event_pool[SEAL_QP_DIAG == 5 || SEAL_QP_DIAG == 6 ? 1 : 16];
static QEvt noise_event, burst_event, busy_event;
static TimedEvent *held_event;
static volatile uint32_t received_irq, posted_irq, dropped_irq, no_pool_irq, first_irq, delivered_irq;
static volatile bool irq_gate;
static volatile unsigned low_count;
static volatile uint8_t stack_observation;

static void print_event(const char *label, unsigned index, uint32_t before, uint32_t after)
{
    char row[94];
    int len = snprintf(row, sizeof(row), "BENCH kind=%s i=%u start=%lu end=%lu us=%lu\r\n",
                       label, index, (unsigned long)before, (unsigned long)after, (unsigned long)(after - before));
    if (len > 0 && len < (int)sizeof(row)) board_console_write(row, (uint16_t)len);
}

static void board_text(const char *text)
{
    board_console_write(text, (uint16_t)strlen(text));
}

static void spend_us(uint16_t duration)
{
    uint16_t begin = board_us16();
    while ((uint16_t)(board_us16() - begin) < duration) { }
}

static void post_timed(QActive *target, enum_t signal, uint32_t time, unsigned token, unsigned variant)
{
    TimedEvent *event = Q_NEW(TimedEvent, signal);
    event->at = time;
    event->token = token;
    event->variant = variant;
    QACTIVE_POST(target, &event->super, NULL);
}

void seal_qp_post_uart_irq(void)
{
    if (!irq_gate) return;
    BaseType_t wake = pdFALSE;
    ++received_irq;
    if (received_irq == 1u) {
        first_irq = board_ms();
        (void)QACTIVE_POST_X_FROM_ISR(&noise.super, &busy_event, 1u, &wake, NULL);
    }
    if (SEAL_QP_DIAG == 5) {
        TimedEvent *event;
        (void)Q_NEW_X_FROM_ISR(event, TimedEvent, 0u, BURST);
        if (event) {
            if (QACTIVE_POST_X_FROM_ISR(&worker.super, &event->super, 1u, &wake, NULL)) ++posted_irq;
            else ++dropped_irq;
        } else {
            ++no_pool_irq;
        }
    } else if (SEAL_QP_DIAG == 4) {
        QACTIVE_POST_FROM_ISR(&worker.super, &burst_event, &wake, NULL);
    } else {
        if (QACTIVE_POST_X_FROM_ISR(&worker.super, &burst_event, 1u, &wake, NULL)) ++posted_irq;
        else ++dropped_irq;
    }
    portYIELD_FROM_ISR(wake);
}

void seal_qp_tick_observe(void)
{
}

static QState noise_ready(BenchActor *me, QEvt const *e)
{
    if (e->sig == NOISE) {
        spend_us(15000u);
        return Q_HANDLED();
    }
    if (e->sig == BUSY) {
        if (!me->began) me->began = seal_runtime_us();
        if (SEAL_QP_DIAG == 8) {
            if (seal_runtime_us()-me->began < 200000u) {
                QACTIVE_POST(&me->super, &busy_event, NULL);
            } else {
                post_timed(&client.super, GET_DONE, me->began, low_count, 8u);
            }
        } else {
            spend_us(35000u);
        }
        return Q_HANDLED();
    }
    return Q_SUPER(&QHsm_top);
}

static QState noise_initial(BenchActor *me, QEvt const *e)
{
    (void)e;
    return Q_TRAN(&noise_ready);
}

static QState worker_ready(BenchActor *me, QEvt const *e)
{
    const TimedEvent *event = (const TimedEvent *)e;
    switch (e->sig) {
    case LOG_REQ:
        me->began = seal_runtime_us();
        me->variant = event->variant;
        if (SEAL_QP_DIAG == 9) {
            me->token = event->token;
            board_store_probe(true);
            if (me->variant == 0u) QTimeEvt_armX(&me->done, 1u, 0u);
            else spend_us(30000u);
        } else if (me->variant == 1u) {
            /* Deliberately invalid RTC implementation for the control experiment. */
            vTaskDelay(pdMS_TO_TICKS(5u));
            post_timed(&client.super, LOG_DONE, me->began, me->round, me->variant);
        } else {
            QTimeEvt_armX(&me->done, 5u, 0u);
        }
        return Q_HANDLED();
    case GET_REQ:
        if (event->variant == 2u) vTaskDelay(pdMS_TO_TICKS(5u));
        if (event->variant == 3u) {
            board_store_probe(true);
            spend_us(30000u);
            board_store_probe(false);
        }
        post_timed(&client.super, GET_DONE, event->at, event->token, event->variant);
        return Q_HANDLED();
    case FINISH_IO:
        if (SEAL_QP_DIAG == 9) {
            if (me->token != 0u) {
                spend_us(1000u);
                (void)QTimeEvt_rearm(&me->done, 1u);
            }
            return Q_HANDLED();
        }
        post_timed(&client.super, LOG_DONE, me->began, me->round, me->variant);
        return Q_HANDLED();
    case OP_CANCEL:
        if (SEAL_QP_DIAG == 9 && event->token == me->token) {
            me->token = 0u;
            (void)QTimeEvt_disarm(&me->done);
            board_store_probe(false);
            post_timed(&client.super, OP_HALTED, event->at, event->token, me->variant);
        }
        return Q_HANDLED();
    case BURST:
        ++delivered_irq;
        return Q_HANDLED();
    case CHECK:
        ++low_count;
        if (SEAL_QP_DIAG == 8) (void)QTimeEvt_rearm(&me->clock, 1u);
        return Q_HANDLED();
    default:
        return Q_SUPER(&QHsm_top);
    }
}

static QState worker_initial(BenchActor *me, QEvt const *e)
{
    (void)e;
    if (SEAL_QP_DIAG == 8) QTimeEvt_armX(&me->clock, 1u, 0u);
    return Q_TRAN(&worker_ready);
}

__attribute__((noinline)) static void grow_stack(unsigned depth)
{
    volatile uint8_t frame[32];
    for (unsigned i = 0; i < sizeof(frame); ++i) frame[i] = (uint8_t)(i ^ depth);
    if (depth) grow_stack(depth - 1u);
    stack_observation ^= frame[depth % sizeof(frame)];
}

static void run_round(BenchActor *me)
{
    unsigned round = me->round++;
    if (round < 128u) {
        unsigned variant = round / 32u;
        uint32_t start = seal_runtime_us();
        post_timed(&worker.super, LOG_REQ, start, round, variant);
        post_timed(&worker.super, GET_REQ, start, round, variant);
        QACTIVE_POST(&noise.super, &noise_event, NULL);
        (void)QTimeEvt_rearm(&me->clock, 65u);
    } else if (round == 128u) {
        me->token = 1u;
        me->timed_out = false;
        QTimeEvt_armX(&me->done, 3u, 0u);
        (void)QTimeEvt_rearm(&me->clock, 5u);
    } else if (round == 129u) {
        post_timed(&me->super, OP_DONE, seal_runtime_us(), 1u, 0u);
        (void)QTimeEvt_rearm(&me->clock, 3u);
    } else if (round == 130u) {
        me->token = 2u;
        me->timed_out = false;
        post_timed(&me->super, OP_DONE, seal_runtime_us(), 1u, 0u);
        post_timed(&me->super, OP_DONE, seal_runtime_us(), 2u, 0u);
        (void)QTimeEvt_rearm(&me->clock, 20u);
    } else {
        board_text("BENCH_DONE\r\n");
    }
}

static QState client_ready(BenchActor *me, QEvt const *e)
{
    const TimedEvent *event = (const TimedEvent *)e;
    switch (e->sig) {
    case GET_DONE:
        if (event->variant == 8u) {
            print_event("starved-releases", 0u, me->received, event->token);
            (void)QTimeEvt_rearm(&me->clock, 200u);
        } else {
            static const char *const labels[] = {"owner-wait","blocking-journal","blocking-bus","long-rtc"};
            print_event(labels[event->variant], event->token % 32u, event->at, seal_runtime_us());
        }
        return Q_HANDLED();
    case LOG_DONE:
        print_event("log-done", event->variant, event->at, seal_runtime_us());
        return Q_HANDLED();
    case OP_TIMEOUT:
        me->timed_out = true;
        if (SEAL_QP_DIAG == 9) {
            post_timed(&worker.super, OP_CANCEL, seal_runtime_us(), me->token, me->variant);
        } else {
            print_event("operation-timeout", me->token, 0u, seal_runtime_us());
        }
        return Q_HANDLED();
    case OP_HALTED:
        print_event(event->variant == 0u ? "cancel-chunked" : "cancel-monolithic",
                    (event->token - 1u) % 32u, event->at, seal_runtime_us());
        (void)QTimeEvt_rearm(&me->clock, 35u);
        return Q_HANDLED();
    case OP_DONE:
        print_event(me->timed_out ? "late-idle-ignored" :
                    event->token == me->token ? "token-accepted" : "late-token-ignored",
                    event->token, event->at, seal_runtime_us());
        return Q_HANDLED();
    case ROUND_TICK:
        if (SEAL_QP_DIAG == 1) {
            run_round(me);
        } else if (SEAL_QP_DIAG == 9) {
            if (me->round < 64u) {
                me->variant = me->round / 32u;
                me->token = ++me->round;
                QTimeEvt_armX(&me->done, 3u, 0u);
                post_timed(&worker.super, LOG_REQ, seal_runtime_us(), me->token, me->variant);
            } else {
                board_text("BENCH_DONE\r\n");
            }
        } else if (SEAL_QP_DIAG == 2) {
            grow_stack(14u);
            print_event("stack-returned", 0u, 0u, uxTaskGetStackHighWaterMark(NULL));
            (void)QTimeEvt_rearm(&me->clock, 5000u);
        } else if (SEAL_QP_DIAG == 6) {
            held_event = Q_NEW(TimedEvent, BURST);
            (void)held_event;
            (void)Q_NEW(TimedEvent, BURST);
        } else if (SEAL_QP_DIAG == 8) {
            if (me->round++ == 0u) {
                me->received = low_count;
                QACTIVE_POST(&noise.super, &busy_event, NULL);
            } else {
                print_event("starve-recovery", 0u, me->received, low_count);
                board_text("BENCH_DONE\r\n");
            }
        } else if (received_irq >= 50u && board_ms() - first_irq > 120u) {
            irq_gate = false;
            print_event("irq-rx", 0u, 0u, received_irq);
            print_event("irq-posted", 0u, 0u, posted_irq);
            print_event("irq-delivered", 0u, 0u, delivered_irq);
            print_event("irq-pending", 0u, 0u, uxQueueMessagesWaiting(worker.super.eQueue));
            print_event("irq-queue-drop", 0u, 0u, dropped_irq);
            print_event("irq-pool-drop", 0u, 0u, no_pool_irq);
            print_event("pool-min", 0u, 0u, QF_getPoolMin(1u));
            board_text("BENCH_DONE\r\n");
        } else {
            (void)QTimeEvt_rearm(&me->clock, 75u);
        }
        return Q_HANDLED();
    default:
        return Q_SUPER(&QHsm_top);
    }
}

static QState client_initial(BenchActor *me, QEvt const *e)
{
    (void)e;
    QTimeEvt_armX(&me->clock, 50u, 0u);
    return Q_TRAN(&client_ready);
}

static void prepare(BenchActor *me, QStateHandler initial, enum_t clock, uint8_t priority,
                    const char *name, QEvtPtr *queue, unsigned depth, StackType_t *stack, unsigned words)
{
    QActive_ctor(&me->super, initial);
    QTimeEvt_ctorX(&me->clock, &me->super, clock, 0u);
    QTimeEvt_ctorX(&me->done, &me->super, me == &worker ? FINISH_IO : OP_TIMEOUT, 0u);
    QActive_setAttr(&me->super, TASK_NAME_ATTR, name);
    uint8_t qp_prio = me == &client ? 3u : me == &worker ? 2u : 1u;
    QActive_start(&me->super, ((QPrioSpec)priority << 8u) | qp_prio, queue, depth, stack, words * sizeof(*stack), NULL);
}

void seal_qp_run(void)
{
    (void)board_pressure_bus();
    board_probe_prepare();
    board_console_prepare();
    QF_init();
    QF_poolInit(event_pool, sizeof(event_pool), sizeof(TimedEvent));
    QEvt_ctor(&noise_event, NOISE);
    QEvt_ctor(&burst_event, BURST);
    QEvt_ctor(&busy_event, BUSY);
    bool burst = SEAL_QP_DIAG == 3 || SEAL_QP_DIAG == 4 || SEAL_QP_DIAG == 5;
    unsigned worker_priority = SEAL_QP_DIAG == 8 ? 2u : burst ? 2u : 4u;
    unsigned noise_priority = (burst || SEAL_QP_DIAG == 8) ? 4u : 3u;
    prepare(&worker, Q_STATE_CAST(&worker_initial), CHECK, worker_priority, "Resource", worker_queue,
            burst ? 4u : 8u, worker_stack, sizeof(worker_stack)/sizeof(*worker_stack));
    prepare(&noise, Q_STATE_CAST(&noise_initial), CHECK, noise_priority, "Noise", noise_queue, 4u,
            noise_stack, sizeof(noise_stack)/sizeof(*noise_stack));
    if (SEAL_QP_DIAG == 2) {
        static StackType_t guarded_stack[320];
        prepare(&client, Q_STATE_CAST(&client_initial), ROUND_TICK, 5u, "ShortAO", client_queue, 6u,
                &guarded_stack[240], 80u);
    } else {
        prepare(&client, Q_STATE_CAST(&client_initial), ROUND_TICK, 5u, "Bench", client_queue, 6u,
                client_stack, sizeof(client_stack)/sizeof(*client_stack));
    }
    if (SEAL_QP_DIAG == 5) held_event = Q_NEW(TimedEvent, BURST);
    irq_gate = burst;
    board_text(burst ? "BOOT SealSlope QP diagnostic\r\nQP_BURST_READY\r\n" : "BOOT SealSlope QP diagnostic\r\n");
    (void)QF_run();
    seal_rtos_fatal("FATAL diagnostic returned\r\n");
}
