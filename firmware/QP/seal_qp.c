#include "seal_qp.h"

#include "board_io.h"
#include "qp_port.h"
#include "seal_rtos.h"

#include <stdarg.h>
#include <stdio.h>

void QF_onStartup(void)
{
    seal_kernel_prepare();
}

void QF_onCleanup(void)
{
}

Q_NORETURN Q_onError(char const *module, int_t id)
{
    char line[96] = "FATAL QP ";
    unsigned end = sizeof("FATAL QP ") - 1u;
    while (*module && end < sizeof(line) - 20u) line[end++] = *module++;
    line[end++] = ':';
    unsigned value = (unsigned)id;
    char reverse[10];
    unsigned n = 0;
    do {
        reverse[n++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    while (n) line[end++] = reverse[--n];
    line[end++] = '\r';
    line[end++] = '\n';
    line[end] = '\0';
    seal_rtos_fatal(line);
    for (;;) { }
}

void seal_qp_tick(void)
{
    BaseType_t wake = pdFALSE;
    QTIMEEVT_TICK_FROM_ISR(0U, &wake, NULL);
#ifndef SEAL_QP_PROBE
    extern void seal_qp_tick_observe(void);
    seal_qp_tick_observe();
#endif
    portYIELD_FROM_ISR(wake);
}

#ifdef SEAL_QP_PROBE
enum { PROBE_TICK = Q_USER_SIG };
typedef struct {
    QActive super;
    QTimeEvt tick;
    uint32_t count;
    bool console;
} Probe;

static Probe input, pressure, seal;
static StackType_t input_stack[128], pressure_stack[128], seal_stack[384];
static QEvtPtr input_queue[6], pressure_queue[6], seal_queue[6];

static void log_line(const char *format, ...)
{
    char line[128];
    va_list arguments;
    va_start(arguments, format);
    int bytes = vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    if (bytes > 0 && bytes < (int)sizeof(line)) board_console_write(line, (uint16_t)bytes);
}

static QState sampling(Probe *me, QEvt const *event)
{
    if (event->sig == PROBE_TICK) {
        ++me->count;
        if (me->console) {
            log_line("QP_PROBE t=%lu active=%lu\r\n", (unsigned long)board_ms(), (unsigned long)me->count);
            if (me->count == 2) seal_task_report(log_line, false);
        }
        return Q_HANDLED();
    }
    return Q_SUPER(&QHsm_top);
}

static QState starting(Probe *me, QEvt const *event)
{
    (void)event;
    QTimeEvt_armX(&me->tick, 1000u, 1000u);
    return Q_TRAN(&sampling);
}

static void create_probe(Probe *me, const char *name, uint8_t prio, QEvtPtr *queue, StackType_t *stack, unsigned words)
{
    QActive_ctor(&me->super, Q_STATE_CAST(&starting));
    QTimeEvt_ctorX(&me->tick, &me->super, PROBE_TICK, 0U);
    QActive_setAttr(&me->super, TASK_NAME_ATTR, name);
    QActive_start(&me->super, ((QPrioSpec)prio << 8U) | prio, queue, 6u, stack, words * sizeof(*stack), NULL);
}

void seal_qp_run(void)
{
    (void)board_pressure_bus();
    board_console_prepare();
    log_line("BOOT SealSlope Lab05 link probe\r\n");
    QF_init();
    seal.console = true;
    create_probe(&input, "Input", 4u, input_queue, input_stack, 128u);
    create_probe(&pressure, "Pressure", 3u, pressure_queue, pressure_stack, 128u);
    create_probe(&seal, "Seal", 2u, seal_queue, seal_stack, 384u);
    (void)QF_run();
    seal_rtos_fatal("FATAL QF_run returned\r\n");
}
#endif

#ifndef SEAL_QP_PROBE
void seal_qp_uart_irq(void)
{
    extern void seal_qp_post_uart_irq(void);
    seal_qp_post_uart_irq();
}
#else
void seal_qp_uart_irq(void)
{
}
#endif
