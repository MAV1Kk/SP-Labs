#ifndef SEALSLOPE_BOARD_IO_H
#define SEALSLOPE_BOARD_IO_H

#include <stdbool.h>
#include <stdint.h>
#include "bmp180.h"

Bmp180Bus board_pressure_bus(void);
uint32_t board_ms(void);
bool board_key_pressed(void);
void board_toggle_led(void);
void board_led(bool lit);
void board_probe_prepare(void);
void board_key_probe(void);
void board_store_probe(bool active);
uint16_t board_us16(void);
void board_console_prepare(void);
void board_console_irq(void);
uint32_t board_console_overruns(void);
uint32_t board_console_dropped(void);
uint32_t board_stack_peak(void);
uint32_t board_heap_bytes(void);
void board_paint_stack(void);
bool board_adc_prepare(void);
bool board_adc_read(uint16_t *value);
#ifdef SEAL_QP
bool board_adc_prepare_async(void);
bool board_adc_begin_async(void);
bool board_adc_collect_async(uint16_t *value);
#endif
bool board_console_receive(uint8_t *byte);
#ifdef SEAL_RTOS
uint32_t board_console_tx_dropped(void);
bool board_console_room(uint16_t bytes);
#endif
void board_console_write(const char *line, uint16_t length);

#endif
