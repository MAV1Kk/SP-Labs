#ifndef SEALSLOPE_BOARD_IO_H
#define SEALSLOPE_BOARD_IO_H

#include <stdbool.h>
#include <stdint.h>
#include "bmp180.h"

Bmp180Bus board_pressure_bus(void);
uint32_t board_ms(void);
bool board_key_pressed(void);
void board_toggle_led(void);
bool board_adc_prepare(void);
bool board_adc_read(uint16_t *value);
bool board_console_receive(uint8_t *byte);
void board_console_write(const char *line, uint16_t length);

#endif
