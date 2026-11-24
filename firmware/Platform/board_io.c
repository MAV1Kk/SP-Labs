#include "board_io.h"

#include "main.h"
#include "pressure_bus.h"

#define ANALOG_MARKER GPIO_PIN_6
extern ADC_HandleTypeDef hadc1;
extern UART_HandleTypeDef huart2;

Bmp180Bus board_pressure_bus(void)
{
    return pressure_bus_init();
}

uint32_t board_ms(void)
{
    return HAL_GetTick();
}

bool board_key_pressed(void)
{
    return HAL_GPIO_ReadPin(User_Button_GPIO_Port, User_Button_Pin) == GPIO_PIN_RESET;
}

void board_toggle_led(void)
{
    HAL_GPIO_TogglePin(Led_GPIO_Port, Led_Pin);
}

bool board_adc_prepare(void)
{
    GPIO_InitTypeDef pin = {0};
    pin.Pin = ANALOG_MARKER;
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOA, ANALOG_MARKER, GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOA, &pin);
    return HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK;
}

bool board_adc_read(uint16_t *value)
{
    HAL_GPIO_WritePin(GPIOA, ANALOG_MARKER, GPIO_PIN_SET);
    HAL_StatusTypeDef status = HAL_ADC_Start(&hadc1);
    if (status == HAL_OK) {
        status = HAL_ADC_PollForConversion(&hadc1, 2u);
        if (status == HAL_OK) *value = (uint16_t)HAL_ADC_GetValue(&hadc1);
        if (HAL_ADC_Stop(&hadc1) != HAL_OK) status = HAL_ERROR;
    }
    HAL_GPIO_WritePin(GPIOA, ANALOG_MARKER, GPIO_PIN_RESET);
    return status == HAL_OK;
}

bool board_console_receive(uint8_t *byte)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    if (!__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) return false;
    *byte = (uint8_t)huart2.Instance->RDR;
    return true;
}

void board_console_write(const char *line, uint16_t length)
{
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)line, length, 15u);
}
