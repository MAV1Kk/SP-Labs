#include "board_io.h"

#include "main.h"
#include "pressure_bus.h"
#ifdef SEAL_QP
#include "seal_qp.h"
#endif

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

#ifdef SEAL_QP
bool board_adc_prepare_async(void)
{
    if (!board_adc_prepare() || HAL_ADC_Start(&hadc1) != HAL_OK) return false;
    if (HAL_ADC_PollForConversion(&hadc1, 2u) != HAL_OK) return false;
    (void)HAL_ADC_GetValue(&hadc1);
    return true;
}

bool board_adc_begin_async(void)
{
    if (ADC1->CR & (ADC_CR_ADSTART | ADC_CR_ADSTP)) return false;
    HAL_GPIO_WritePin(GPIOA, ANALOG_MARKER, GPIO_PIN_SET);
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    SET_BIT(ADC1->CR, ADC_CR_ADSTART);
    return true;
}

bool board_adc_collect_async(uint16_t *value)
{
    bool ready = (ADC1->ISR & ADC_ISR_EOC) != 0u;
    if (ready) *value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    else if (ADC1->CR & ADC_CR_ADSTART) SET_BIT(ADC1->CR, ADC_CR_ADSTP);
    HAL_GPIO_WritePin(GPIOA, ANALOG_MARKER, GPIO_PIN_RESET);
    return ready;
}
#endif

#ifdef SEAL_RTOS
#define TX_SIZE 2048u
static uint8_t output[TX_SIZE];
static volatile uint16_t tx_read, tx_write;
static uint32_t tx_dropped;
static bool tx_async;

bool board_console_room(uint16_t bytes)
{
    return bytes < ((tx_read - tx_write - 1u) & (TX_SIZE - 1u)) + 1u;
}

uint32_t board_console_tx_dropped(void)
{
    return tx_dropped;
}
#endif

void board_console_write(const char *line, uint16_t length)
{
#ifdef SEAL_RTOS
    if (tx_async) {
        if (!board_console_room(length)) {
            ++tx_dropped;
            return;
        }
        uint16_t next = tx_write;
        for (uint16_t i = 0; i < length; ++i) {
            output[next] = (uint8_t)line[i];
            next = (next + 1u) & (TX_SIZE - 1u);
        }
        __DMB();
        tx_write = next;
        SET_BIT(huart2.Instance->CR1, USART_CR1_TXEIE_TXFNFIE);
        return;
    }
#endif
    (void)HAL_UART_Transmit(&huart2, (const uint8_t *)line, length, 15u);
}

void board_led(bool lit)
{
    HAL_GPIO_WritePin(Led_GPIO_Port, Led_Pin, lit ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

#define KEY_MARKER GPIO_PIN_7
#define FLASH_MARKER GPIO_PIN_8

void board_probe_prepare(void)
{
    GPIO_InitTypeDef pin = {.Pin = KEY_MARKER | FLASH_MARKER, .Mode = GPIO_MODE_OUTPUT_PP, .Speed = GPIO_SPEED_FREQ_LOW};
    HAL_GPIO_WritePin(GPIOA, pin.Pin, GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOA, &pin);
}

void board_key_probe(void)
{
    HAL_GPIO_TogglePin(GPIOA, KEY_MARKER);
}

void board_store_probe(bool active)
{
    HAL_GPIO_WritePin(GPIOA, FLASH_MARKER, active ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

uint16_t board_us16(void)
{
    return (uint16_t)TIM3->CNT;
}

#define RX_SIZE 128u
static uint8_t console_bytes[RX_SIZE];
static volatile uint8_t rx_read;
static volatile uint8_t rx_write;
static volatile uint32_t rx_overruns;
static volatile uint32_t rx_dropped;
static bool irq_receive;

void board_console_prepare(void)
{
    irq_receive = true;
#ifdef SEAL_RTOS
    tx_async = true;
#endif
    HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
}

void board_console_irq(void)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
        ++rx_overruns;
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
#if defined(SEAL_EXPERIMENT) && SEAL_EXPERIMENT == 1
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        extern void seal_experiment_uart_irq(void);
        seal_experiment_uart_irq();
    }
#endif
#ifdef SEAL_QP
    bool line_ready = false;
#endif
    while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) {
        uint8_t next = (rx_write + 1u) % RX_SIZE;
        uint8_t byte = (uint8_t)huart2.Instance->RDR;
        if (next == rx_read) ++rx_dropped;
        else {
            console_bytes[rx_write] = byte;
            __DMB();
            rx_write = next;
#ifdef SEAL_QP
            line_ready |= byte == '\n' || byte == '\r';
#endif
        }
    }
#ifdef SEAL_QP
    if (line_ready) seal_qp_uart_irq();
#endif
#ifdef SEAL_RTOS
    if ((huart2.Instance->CR1 & USART_CR1_TXEIE_TXFNFIE) &&
        (huart2.Instance->ISR & USART_ISR_TXE_TXFNF)) {
        if (tx_read != tx_write) {
            huart2.Instance->TDR = output[tx_read];
            tx_read = (tx_read + 1u) & (TX_SIZE - 1u);
        } else {
            CLEAR_BIT(huart2.Instance->CR1, USART_CR1_TXEIE_TXFNFIE);
        }
    }
#endif
}

uint32_t board_console_overruns(void) { return rx_overruns; }
uint32_t board_console_dropped(void) { return rx_dropped; }

extern uint8_t _estack;
extern uint32_t _Min_Stack_Size;
#define STACK_SENTINEL 0x57ac71a5u

static uint32_t *stack_base(void)
{
    return (uint32_t *)((uintptr_t)&_estack - (uintptr_t)&_Min_Stack_Size);
}

void board_paint_stack(void)
{
    uint32_t *ptr = stack_base();
    uint32_t *end = (uint32_t *)__get_MSP();
    while (ptr < end) *ptr++ = STACK_SENTINEL;
}

uint32_t board_stack_peak(void)
{
    uint32_t *ptr = stack_base();
    while (ptr < (uint32_t *)(void *)&_estack && *ptr == STACK_SENTINEL) ++ptr;
    return (uint32_t)((uintptr_t)&_estack - (uintptr_t)ptr);
}

bool board_console_receive(uint8_t *byte)
{
    if (irq_receive) {
        uint8_t cursor = rx_read;
        if (cursor == rx_write) return false;
        __DMB();
        *byte = console_bytes[cursor];
        rx_read = (cursor + 1u) % RX_SIZE;
        return true;
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE)) {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
    }
    if (!__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE)) return false;
    *byte = (uint8_t)huart2.Instance->RDR;
    return true;
}
