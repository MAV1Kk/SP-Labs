#include "pressure_bus.h"
#include "main.h"
#include <stdbool.h>

#define SCL GPIO_PIN_8
#define SDA GPIO_PIN_9
#define HALF_PERIOD_US 5u
#define STRETCH_LIMIT_US 250u

static uint16_t stamp_us(void)
{
    return (uint16_t)TIM3->CNT;
}

static uint16_t elapsed_us(uint16_t since)
{
    return (uint16_t)(stamp_us() - since);
}

static void delay_half_period(void)
{
    uint16_t start = stamp_us();
    while (elapsed_us(start) < HALF_PERIOD_US) { }
}

static void set_line(uint16_t pin, GPIO_PinState state)
{
    uint32_t shift = pin == SCL ? 16u : 18u;
    uint32_t output = state == GPIO_PIN_RESET ? 1u : 0u;
    MODIFY_REG(GPIOB->MODER, 3u << shift, output << shift);
}

static bool line_high(uint16_t pin)
{
    return HAL_GPIO_ReadPin(GPIOB, pin) == GPIO_PIN_SET;
}

static bool release_clock(void)
{
    set_line(SCL, GPIO_PIN_SET);
#ifdef SEAL_QP
    if (!line_high(SCL)) return false;
#else
    uint16_t start = stamp_us();
    while (!line_high(SCL)) {
        if (elapsed_us(start) >= STRETCH_LIMIT_US) return false;
    }
#endif
    delay_half_period();
    return true;
}

static Bmp180Status start_transfer(void)
{
    set_line(SDA, GPIO_PIN_SET);
    delay_half_period();
    if (!release_clock() || !line_high(SDA)) return BMP180_TIMEOUT;
    set_line(SDA, GPIO_PIN_RESET);
    delay_half_period();
    set_line(SCL, GPIO_PIN_RESET);
    return BMP180_OK;
}

static Bmp180Status finish_transfer(Bmp180Status status)
{
    set_line(SCL, GPIO_PIN_RESET);
    set_line(SDA, GPIO_PIN_RESET);
    delay_half_period();
    bool clock_ok = release_clock();
    set_line(SDA, GPIO_PIN_SET);
    delay_half_period();
    return clock_ok ? status : BMP180_TIMEOUT;
}

static Bmp180Status pulse(GPIO_PinState state, bool *sample)
{
    set_line(SDA, state);
    delay_half_period();
    if (!release_clock()) return BMP180_TIMEOUT;
    *sample = line_high(SDA);
    set_line(SCL, GPIO_PIN_RESET);
    return BMP180_OK;
}

static Bmp180Status put_byte(uint8_t value)
{
    bool sampled;
    for (unsigned bit = 0; bit < 8u; ++bit) {
        GPIO_PinState level = (value & 0x80u) ? GPIO_PIN_SET : GPIO_PIN_RESET;
        Bmp180Status status = pulse(level, &sampled);
        if (status != BMP180_OK) return status;
        value <<= 1;
    }
    Bmp180Status status = pulse(GPIO_PIN_SET, &sampled);
    if (status != BMP180_OK) return status;
    return sampled ? BMP180_NACK : BMP180_OK;
}

static Bmp180Status get_byte(uint8_t *byte, bool last)
{
    uint8_t value = 0;
    bool sampled;
    for (unsigned bit = 0; bit < 8u; ++bit) {
        Bmp180Status status = pulse(GPIO_PIN_SET, &sampled);
        if (status != BMP180_OK) return status;
        value = (uint8_t)((value << 1) | sampled);
    }
    *byte = value;
    return pulse(last ? GPIO_PIN_SET : GPIO_PIN_RESET, &sampled);
}

static Bmp180Status select_register(uint8_t address, uint8_t reg)
{
    Bmp180Status status = start_transfer();
    if (status == BMP180_OK) status = put_byte((uint8_t)(address << 1));
    if (status == BMP180_OK) status = put_byte(reg);
    return status;
}

static Bmp180Status read_reg(void *context, uint8_t address, uint8_t reg, uint8_t *bytes, uint16_t count)
{
    (void)context;
    Bmp180Status status = select_register(address, reg);
    if (status == BMP180_OK) status = start_transfer();
    if (status == BMP180_OK) status = put_byte((uint8_t)((address << 1) | 1u));
    for (uint16_t i = 0; i < count && status == BMP180_OK; ++i) {
        status = get_byte(&bytes[i], i + 1u == count);
    }
    return finish_transfer(status);
}

static Bmp180Status write_reg(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    (void)context;
    Bmp180Status status = select_register(address, reg);
    if (status == BMP180_OK) status = put_byte(value);
    return finish_transfer(status);
}

Bmp180Bus pressure_bus_init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    TIM3->PSC = (HAL_RCC_GetPCLK1Freq() / 1000000u) - 1u;
    TIM3->ARR = UINT16_MAX;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 = TIM_CR1_CEN;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, SCL | SDA, GPIO_PIN_RESET);
    GPIO_InitTypeDef wiring = {0};
    wiring.Pin = SCL | SDA;
    wiring.Mode = GPIO_MODE_OUTPUT_OD;
    wiring.Pull = GPIO_PULLUP;
    wiring.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &wiring);
    /* The released lines are inputs. This also lets GPIO IDR observe the
       pull-up in the simulator while the output latch always stays low. */
    set_line(SCL, GPIO_PIN_SET);
    set_line(SDA, GPIO_PIN_SET);
    return (Bmp180Bus){.read = read_reg, .write = write_reg};
}
