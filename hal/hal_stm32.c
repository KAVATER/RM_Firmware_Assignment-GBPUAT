/* hal_stm32.c */
#include "hal_gpio.h"
#include "hal_adc.h"
#include "hal_uart.h"
#include "hal_time.h"
#include "hal_platform.h"
#include "stm32f4xx_hal.h"

/* Onboard User LED (LD2) on NUCLEO-F401RE is PA5 */
#define NUCLEO_LED_PORT GPIOA
#define NUCLEO_LED_PIN  GPIO_PIN_5

void hal_gpio_init(void)
{
    GPIO_InitTypeDef gpio_init = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio_init.Pin = NUCLEO_LED_PIN;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(NUCLEO_LED_PORT, &gpio_init);

    HAL_GPIO_WritePin(NUCLEO_LED_PORT, NUCLEO_LED_PIN, GPIO_PIN_RESET);
}

void hal_gpio_write(uint8_t pin_id, hal_gpio_state_t state)
{
    if (pin_id == 0U) {
        HAL_GPIO_WritePin(NUCLEO_LED_PORT, NUCLEO_LED_PIN,
                          (state == HAL_GPIO_HIGH) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

void hal_gpio_toggle(uint8_t pin_id)
{
    if (pin_id == 0U) {
        HAL_GPIO_TogglePin(NUCLEO_LED_PORT, NUCLEO_LED_PIN);
    }
}

void hal_adc_init(void)
{
    /* Hardware ADC peripheral initialization placeholder */
}

bool hal_adc_read(uint16_t *out_counts)
{
    if (out_counts != NULL) {
        *out_counts = 0U;
    }
    return false;
}

void hal_uart_init(uint32_t baud)
{
    (void)baud;
}

bool hal_uart_rx(uint8_t *out_byte)
{
    (void)out_byte;
    return false;
}

uint16_t hal_uart_tx(const uint8_t *buf, uint16_t len)
{
    (void)buf;
    return len;
}

uint32_t hal_time_sec(void)
{
    return HAL_GetTick() / 1000U;
}

uint32_t hal_time_us(void)
{
    return HAL_GetTick() * 1000U;
}

bool hal_platform_init(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return (HAL_Init() == HAL_OK);
}

void hal_platform_step(void)
{
    __WFI();
}

bool hal_platform_is_done(void)
{
    return false;
}

void hal_platform_shutdown(void)
{
    /* Embedded target runs continuously */
}

void hal_log_event(int32_t t_s, const char *event, const char *from_str,
                   const char *to_str, const char *value_str)
{
    (void)t_s;
    (void)event;
    (void)from_str;
    (void)to_str;
    (void)value_str;
}
