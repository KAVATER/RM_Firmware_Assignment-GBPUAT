/* hal_gpio.h */
#ifndef HAL_GPIO_H
#define HAL_GPIO_H

#include <stdint.h>

typedef enum {
    HAL_GPIO_LOW = 0U,
    HAL_GPIO_HIGH = 1U
} hal_gpio_state_t;

void hal_gpio_init(void);
void hal_gpio_write(uint8_t pin_id, hal_gpio_state_t state);
void hal_gpio_toggle(uint8_t pin_id);

#endif /* HAL_GPIO_H */