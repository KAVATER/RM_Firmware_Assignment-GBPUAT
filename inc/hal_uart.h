/* hal_uart.h */
#ifndef HAL_UART_H
#define HAL_UART_H

#include <stdint.h>
#include <stdbool.h>

void hal_uart_init(uint32_t baud);
/* Non-blocking: returns true if a byte was read into *out_byte */
bool hal_uart_rx(uint8_t *out_byte);
/* Writes len bytes; returns number of bytes queued/sent */
uint16_t hal_uart_tx(const uint8_t *buf, uint16_t len);

#endif /* HAL_UART_H */