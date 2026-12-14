/**
 * @file tf_luna_uart.h
 * @brief Narrow hardware abstraction for RX-only TF-Luna UART access.
 *
 * On ESP32-S3, implemented with ESP-IDF driver/uart.h on UART_NUM_1 (never UART0 or UART2).
 * On host PC unit tests, replaced by mock_luna_hw.cpp.
 */
#ifndef QUADRALEARN_TF_LUNA_UART_H
#define QUADRALEARN_TF_LUNA_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configure RX-only UART peripheral (UART_NUM_1, 8N1, no flow control).
 * @return 1 on success, 0 on invalid parameters or driver installation error.
 */
int tf_luna_uart_init(int uart_num, int rx_gpio, uint32_t baud_rate);

/**
 * @brief Uninstall the UART driver if installed by this module.
 */
void tf_luna_uart_deinit(void);

/**
 * @brief Non-blocking bounded read of currently buffered UART RX bytes (zero timeout).
 * Reads at most max_bytes into out_buf. Returns number of bytes read (0..max_bytes).
 */
uint32_t tf_luna_uart_read(uint8_t *out_buf, uint32_t max_bytes);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_TF_LUNA_UART_H */
