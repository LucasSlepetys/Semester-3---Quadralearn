/*
 * ESP32-S3 RX-only UART adapter for TF-Luna via ESP-IDF driver/uart.h.
 * Owns UART_NUM_1 only; rejects UART0 (RPi link) and UART2 (BNO085 IMU).
 * Zero timeout reads, no blocking loops, no Arduino HardwareSerial.
 */
#include "tf_luna_uart.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "soc/soc_caps.h"
#include <string.h>

static const int TF_LUNA_RX_BUFFER_BYTES = 512;

static uart_port_t g_port = UART_NUM_1;
static int g_installed = 0;

int tf_luna_uart_init(int uart_num, int rx_gpio, uint32_t baud_rate)
{
    if (g_installed) {
        uart_driver_delete(g_port);
        g_installed = 0;
    }

    /* Strictly enforce UART_NUM_1 so UART0 (RPi) and UART2 (IMU) can never be touched. */
    if (uart_num != (int)UART_NUM_1) {
        return 0;
    }
    if (baud_rate == 0U || baud_rate > (uint32_t)SOC_UART_BITRATE_MAX) {
        return 0;
    }
    if (rx_gpio < 0 || rx_gpio >= (int)GPIO_NUM_MAX || !GPIO_IS_VALID_GPIO((gpio_num_t)rx_gpio)) {
        return 0;
    }

    uart_port_t port = (uart_port_t)uart_num;
    if (uart_is_driver_installed(port)) {
        return 0;
    }

    uart_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.baud_rate = (int)baud_rate;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_APB;

    if (uart_param_config(port, &cfg) != ESP_OK) {
        return 0;
    }
    if (uart_set_pin(port, UART_PIN_NO_CHANGE, rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        return 0;
    }
    if (uart_driver_install(port, TF_LUNA_RX_BUFFER_BYTES, 0, 0, NULL, 0) != ESP_OK) {
        return 0;
    }

    /* Deliver 9-byte frames promptly instead of waiting for default hardware FIFO full threshold. */
    uart_set_rx_full_threshold(port, 9);
    uart_set_rx_timeout(port, 2);

    g_port = port;
    g_installed = 1;
    return 1;
}

void tf_luna_uart_deinit(void)
{
    if (g_installed) {
        uart_driver_delete(g_port);
        g_installed = 0;
    }
}

uint32_t tf_luna_uart_read(uint8_t *out_buf, uint32_t max_bytes)
{
    if (!g_installed || out_buf == NULL || max_bytes == 0U) {
        return 0U;
    }
    int n = uart_read_bytes(g_port, out_buf, max_bytes, 0);
    if (n <= 0) {
        return 0U;
    }
    return (uint32_t)n;
}
