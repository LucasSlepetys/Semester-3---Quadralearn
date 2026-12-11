/*
 * ESP32-only UART access. UART2 is separate from the PC's USB/UART connection.
 * Reads use zero timeout; TX writes directly into available hardware FIFO space.
 * The application owns this port; do not also use Serial2 on the same UART.
 * No reset GPIO or servo output is configured here.
 */
#include "imu_port.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static uart_port_t port = UART_NUM_2;
static QueueHandle_t events;
static int installed;

//Configure the owned UART once; allocate buffers without waiting for a sensor reply.
int imu_port_initialize(const ImuSettings *s)
{
    if (installed) { uart_driver_delete(port); installed = 0; events = NULL; }
    port = (uart_port_t)s->uart_port;
    if (uart_is_driver_installed(port)) return 0;
    uart_config_t config = {};
    config.baud_rate = s->baud_rate;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_APB;
    if (uart_param_config(port, &config) != ESP_OK ||
        uart_set_pin(port, s->tx_gpio, s->rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
        return 0;
    if (uart_driver_install(port, s->rx_buffer_bytes, 0, 16, &events, 0) != ESP_OK) return 0;
    installed = 1;
    uart_set_rx_timeout(port, 2);
    return 1;
}

//Return only a byte already buffered by the driver.
int imu_port_read_byte(void)
{
    uint8_t value;
    return installed && uart_read_bytes(port, &value, 1, 0) == 1 ? value : -1;
}

//uart_tx_chars never waits for transmission or a free buffer.
int imu_port_write_byte(uint8_t value)
{
    return installed && uart_tx_chars(port, (const char *)&value, 1) == 1;
}

unsigned int imu_port_rx_pending(void)
{
    size_t bytes = 0;
    if (installed) uart_get_buffered_data_len(port, &bytes);
    return (unsigned int)bytes;
}

//Inspect only a few event records; normal UART_DATA events require no action here.
unsigned int imu_port_take_errors(void)
{
    uart_event_t event;
    unsigned int errors = 0;
    for (int i = 0; i < 4 && events && xQueueReceive(events, &event, 0); i++)
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR) errors++;
    return errors;
}

uint64_t imu_port_clock_us(void) { return (uint64_t)esp_timer_get_time(); }
