/*
 * Host PC hardware mock implementing tf_luna_uart.h and luna_servo_hw.h
 * for deterministic unit testing of luna_service.cpp without ESP32 hardware.
 */
#include "test_common.h"
#include "internal/luna_servo_hw.h"
#include "internal/tf_luna_uart.h"
#include <string.h>

#define MOCK_UART_BUF_CAP 2048U

static struct {
    int uart_initialized;
    int uart_init_fail;
    uint8_t uart_buf[MOCK_UART_BUF_CAP];
    uint32_t uart_head;
    uint32_t uart_count;
    uint32_t uart_last_max_read;

    int servo_initialized;
    int servo_init_fail;
    int servo_pwm_fail;
    int servo_pot_fail;
    float pot_v;
    uint32_t last_pwm_us;
    uint32_t pwm_write_count;
    uint32_t pot_read_count;
} g_mock;

void mock_luna_hw_reset(void)
{
    memset(&g_mock, 0, sizeof(g_mock));
    g_mock.pot_v = 1.65f; /* Default home voltage -> 0 rad */
}

void mock_uart_set_init_fail(int fail) { g_mock.uart_init_fail = fail ? 1 : 0; }
int mock_uart_is_initialized(void) { return g_mock.uart_initialized; }
uint32_t mock_uart_remaining_bytes(void) { return g_mock.uart_count; }
uint32_t mock_uart_last_max_read(void) { return g_mock.uart_last_max_read; }

void mock_uart_push_bytes(const uint8_t *data, uint32_t len)
{
    if (data == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < len && g_mock.uart_count < MOCK_UART_BUF_CAP; ++i) {
        uint32_t idx = (g_mock.uart_head + g_mock.uart_count) % MOCK_UART_BUF_CAP;
        g_mock.uart_buf[idx] = data[i];
        g_mock.uart_count++;
    }
}

void mock_uart_push_packet(uint16_t dist_cm, uint16_t strength, int corrupt_checksum)
{
    uint8_t pkt[9];
    test_make_tf_luna_packet(dist_cm, strength, corrupt_checksum, pkt);
    mock_uart_push_bytes(pkt, 9U);
}

void mock_servo_set_init_fail(int fail) { g_mock.servo_init_fail = fail ? 1 : 0; }
void mock_servo_set_pwm_fail(int fail) { g_mock.servo_pwm_fail = fail ? 1 : 0; }
void mock_servo_set_pot_fail(int fail) { g_mock.servo_pot_fail = fail ? 1 : 0; }
void mock_servo_set_pot_v(float voltage_v) { g_mock.pot_v = voltage_v; }
int mock_servo_is_initialized(void) { return g_mock.servo_initialized; }
uint32_t mock_servo_last_pwm_us(void) { return g_mock.last_pwm_us; }
uint32_t mock_servo_pwm_write_count(void) { return g_mock.pwm_write_count; }
uint32_t mock_servo_pot_read_count(void) { return g_mock.pot_read_count; }

/* ---- tf_luna_uart.h mock implementation ---- */

int tf_luna_uart_init(int uart_num, int rx_gpio, uint32_t baud_rate)
{
    if (g_mock.uart_init_fail || uart_num != 1 || rx_gpio < 0 || baud_rate == 0U) {
        g_mock.uart_initialized = 0;
        return 0;
    }
    g_mock.uart_initialized = 1;
    g_mock.uart_head = 0U;
    g_mock.uart_count = 0U;
    g_mock.uart_last_max_read = 0U;
    return 1;
}

void tf_luna_uart_deinit(void)
{
    g_mock.uart_initialized = 0;
}

uint32_t tf_luna_uart_read(uint8_t *out_buf, uint32_t max_bytes)
{
    if (!g_mock.uart_initialized || out_buf == NULL || max_bytes == 0U) {
        return 0U;
    }
    g_mock.uart_last_max_read = max_bytes;
    uint32_t n = (g_mock.uart_count < max_bytes) ? g_mock.uart_count : max_bytes;
    for (uint32_t i = 0U; i < n; ++i) {
        out_buf[i] = g_mock.uart_buf[g_mock.uart_head];
        g_mock.uart_head = (g_mock.uart_head + 1U) % MOCK_UART_BUF_CAP;
        g_mock.uart_count--;
    }
    return n;
}

/* ---- luna_servo_hw.h mock implementation ---- */

static uint32_t clamp_pwm(uint32_t pulse_us)
{
    if (pulse_us < 500U) {
        return 500U;
    }
    if (pulse_us > 2500U) {
        return 2500U;
    }
    return pulse_us;
}

int luna_servo_hw_init(int pwm_gpio,
                       int ledc_channel,
                       int ledc_timer,
                       int pot_gpio,
                       uint32_t initial_pwm_us)
{
    if (g_mock.servo_init_fail ||
        pwm_gpio < 0 || pot_gpio < 1 || pot_gpio > 20 || pwm_gpio == pot_gpio ||
        ledc_channel < 0 || ledc_channel >= 8 ||
        ledc_timer < 0 || ledc_timer >= 4) {
        g_mock.servo_initialized = 0;
        return 0;
    }
    g_mock.servo_initialized = 1;
    g_mock.last_pwm_us = clamp_pwm(initial_pwm_us);
    g_mock.pwm_write_count = 1U;
    g_mock.pot_read_count = 0U;
    return 1;
}

void luna_servo_hw_deinit(void)
{
    g_mock.servo_initialized = 0;
}

int luna_servo_hw_write_pwm_us(uint32_t pulse_us)
{
    if (!g_mock.servo_initialized || g_mock.servo_pwm_fail) {
        return 0;
    }
    g_mock.last_pwm_us = clamp_pwm(pulse_us);
    g_mock.pwm_write_count++;
    return 1;
}

int luna_servo_hw_read_pot_v(float *out_voltage_v)
{
    if (!g_mock.servo_initialized || out_voltage_v == NULL) {
        return 0;
    }
    g_mock.pot_read_count++;
    if (g_mock.servo_pot_fail) {
        return 0;
    }
    *out_voltage_v = g_mock.pot_v;
    return 1;
}
