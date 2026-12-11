/* Bench display choices only. Acquisition settings stay in hardware_settings.cpp. */
#ifndef QUADRALEARN_IMU_TEST_SETTINGS_H
#define QUADRALEARN_IMU_TEST_SETTINGS_H
#include <stdint.h>
const uint32_t IMU_TEST_UART_BAUD=115200; //PC USB-to-UART connection, separate from IMU UART2.
const uint64_t IMU_TEST_DISPLAY_PERIOD_US=250000; //PC refresh; does not change sensor rate.
const uint64_t IMU_TEST_STREAM_TIMEOUT_US=2000000; //PC marks an interrupted status stream stale.
const uint64_t IMU_TEST_FRESHNESS_US=200000; //Display-only freshness; each robot consumer chooses its own.
const int IMU_TEST_FEEDBACK_AT_START=0; //Enable all-joint ADC sampling from the PC for combined timing.
#endif
