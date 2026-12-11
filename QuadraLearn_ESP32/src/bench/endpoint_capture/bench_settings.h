/* Endpoint-capture timing choices. Shared ADC settings stay in hardware_settings.cpp. */
#ifndef QUADRALEARN_BENCH_SETTINGS_H
#define QUADRALEARN_BENCH_SETTINGS_H

//Maximum age of each newest sample when a preview is assembled.
#define BENCH_CAPTURE_MAX_AGE_US 100000ULL

//Maximum wait for a fresh preview, NOT a delay or an Accept deadline.
#define BENCH_PREVIEW_TIMEOUT_US 2000000ULL

//Desired live message interval; busy UART skips old telemetry instead of waiting.
#define BENCH_LIVE_PERIOD_US 100000ULL

//USB-to-UART bridge. Keep Python's baud rate equal to this value.
#define BENCH_UART_BAUD 115200U

#endif
