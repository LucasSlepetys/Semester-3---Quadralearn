/* Display-only settings. ADC settings stay in Configuration/hardware_settings.cpp. */
#ifndef QUADRALEARN_VISUALIZATION_SETTINGS_H
#define QUADRALEARN_VISUALIZATION_SETTINGS_H
#include <stdint.h>

//USB-to-UART speed; matches the shared PC serial helper.
static const uint32_t VISUALIZATION_UART_BAUD = 115200;
//Send up to ten display frames per second; this does not change ADC sampling.
static const uint64_t VISUALIZATION_DISPLAY_PERIOD_US = 100000;
//Maximum age of each averaged q used by this display, measured on the ESP32.
static const uint64_t VISUALIZATION_MAX_FEEDBACK_AGE_US = 250000;
//PC marks the last drawing NOT LIVE if telemetry stops arriving for this long.
static const uint64_t VISUALIZATION_STREAM_TIMEOUT_US = 1000000;
#endif
