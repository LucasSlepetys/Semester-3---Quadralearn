#ifndef TEST_ROM_GPIO_H
#define TEST_ROM_GPIO_H
#include <stdint.h>
void esp_rom_gpio_pad_select_gpio(uint32_t pin);
void esp_rom_gpio_connect_out_signal(uint32_t pin, uint32_t signal, bool invert, bool invert_enable);
#endif
