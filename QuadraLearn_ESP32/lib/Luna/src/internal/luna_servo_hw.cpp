/*
 * ESP32-S3 pan-servo hardware adapter:
 *   - PWM via ESP-IDF driver/ledc.h (50 Hz, 14-bit low-speed mode; never touches MCPWM).
 *   - Potentiometer via ESP-IDF driver/adc.h + esp_adc_cal.h (matching feedback_adc.cpp).
 * Zero Arduino analogRead*, zero ESP32Servo, zero delay().
 */
#include "luna_servo_hw.h"
#include "driver/adc.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc_cal.h"
#include "soc/soc_caps.h"
#include <string.h>

#if !CONFIG_IDF_TARGET_ESP32S3
#error "This Luna servo hardware adapter is for ESP32-S3."
#endif

static const uint32_t LUNA_PWM_FREQ_HZ = 50U;
static const uint32_t LUNA_PWM_PERIOD_US = 20000U;
static const uint32_t LUNA_PWM_MIN_US = 500U;
static const uint32_t LUNA_PWM_MAX_US = 2500U;
static const uint32_t LUNA_LEDC_MAX_DUTY = (1U << 14); /* ESP32-S3 SOC_LEDC_TIMER_BIT_WIDE_NUM == 14 */

typedef struct {
    int ready;
    ledc_channel_t ledc_channel;
    ledc_timer_t ledc_timer;
    int adc_unit;
    int adc_channel;
    esp_adc_cal_characteristics_t adc_cal;
} LunaServoHwState;

static LunaServoHwState g_hw;

static uint32_t pulse_us_to_duty(uint32_t pulse_us)
{
    if (pulse_us < LUNA_PWM_MIN_US) {
        pulse_us = LUNA_PWM_MIN_US;
    } else if (pulse_us > LUNA_PWM_MAX_US) {
        pulse_us = LUNA_PWM_MAX_US;
    }
    return (uint32_t)((((uint64_t)pulse_us * (uint64_t)LUNA_LEDC_MAX_DUTY) + (LUNA_PWM_PERIOD_US / 2U)) /
                      (uint64_t)LUNA_PWM_PERIOD_US);
}

void luna_servo_hw_deinit(void)
{
    if (g_hw.ready) {
        (void)ledc_stop(LEDC_LOW_SPEED_MODE, g_hw.ledc_channel, 0U);
    }
    memset(&g_hw, 0, sizeof(g_hw));
}

int luna_servo_hw_init(int pwm_gpio,
                       int ledc_channel,
                       int ledc_timer,
                       int pot_gpio,
                       uint32_t initial_pwm_us)
{
    luna_servo_hw_deinit();

    if (pwm_gpio < 0 || pwm_gpio >= (int)GPIO_NUM_MAX || !GPIO_IS_VALID_OUTPUT_GPIO((gpio_num_t)pwm_gpio)) {
        return 0;
    }
    if (pot_gpio < 0 || pot_gpio >= (int)GPIO_NUM_MAX || pot_gpio == pwm_gpio) {
        return 0;
    }
    if (ledc_channel < 0 || ledc_channel >= (int)LEDC_CHANNEL_MAX) {
        return 0;
    }
    if (ledc_timer < 0 || ledc_timer >= (int)LEDC_TIMER_MAX) {
        return 0;
    }

    /* 1. Locate ADC unit/channel for pot_gpio and verify factory calibration (matching feedback_adc.cpp). */
    int selected_unit = 0;
    int selected_channel = 0;
    for (int unit = 1; unit <= SOC_ADC_PERIPH_NUM; ++unit) {
        for (int channel = 0; channel < SOC_ADC_CHANNEL_NUM(unit - 1); ++channel) {
            gpio_num_t pin = GPIO_NUM_NC;
            esp_err_t res = (unit == 1)
                                ? adc1_pad_get_io_num((adc1_channel_t)channel, &pin)
                                : adc2_pad_get_io_num((adc2_channel_t)channel, &pin);
            if (res == ESP_OK && (int)pin == pot_gpio) {
                selected_unit = unit;
                selected_channel = channel;
            }
        }
    }
    if (selected_unit == 0) {
        return 0;
    }
    if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_TP_FIT) != ESP_OK) {
        return 0;
    }

    esp_err_t adc_res = ESP_OK;
    if (selected_unit == 1) {
        adc_res = adc1_config_width(ADC_WIDTH_BIT_12);
        if (adc_res == ESP_OK) {
            adc_res = adc1_config_channel_atten((adc1_channel_t)selected_channel, ADC_ATTEN_DB_12);
        }
    } else {
        adc_res = adc2_config_channel_atten((adc2_channel_t)selected_channel, ADC_ATTEN_DB_12);
    }
    if (adc_res != ESP_OK) {
        return 0;
    }

    esp_adc_cal_value_t cal_type = esp_adc_cal_characterize(
        (adc_unit_t)selected_unit, ADC_ATTEN_DB_12, ADC_WIDTH_BIT_12, 0U, &g_hw.adc_cal);
    if (cal_type != ESP_ADC_CAL_VAL_EFUSE_TP_FIT) {
        return 0;
    }

    /* 2. Configure LEDC low-speed 50 Hz, 14-bit PWM timer and channel. */
    ledc_timer_config_t timer_cfg;
    memset(&timer_cfg, 0, sizeof(timer_cfg));
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution = LEDC_TIMER_14_BIT;
    timer_cfg.timer_num = (ledc_timer_t)ledc_timer;
    timer_cfg.freq_hz = LUNA_PWM_FREQ_HZ;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    if (ledc_timer_config(&timer_cfg) != ESP_OK) {
        return 0;
    }

    ledc_channel_config_t ch_cfg;
    memset(&ch_cfg, 0, sizeof(ch_cfg));
    ch_cfg.gpio_num = pwm_gpio;
    ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ch_cfg.channel = (ledc_channel_t)ledc_channel;
    ch_cfg.intr_type = LEDC_INTR_DISABLE;
    ch_cfg.timer_sel = (ledc_timer_t)ledc_timer;
    ch_cfg.duty = pulse_us_to_duty(initial_pwm_us);
    ch_cfg.hpoint = 0;
    ch_cfg.flags.output_invert = 0;
    if (ledc_channel_config(&ch_cfg) != ESP_OK) {
        return 0;
    }

    g_hw.ledc_channel = (ledc_channel_t)ledc_channel;
    g_hw.ledc_timer = (ledc_timer_t)ledc_timer;
    g_hw.adc_unit = selected_unit;
    g_hw.adc_channel = selected_channel;
    g_hw.ready = 1;
    return 1;
}

int luna_servo_hw_write_pwm_us(uint32_t pulse_us)
{
    if (!g_hw.ready) {
        return 0;
    }
    uint32_t duty = pulse_us_to_duty(pulse_us);
    if (ledc_set_duty(LEDC_LOW_SPEED_MODE, g_hw.ledc_channel, duty) != ESP_OK) {
        return 0;
    }
    if (ledc_update_duty(LEDC_LOW_SPEED_MODE, g_hw.ledc_channel) != ESP_OK) {
        return 0;
    }
    return 1;
}

int luna_servo_hw_read_pot_v(float *out_voltage_v)
{
    if (!g_hw.ready || out_voltage_v == NULL) {
        return 0;
    }
    int raw = -1;
    esp_err_t res = ESP_OK;
    if (g_hw.adc_unit == 1) {
        raw = adc1_get_raw((adc1_channel_t)g_hw.adc_channel);
    } else {
        res = adc2_get_raw((adc2_channel_t)g_hw.adc_channel, ADC_WIDTH_BIT_12, &raw);
    }
    if (res != ESP_OK || raw < 0) {
        return 0;
    }
    uint32_t mv = esp_adc_cal_raw_to_voltage((uint32_t)raw, &g_hw.adc_cal);
    *out_voltage_v = (float)((double)mv / 1000.0);
    return 1;
}
