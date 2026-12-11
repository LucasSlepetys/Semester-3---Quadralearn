/*
 * ESP32-S3 single-reading ADC adapter for the installed Arduino 2 / IDF 4 driver.
 * Uses driver status and factory ADC calibration; zero volts is not a read error.
 * Samples are timestamped on the ESP32 clock when acquisition returns.
 * No averaging, servo calibration, PWM or waiting between samples lives here.
 */
#include "feedback_adc.h"
#include "driver/adc.h"
#include "esp_adc_cal.h"
#include "esp_timer.h"
#include "soc/soc_caps.h"
#include <string.h>

#if !CONFIG_IDF_TARGET_ESP32S3
#error "This Feedback ADC adapter is for ESP32-S3."
#endif

typedef struct {
    int ready;
    int gpio;
    int unit;
    int channel;
    esp_adc_cal_characteristics_t calibration;
} AdcInput;

static AdcInput inputs[LEG_COUNT * JOINT_COUNT];
static unsigned int input_count;

void feedback_adc_reset(void)
{
    memset(inputs, 0, sizeof(inputs));
    input_count = 0; //Only our records; do not power down a shared ADC peripheral.
}

FeedbackProblem feedback_adc_configure(int gpio, const FeedbackSettings *settings)
{
    if (settings == NULL || settings->adc_resolution_bits != 12 || input_count >= LEG_COUNT * JOINT_COUNT) return FEEDBACK_PROBLEM_ADC_SETUP;
    adc_atten_t attenuation;
    switch (settings->adc_attenuation) {
        case FEEDBACK_ADC_ATTENUATION_0_DB: attenuation = ADC_ATTEN_DB_0; break;
        case FEEDBACK_ADC_ATTENUATION_2_5_DB: attenuation = ADC_ATTEN_DB_2_5; break;
        case FEEDBACK_ADC_ATTENUATION_6_DB: attenuation = ADC_ATTEN_DB_6; break;
        case FEEDBACK_ADC_ATTENUATION_12_DB: attenuation = ADC_ATTEN_DB_12; break;
        default: return FEEDBACK_PROBLEM_ADC_SETUP;
    }

    int selected_unit = 0;
    int selected_channel = 0;
    for (int unit = 1; unit <= SOC_ADC_PERIPH_NUM; unit++) {
        for (int channel = 0; channel < SOC_ADC_CHANNEL_NUM(unit - 1); channel++) {
            gpio_num_t pin;
            esp_err_t result = unit == 1 ? adc1_pad_get_io_num((adc1_channel_t)channel, &pin)
                                        : adc2_pad_get_io_num((adc2_channel_t)channel, &pin);
            if (result == ESP_OK && (int)pin == gpio) {
                selected_unit = unit;
                selected_channel = channel;
            }
        }
    }
    if (selected_unit == 0) return FEEDBACK_PROBLEM_INVALID_PIN;
    if (esp_adc_cal_check_efuse(ESP_ADC_CAL_VAL_EFUSE_TP_FIT) != ESP_OK) return FEEDBACK_PROBLEM_ADC_SETUP;

    esp_err_t result;
    if (selected_unit == 1) {
        result = adc1_config_width(ADC_WIDTH_BIT_12);
        if (result == ESP_OK) result = adc1_config_channel_atten((adc1_channel_t)selected_channel, attenuation);
    } else {
        result = adc2_config_channel_atten((adc2_channel_t)selected_channel, attenuation);
    }
    if (result != ESP_OK) return FEEDBACK_PROBLEM_ADC_SETUP;

    AdcInput *input = &inputs[input_count];
    //The default-reference argument is unused on S3; use its eFuse calibration.
    esp_adc_cal_value_t calibration_type = esp_adc_cal_characterize(
        (adc_unit_t)selected_unit, attenuation, ADC_WIDTH_BIT_12, 0, &input->calibration);
    if (calibration_type != ESP_ADC_CAL_VAL_EFUSE_TP_FIT) return FEEDBACK_PROBLEM_ADC_SETUP;
    input->gpio = gpio;
    input->unit = selected_unit;
    input->channel = selected_channel;
    input->ready = 1;
    input_count++;
    return FEEDBACK_PROBLEM_NONE;
}

int feedback_adc_read(int gpio, double *voltage_V, uint64_t *sampled_at_us)
{
    if (voltage_V == NULL || sampled_at_us == NULL) return 0;
    for (unsigned int i = 0; i < input_count; i++) {
        const AdcInput *input = &inputs[i];
        if (!input->ready || input->gpio != gpio) continue;
        int raw;
        esp_err_t result = ESP_OK;
        if (input->unit == 1) raw = adc1_get_raw((adc1_channel_t)input->channel);
        else result = adc2_get_raw((adc2_channel_t)input->channel, ADC_WIDTH_BIT_12, &raw);
        uint64_t time_us = (uint64_t)esp_timer_get_time();
        if (result != ESP_OK || raw < 0) return 0;
        *voltage_V = esp_adc_cal_raw_to_voltage((uint32_t)raw, &input->calibration) / 1000.0;
        *sampled_at_us = time_us;
        return 1;
    }
    return 0;
}
