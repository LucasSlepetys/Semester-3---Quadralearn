/**
 * @file luna_servo_hw.h
 * @brief Narrow hardware abstraction for pan-servo LEDC PWM and calibrated ADC feedback.
 *
 * On ESP32-S3, implemented with ESP-IDF driver/ledc.h (50 Hz, 14-bit, low-speed mode)
 * and driver/adc.h + esp_adc_cal.h (matching feedback_adc.cpp). Never uses MCPWM,
 * ESP32Servo, or Arduino analogRead*.
 * On host PC unit tests, replaced by mock_luna_hw.cpp.
 */
#ifndef QUADRALEARN_LUNA_SERVO_HW_H
#define QUADRALEARN_LUNA_SERVO_HW_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configure pan-servo LEDC PWM output and calibrated ADC potentiometer input.
 * Sets initial PWM output to initial_pwm_us (clamped to [500, 2500] us).
 * @return 1 on success, 0 on invalid parameters or hardware configuration error.
 */
int luna_servo_hw_init(int pwm_gpio,
                       int ledc_channel,
                       int ledc_timer,
                       int pot_gpio,
                       uint32_t initial_pwm_us);

/**
 * @brief Stop LEDC PWM output (idle LOW) and mark pan-servo hardware uninitialized.
 * Does not power down the shared ADC peripheral owned alongside Feedback.
 */
void luna_servo_hw_deinit(void);

/**
 * @brief Update pan-servo PWM pulse width [us], clamped to [500, 2500] us.
 * @return 1 on success, 0 if uninitialized or LEDC driver call failed.
 */
int luna_servo_hw_write_pwm_us(uint32_t pulse_us);

/**
 * @brief Perform one non-blocking calibrated ADC read of the pan-servo potentiometer.
 * @param out_voltage_v Receives calibrated voltage [V].
 * @return 1 on success, 0 if uninitialized, pointer is NULL, or ADC read failed.
 */
int luna_servo_hw_read_pot_v(float *out_voltage_v);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_LUNA_SERVO_HW_H */
