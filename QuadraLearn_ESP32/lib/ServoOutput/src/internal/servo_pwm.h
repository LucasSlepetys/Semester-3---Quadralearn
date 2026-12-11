/* Private ESP32-S3 MCPWM boundary; host tests replace the hardware APIs. */
#ifndef QUADRALEARN_SERVO_PWM_H
#define QUADRALEARN_SERVO_PWM_H
#include "servo_output.h"

int servo_pwm_initialize(const int gpio[LEG_COUNT][JOINT_COUNT], unsigned int frequency_hz);
int servo_pwm_pin_usable(int n);
int servo_pwm_prepare(int n, unsigned int pulse_us, uint64_t now_us);
int servo_pwm_ready(int n, uint64_t now_us);
int servo_pwm_enable(int n);
int servo_pwm_write(int n, unsigned int pulse_us);
void servo_pwm_cancel_preparation(void);
void servo_pwm_begin_disable(uint64_t now_us);
void servo_pwm_update(uint64_t now_us);
int servo_pwm_disabling(void);
PwmChannelState servo_pwm_state(int n);
#endif
