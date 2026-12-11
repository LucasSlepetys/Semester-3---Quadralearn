/*
 * Entry point for bench tests and calibration.
 * PlatformIO selects capture, leg visualization, IMU or supported-robot PWM bench.
 * Each application has its own initialize/update pair. Only servo_test uses PWM.
 */
#include <Arduino.h>
#if defined(QUADRALEARN_SERVO_TEST)
#include "servo_test/servo_test_app.h"
#elif defined(QUADRALEARN_IMU_TEST)
#include "imu_test/imu_test_app.h"
#elif defined(QUADRALEARN_LEG_VISUALIZATION)
#include "leg_visualization/leg_visualization_app.h"
#else
#include "endpoint_capture/endpoint_capture_app.h"
#endif

void setup(void)
{
#if defined(QUADRALEARN_SERVO_TEST)
    servo_test_app_initialize();
#elif defined(QUADRALEARN_IMU_TEST)
    imu_test_app_initialize();
#elif defined(QUADRALEARN_LEG_VISUALIZATION)
    leg_visualization_app_initialize();
#else
    endpoint_capture_app_initialize();
#endif
}

void loop(void)
{
#if defined(QUADRALEARN_SERVO_TEST)
    servo_test_app_update();
#elif defined(QUADRALEARN_IMU_TEST)
    imu_test_app_update();
#elif defined(QUADRALEARN_LEG_VISUALIZATION)
    leg_visualization_app_update();
#else
    endpoint_capture_app_update();
#endif
}
