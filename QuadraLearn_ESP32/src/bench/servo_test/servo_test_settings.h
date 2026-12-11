/* Bench-only choices. Robot pins, calibration and clearances stay in Configuration. */
#ifndef QUADRALEARN_SERVO_TEST_SETTINGS_H
#define QUADRALEARN_SERVO_TEST_SETTINGS_H
#include <stdint.h>

//Default movement of mathematical q; the UI reads this from the ESP32.
static const double SERVO_TEST_STEP_DEG=10.0;
//Largest single button request; smaller positive steps can be entered in Python.
static const double SERVO_TEST_MAX_STEP_DEG=10.0;
//Commanded ramp speed, not a measured physical servo capability.
static const double SERVO_TEST_SPEED_DEG_S=10.0;
//One bounded ramp increment when due; a late loop never catches up with a jump.
static const uint64_t SERVO_TEST_MOVE_PERIOD_US=20000;
//Maximum age of each averaged feedback angle when enabling hold.
static const uint64_t SERVO_TEST_FEEDBACK_MAX_AGE_US=200000;
//Without PC requests for this long: cancel remaining movement and keep PWM holding.
static const uint64_t SERVO_TEST_PC_TIMEOUT_US=2000000;
//Python sends this lightweight heartbeat; reconnecting never resumes a movement.
static const uint64_t SERVO_TEST_HEARTBEAT_US=500000;
//Telemetry only; does not determine ADC sampling or PWM repetition rate.
static const uint64_t SERVO_TEST_STATUS_US=500000;
#endif
