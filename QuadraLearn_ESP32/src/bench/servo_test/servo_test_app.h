/* Supported-robot PWM bench. Calibration and the robot application are separate. */
#ifndef QUADRALEARN_SERVO_TEST_APP_H
#define QUADRALEARN_SERVO_TEST_APP_H
//Prepare shared configuration, feedback, UART and disabled outputs.
void servo_test_app_initialize(void);
//Advance requests, feedback, the selected small ramp and output deadlines.
void servo_test_app_update(void);
#endif
