/*
 * Application for live feedback and whole-leg HOME / OTHER capture.
 * The bench entry point calls initialize once, then update repeatedly.
 * Uses shared Feedback and Communication; no PWM or locomotion.
 */
#ifndef QUADRALEARN_ENDPOINT_CAPTURE_APP_H
#define QUADRALEARN_ENDPOINT_CAPTURE_APP_H

/** Start UART and Feedback, then load the configured endpoints into capture RAM. */
void endpoint_capture_app_initialize(void);

/** Service sampling, capture and PC messages once, without waiting between samples. */
void endpoint_capture_app_update(void);

#endif
