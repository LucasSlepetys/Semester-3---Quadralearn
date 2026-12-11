/* Test-only cycle/time limiter. No gait maths or PWM ownership. */
#ifndef QUADRALEARN_CRAWL_TEST_APP_H
#define QUADRALEARN_CRAWL_TEST_APP_H
#include <stdint.h>
#include <stdbool.h>
void crawl_test_app_initialize(void);
//Call after locomotion_update so the fourth touchdown is observed before another step.
void crawl_test_app_update(uint64_t now_us, bool link_healthy);
#endif
