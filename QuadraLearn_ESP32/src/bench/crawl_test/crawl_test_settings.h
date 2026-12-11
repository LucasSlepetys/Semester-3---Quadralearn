/* Experiment bounds only; walking/support defaults stay in locomotion_settings.cpp. */
#ifndef QUADRALEARN_CRAWL_TEST_SETTINGS_H
#define QUADRALEARN_CRAWL_TEST_SETTINGS_H
//Default finite experiment; 0 time means the cycle count ends it.
static const unsigned CRAWL_TEST_DEFAULT_CYCLES=1, CRAWL_TEST_MAX_CYCLES=100;
//If nonzero, elapsed time requests zero motion; the current landing may finish later [s].
static const double CRAWL_TEST_MAX_DURATION_S=1800;
#endif
