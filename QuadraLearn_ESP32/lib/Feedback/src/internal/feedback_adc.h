/* Private hardware boundary. AI host tests replace these functions, not Feedback. */
#ifndef QUADRALEARN_FEEDBACK_ADC_H
#define QUADRALEARN_FEEDBACK_ADC_H
#include "servo_feedback.h"

void feedback_adc_reset(void);
FeedbackProblem feedback_adc_configure(int gpio, const FeedbackSettings *settings);
int feedback_adc_read(int gpio, double *voltage_V, uint64_t *sampled_at_us);

#endif
