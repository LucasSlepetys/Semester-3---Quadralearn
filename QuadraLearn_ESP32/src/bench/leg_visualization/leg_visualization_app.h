/** Bench-only application: measured angles -> shared FK -> PC display. No PWM. */
#ifndef QUADRALEARN_LEG_VISUALIZATION_APP_H
#define QUADRALEARN_LEG_VISUALIZATION_APP_H
#ifdef __cplusplus
extern "C" {
#endif
/** Prepare installed mapping, Feedback and UART once at startup. */
void leg_visualization_app_initialize(void);
/** Service acquisition/link without waiting; send the selected leg at display rate. */
void leg_visualization_app_update(void);
#ifdef __cplusplus
}
#endif
#endif
