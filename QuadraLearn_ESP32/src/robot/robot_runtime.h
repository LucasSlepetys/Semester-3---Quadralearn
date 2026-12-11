/** Shared robot application coordination; call from the main loop only. */
#ifndef QUADRALEARN_ROBOT_RUNTIME_H
#define QUADRALEARN_ROBOT_RUNTIME_H

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize once at startup. Sensor readiness and movement requests come later. */
void robot_runtime_initialize(void);

/** Advance services without waiting. Call every loop pass; keeps heartbeat checks. */
void robot_runtime_update(void);

#ifdef __cplusplus
}
#endif
#endif
