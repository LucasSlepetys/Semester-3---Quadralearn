/**
 * @file communication.h
 * @brief Bounded UART line transport, reused by the bench and future normal app.
 * Diagram: 10 PC/ESP32 link; 11 shared Communication.
 * It moves complete JSON lines; application code decides what commands mean.
 * Production and optional trial adapters interpret requests in request_router.
 */
#ifndef QUADRALEARN_COMMUNICATION_H
#define QUADRALEARN_COMMUNICATION_H
#include <stddef.h>
#include <stdint.h>

/* Fixed message storage, not robot movement limits. One message queued at a time. */
#define COMMUNICATION_RX_CAPACITY 1024
#define COMMUNICATION_TX_CAPACITY 6144

#ifdef __cplusplus
extern "C" {
#endif
/** Configure the USB-to-UART Serial port; no waiting for a PC connection. */
void communication_initialize(uint32_t baud);
/** Service a bounded number of RX/TX bytes; never wait for a complete message. */
void communication_update(void);
/** Copy one cached line. Return 1, 0 if none, or -1 for an oversized line. */
int communication_get_line(char *out, size_t capacity);
/** Queue one line without blocking. Returns 0 if busy / oversized. Adds newline. */
int communication_queue_line(const char *line);
int communication_can_send(void);
#ifdef __cplusplus
}
#endif

/* Agreed wire format: one JSON object per line, terminated by a newline.
 * Request: version, type, id, module, command, params.
 * Reply:   version, type, id, module, accepted, code (plus optional details/status).
 * Status:  version, type, module, status; no request ID for automatic status.
 *
 * version = 1; module = "locomotion" for this service.
 * Commands: set_posture, select_gait, set_motion, prepare, confirm_on_floor,
 *           start, stop, disable_pwm, get_status.
 * Posture params: height_m, roll_rad, pitch_rad. Gait: gait = "crawl" initially.
 * Motion params: forward_m_s, yaw_rate_rad_s. Other commands use params = {}.
 * now_us is added from the ESP32 clock, not received as a movement parameter.
 *
 * get_status returns one correlated reply containing status. Request IDs correlate
 * results; they do not imply deduplication or automatic replay after reconnection.
 * Calibration uses module="calibration"; its command handling stays in src/bench/.
 * UART0 via the USB bridge leaves GPIO19/20 available to Feedback.
 */

#endif
