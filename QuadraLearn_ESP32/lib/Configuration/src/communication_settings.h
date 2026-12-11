/** Normal PC/Pi link settings. Existing bench settings remain separate. */
#ifndef QUADRALEARN_COMMUNICATION_SETTINGS_H
#define QUADRALEARN_COMMUNICATION_SETTINGS_H
#include <stdint.h>
typedef struct {
    uint32_t baud_rate;
    uint64_t heartbeat_interval_us;
    uint64_t heartbeat_timeout_us;
    uint64_t status_period_us;
} CommunicationSettings;
#ifdef __cplusplus
extern "C" {
#endif
extern const CommunicationSettings ROBOT_COMMUNICATION_SETTINGS;
#ifdef __cplusplus
}
#endif
#endif
