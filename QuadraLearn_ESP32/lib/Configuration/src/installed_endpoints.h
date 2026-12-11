/**
 * Installed HOME / OTHER voltages, separate from the individual servo tables.
 * The bench exports the matching definition for installed_endpoints.cpp.
 * Future mapping and command limits reuse these records; capture does not move motors.
 * Diagram: 10, saved endpoints; 11, shared Configuration.
 */
#ifndef QUADRALEARN_INSTALLED_ENDPOINTS_H
#define QUADRALEARN_INSTALLED_ENDPOINTS_H
#include "robot_types.h"

typedef struct {
    int recorded;       /**< 0 means unknown, even if voltage_V happens to be zero. */
    double voltage_V;   /**< Filtered voltage at the installed physical stop. */
} InstalledEndpoint;

typedef struct {
    const char *servo_id; /**< Identity when captured; reject reuse after a servo change. */
    InstalledEndpoint home;
    InstalledEndpoint other;
} InstalledJointEndpoints;

#ifdef __cplusplus
extern "C" {
#endif
extern const InstalledJointEndpoints ROBOT_INSTALLED_ENDPOINTS[LEG_COUNT][JOINT_COUNT];
#ifdef __cplusplus
}
#endif
#endif
