/** Shared FK: mathematical angles -> one leg's points in body frame B.
 * Diagram tab 13. No Feedback, UART, joint-limit policy or hardware calls.
 */
#ifndef QUADRALEARN_FORWARD_KINEMATICS_H
#define QUADRALEARN_FORWARD_KINEMATICS_H
#include "robot_geometry.h"

/** All points are {x,y,z} in metres, relative to the chassis body origin B. */
typedef struct {
    double H[3]; /**< Hip-roll origin. */
    double P[3]; /**< Hip-pitch origin. */
    double K[3]; /**< Knee. */
    double F[3]; /**< Foot-ball centre, not the ground contact. */
} LegPointsBody;

#ifdef __cplusplus
extern "C" {
#endif
/** Reconstruct one leg from its geometry and q={alpha,theta_1,theta_2} [rad].
 * theta_2 is relative to the upper link. Returns 1 on success, 0 for unusable
 * inputs/results, leaving *out unchanged. Caller owns feedback freshness checks.
 * Geometry must describe verified frames, including a proper R_BH rotation.
 */
int leg_forward_kinematics(const LegGeometry *geometry,
                          const double q_rad[JOINT_COUNT], LegPointsBody *out);

/** Same calculation, returning only F_B [m]. No duplicated FK equations.
 * Returns 1 on success; returns 0 without changing foot_B_m on failure.
 */
int leg_foot_position(const LegGeometry *geometry,
                     const double q_rad[JOINT_COUNT], double foot_B_m[3]);
#ifdef __cplusplus
}
#endif
#endif
