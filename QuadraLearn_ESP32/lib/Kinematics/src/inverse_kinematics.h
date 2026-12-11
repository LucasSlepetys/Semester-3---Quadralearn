/** Shared IK: ball centre in B -> mathematical joint angles (diagram 13D-13F).
 * Uses the same geometry and conventions as FK; no sensor or output dependency.
 * The fixed branch is downward-unrolled with positive relative knee angle.
 */
#ifndef QUADRALEARN_INVERSE_KINEMATICS_H
#define QUADRALEARN_INVERSE_KINEMATICS_H
#include "kinematics_types.h"
#include "robot_geometry.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Solve q={alpha,theta_1,theta_2} [rad] from a ball centre in chassis frame B [m].
 * Checks numeric geometry/reach, including R_BH on each call; no initialization.
 * No installed-limit clamp or branch search. Output is unchanged on failure.
 * Ball radius is not used here: the input is already the centre, not the bottom.
 */
KinematicsResult leg_inverse_kinematics(const LegGeometry *geometry,
                                       const double foot_center_body_m[3],
                                       double out_joint_angles_rad[JOINT_COUNT]);

#ifdef __cplusplus
}
#endif
#endif
