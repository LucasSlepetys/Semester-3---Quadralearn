/** Shared point/frame conversions (diagram 13D-13F); metres and radians.
 * W is the planned world frame, B the chassis frame; vectors are columns.
 * Calls have no state or hardware access. Outputs stay unchanged on failure.
 */
#ifndef QUADRALEARN_COORDINATE_TRANSFORM_H
#define QUADRALEARN_COORDINATE_TRANSFORM_H
#include "kinematics_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Build R_WB = Rz(yaw) Ry(pitch) Rx(roll), mapping B -> W.
 * The caller supplies the attitude; this function does not read the IMU.
 */
KinematicsResult body_rotation_matrix(double yaw_rad, double pitch_rad, double roll_rad,
                                      double out_body_to_world_rotation[3][3]);

/** Express the same point in B: X_B = R_WB^T (X_W - b_W).
 * Requires a proper rotation. No ball radius is added; point type is preserved.
 */
KinematicsResult point_world_to_body(const double point_world_m[3],
                                    const double body_position_world_m[3],
                                    const double body_to_world_rotation[3][3],
                                    double out_point_body_m[3]);

/** Express the same point in W: X_W = b_W + R_WB X_B.
 * Requires a proper rotation; supplied pose accuracy belongs to the caller.
 */
KinematicsResult point_body_to_world(const double point_body_m[3],
                                    const double body_position_world_m[3],
                                    const double body_to_world_rotation[3][3],
                                    double out_point_world_m[3]);

/** Ball bottom -> centre in W: c_W = p_W + [0,0,r_b]^T; requires r_b > 0.
 * Flat-ground/spherical-foot model; a swinging bottom need not touch the floor.
 */
KinematicsResult foot_bottom_to_center_world(const double foot_bottom_world_m[3],
                                            double ball_radius_m,
                                            double out_foot_center_world_m[3]);

#ifdef __cplusplus
}
#endif
#endif
