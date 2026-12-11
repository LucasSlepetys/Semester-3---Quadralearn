/*
 * Convert points between W and B and account for the foot-ball radius.
 * Public arguments describe their frames; local symbols match the equations.
 * Each call calculates a temporary result before publishing the complete output.
 * No sensors, elapsed-time state, joint-limit policy or PWM are used.
 */
#include "coordinate_transform.h"
#include "internal/kinematics_checks.h"

//Build the same yaw-pitch-roll rotation used by the desktop model.
KinematicsResult body_rotation_matrix(double yaw_rad, double pitch_rad, double roll_rad,
                                      double out_body_to_world_rotation[3][3])
{
    if (out_body_to_world_rotation == NULL || !isfinite(yaw_rad)
        || !isfinite(pitch_rad) || !isfinite(roll_rad)) return KINEMATICS_INVALID_INPUT;
    double c_y = cos(yaw_rad), s_y = sin(yaw_rad);
    double c_p = cos(pitch_rad), s_p = sin(pitch_rad);
    double c_r = cos(roll_rad), s_r = sin(roll_rad);

    //R_WB = Rz(yaw) * Ry(pitch) * Rx(roll).
    double R_WB[3][3] = {
        {c_y*c_p, c_y*s_p*s_r - s_y*c_r, c_y*s_p*c_r + s_y*s_r},
        {s_y*c_p, s_y*s_p*s_r + c_y*c_r, s_y*s_p*c_r - c_y*s_r},
        {-s_p, c_p*s_r, c_p*c_r}
    };
    for (int i = 0; i < 3; i++) if (!kinematics_vector_is_finite(R_WB[i])) return KINEMATICS_NUMERICAL_ERROR;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) out_body_to_world_rotation[i][j] = R_WB[i][j];
    return KINEMATICS_OK;
}

//Change coordinates W -> B; the point remains a centre, bottom or other point.
KinematicsResult point_world_to_body(const double point_world_m[3],
                                    const double body_position_world_m[3],
                                    const double body_to_world_rotation[3][3],
                                    double out_point_body_m[3])
{
    if (out_point_body_m == NULL || !kinematics_vector_is_finite(point_world_m)
        || !kinematics_vector_is_finite(body_position_world_m)
        || !kinematics_rotation_is_valid(body_to_world_rotation)) return KINEMATICS_INVALID_INPUT;
    const double *X_W = point_world_m, *b_W = body_position_world_m;
    const double (*R_WB)[3] = body_to_world_rotation;
    double d_W[3], X_B[3];
    for (int i = 0; i < 3; i++) d_W[i] = X_W[i] - b_W[i];
    if (!kinematics_vector_is_finite(d_W)) return KINEMATICS_NUMERICAL_ERROR;
    //X_B = R_WB^T * (X_W - b_W).
    for (int i = 0; i < 3; i++) X_B[i] = R_WB[0][i]*d_W[0] + R_WB[1][i]*d_W[1] + R_WB[2][i]*d_W[2];
    if (!kinematics_vector_is_finite(X_B)) return KINEMATICS_NUMERICAL_ERROR;
    for (int i = 0; i < 3; i++) out_point_body_m[i] = X_B[i];
    return KINEMATICS_OK;
}

//Change coordinates B -> W using the supplied pose, without estimating it.
KinematicsResult point_body_to_world(const double point_body_m[3],
                                    const double body_position_world_m[3],
                                    const double body_to_world_rotation[3][3],
                                    double out_point_world_m[3])
{
    if (out_point_world_m == NULL || !kinematics_vector_is_finite(point_body_m)
        || !kinematics_vector_is_finite(body_position_world_m)
        || !kinematics_rotation_is_valid(body_to_world_rotation)) return KINEMATICS_INVALID_INPUT;
    const double *X_B = point_body_m, *b_W = body_position_world_m;
    const double (*R_WB)[3] = body_to_world_rotation;
    double X_W[3];
    //X_W = b_W + R_WB * X_B.
    for (int i = 0; i < 3; i++) X_W[i] = b_W[i] + R_WB[i][0]*X_B[0] + R_WB[i][1]*X_B[1] + R_WB[i][2]*X_B[2];
    if (!kinematics_vector_is_finite(X_W)) return KINEMATICS_NUMERICAL_ERROR;
    for (int i = 0; i < 3; i++) out_point_world_m[i] = X_W[i];
    return KINEMATICS_OK;
}

//Add the unloaded ball radius along world +z, including during swing.
KinematicsResult foot_bottom_to_center_world(const double foot_bottom_world_m[3],
                                            double ball_radius_m,
                                            double out_foot_center_world_m[3])
{
    if (out_foot_center_world_m == NULL || !kinematics_vector_is_finite(foot_bottom_world_m)
        || !isfinite(ball_radius_m) || ball_radius_m <= 0) return KINEMATICS_INVALID_INPUT;
    const double *p_W = foot_bottom_world_m;
    double r_b = ball_radius_m;
    //c_W = p_W + [0, 0, r_b]^T.
    double c_W[3] = {p_W[0], p_W[1], p_W[2] + r_b};
    if (!kinematics_vector_is_finite(c_W)) return KINEMATICS_NUMERICAL_ERROR;
    for (int i = 0; i < 3; i++) out_foot_center_world_m[i] = c_W[i];
    return KINEMATICS_OK;
}
