/*
 * Solve the original alpha, theta_1 and theta_2 equations for one leg.
 * Convert B -> H using this leg's shared geometry, then undo hip roll.
 * Report invalid inputs, reach or undefined angles without changing the output.
 * Joint clearances and stop/PWM decisions remain outside this mathematical module.
 */
#include "inverse_kinematics.h"
#include "internal/kinematics_checks.h"

//Only dimensions used by centre-based IK are required; radius is handled upstream.
static int geometry_is_usable(const LegGeometry *geometry)
{
    return geometry != NULL && geometry->verified
        && isfinite(geometry->upper_link_length_m) && geometry->upper_link_length_m > 0
        && isfinite(geometry->lower_link_length_m) && geometry->lower_link_length_m > 0
        && isfinite(geometry->upper_lateral_offset_m) && isfinite(geometry->lower_lateral_offset_m)
        && kinematics_vector_is_finite(geometry->hip_position_B_m)
        && kinematics_vector_is_finite(geometry->hip_roll_to_pitch_M_m)
        && kinematics_rotation_is_valid(geometry->R_BH);
}

//Calculate all three angles into temporary storage; publish only on success.
KinematicsResult leg_inverse_kinematics(const LegGeometry *geometry,
                                       const double foot_center_body_m[3],
                                       double out_joint_angles_rad[JOINT_COUNT])
{
    if (geometry == NULL || out_joint_angles_rad == NULL
        || !kinematics_vector_is_finite(foot_center_body_m)) return KINEMATICS_INVALID_INPUT;
    if (!geometry_is_usable(geometry)) return KINEMATICS_INVALID_GEOMETRY;

    const double *c_B = foot_center_body_m, *h_B = geometry->hip_position_B_m;
    const double (*R_BH)[3] = geometry->R_BH;
    const double *d = geometry->hip_roll_to_pitch_M_m;
    double L1 = geometry->upper_link_length_m, L2 = geometry->lower_link_length_m;
    double a1 = geometry->upper_lateral_offset_m, a2 = geometry->lower_lateral_offset_m;
    double c_H[3], delta_B[3];
    for (int i = 0; i < 3; i++) delta_B[i] = c_B[i] - h_B[i];
    if (!kinematics_vector_is_finite(delta_B)) return KINEMATICS_NUMERICAL_ERROR;
    //c_H = R_BH^T * (c_B - h_B).
    for (int i = 0; i < 3; i++) c_H[i] = R_BH[0][i]*delta_B[0] + R_BH[1][i]*delta_B[1] + R_BH[2][i]*delta_B[2];
    if (!kinematics_vector_is_finite(c_H)) return KINEMATICS_NUMERICAL_ERROR;
    double x_H = c_H[0], y_H = c_H[1], z_H = c_H[2];
    double d_x = d[0], d_y = d[1], d_z = d[2];

    //r^2 = y_H^2 + z_H^2 - (d_y + a1 + a2)^2.
    double d_y_eff = d_y + a1 + a2;
    double rho_squared = y_H*y_H + z_H*z_H;
    double lateral_squared = d_y_eff*d_y_eff;
    double r_squared = rho_squared - lateral_squared;
    if (!isfinite(rho_squared) || !isfinite(lateral_squared) || !isfinite(r_squared)) return KINEMATICS_NUMERICAL_ERROR;
    double r_squared_tolerance = KINEMATICS_RELATIVE_ROUNDOFF * fmax(rho_squared, lateral_squared);
    if (r_squared < -r_squared_tolerance) return KINEMATICS_UNREACHABLE;
    if (rho_squared == 0) return KINEMATICS_SINGULAR;
    if (r_squared < 0) r_squared = 0; //Roundoff only, not a physical reach extension.
    double r = sqrt(r_squared);
    double alpha = atan2(y_H, -z_H) - atan2(d_y_eff, r);

    //c_M = [x_H, d_y_eff, -r]^T; subtract d to reach the pitch origin.
    double x_F = x_H - d_x, z_F = -r - d_z;
    double D = hypot(x_F, z_F);
    double max_D = L1 + L2, min_D = fabs(L1 - L2);
    if (!isfinite(D) || !isfinite(max_D)) return KINEMATICS_NUMERICAL_ERROR;
    double distance_tolerance = KINEMATICS_RELATIVE_ROUNDOFF * fmax(D, max_D);
    if (D < min_D - distance_tolerance || D > max_D + distance_tolerance) return KINEMATICS_UNREACHABLE;
    if (D <= KINEMATICS_RELATIVE_ROUNDOFF * fmax(L1, L2)) return KINEMATICS_SINGULAR;

    //cos(theta_2) = (D^2 - L1^2 - L2^2) / (2 L1 L2).
    double knee_denominator = 2*L1*L2, pitch_denominator = 2*L1*D;
    if (!isfinite(knee_denominator) || knee_denominator <= 0
        || !isfinite(pitch_denominator) || pitch_denominator <= 0) return KINEMATICS_NUMERICAL_ERROR;
    double u = (D*D - L1*L1 - L2*L2) / knee_denominator;
    if (!kinematics_unit_cosine(&u)) return KINEMATICS_NUMERICAL_ERROR;
    double theta_2 = acos(u); //Keep the positive-knee branch.

    //theta_1 = gamma - b_triangle, using the same triangle as the desktop.
    double gamma = atan2(x_F, -z_F);
    double v = (L1*L1 + D*D - L2*L2) / pitch_denominator;
    if (!kinematics_unit_cosine(&v)) return KINEMATICS_NUMERICAL_ERROR;
    double b_triangle = acos(v);
    double theta_1 = gamma - b_triangle;
    double q[JOINT_COUNT] = {alpha, theta_1, theta_2};
    if (!kinematics_vector_is_finite(q)) return KINEMATICS_NUMERICAL_ERROR;
    for (int i = 0; i < JOINT_COUNT; i++) out_joint_angles_rad[i] = q[i];
    return KINEMATICS_OK;
}
