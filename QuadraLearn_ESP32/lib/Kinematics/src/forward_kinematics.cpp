/*
 * Reconstruct a leg using the same link vectors as the desktop equations.
 * First find P/K/F in unrolled M, then apply hip roll and the fixed H-to-B frame.
 * The result is reusable by locomotion, other modules and the visualization bench.
 * Only geometry and mathematical angles are used; no hardware is accessed.
 */
#include "forward_kinematics.h"
#include <math.h>
#include <stddef.h>

static int inputs_available(const LegGeometry *g, const double q[JOINT_COUNT])
{
    if (g == NULL || q == NULL || !g->verified) return 0;
    if (!isfinite(g->upper_link_length_m) || g->upper_link_length_m <= 0
        || !isfinite(g->lower_link_length_m) || g->lower_link_length_m <= 0
        || !isfinite(g->upper_lateral_offset_m) || !isfinite(g->lower_lateral_offset_m)) return 0;
    for (int i = 0; i < 3; i++) {
        if (!isfinite(q[i]) || !isfinite(g->hip_position_B_m[i])
            || !isfinite(g->hip_roll_to_pitch_M_m[i])) return 0;
        for (int j = 0; j < 3; j++) if (!isfinite(g->R_BH[i][j])) return 0;
    }
    return 1;
}

static int point_to_body(const LegGeometry *g, const double R_x[3][3],
                         const double X_M[3], double X_B[3])
{
    double X_H[3];
    for (int row = 0; row < 3; row++) {
        //X_H = R_x(alpha) * X_M.
        X_H[row] = R_x[row][0] * X_M[0] + R_x[row][1] * X_M[1] + R_x[row][2] * X_M[2];
    }
    for (int row = 0; row < 3; row++) {
        //X_B = h_B + R_BH * X_H.
        X_B[row] = g->hip_position_B_m[row] + g->R_BH[row][0] * X_H[0]
                 + g->R_BH[row][1] * X_H[1] + g->R_BH[row][2] * X_H[2];
        if (!isfinite(X_B[row])) return 0;
    }
    return 1;
}

int leg_forward_kinematics(const LegGeometry *geometry,
                          const double q_rad[JOINT_COUNT], LegPointsBody *out)
{
    if (out == NULL || !inputs_available(geometry, q_rad)) return 0;
    double alpha = q_rad[JOINT_HIP_ROLL];
    double theta_1 = q_rad[JOINT_HIP_PITCH];
    double theta_2 = q_rad[JOINT_KNEE_PITCH];
    double L1 = geometry->upper_link_length_m;
    double L2 = geometry->lower_link_length_m;
    double a1 = geometry->upper_lateral_offset_m;
    double a2 = geometry->lower_lateral_offset_m;
    const double *d = geometry->hip_roll_to_pitch_M_m;

    //Link vectors before hip roll; the lower-link angle is theta_1 + theta_2.
    double l1[3] = {L1 * sin(theta_1), a1, -L1 * cos(theta_1)};
    double l2[3] = {L2 * sin(theta_1 + theta_2), a2, -L2 * cos(theta_1 + theta_2)};
    double K_M[3], F_M[3];
    for (int i = 0; i < 3; i++) {
        K_M[i] = d[i] + l1[i]; //P_M = d; K_M = d + l1.
        F_M[i] = K_M[i] + l2[i]; //F_M = d + l1 + l2.
    }
    double c = cos(alpha), s = sin(alpha);
    double R_x[3][3] = {{1, 0, 0}, {0, c, -s}, {0, s, c}};

    LegPointsBody points;
    for (int i = 0; i < 3; i++) points.H[i] = geometry->hip_position_B_m[i];
    if (!point_to_body(geometry, R_x, d, points.P)
        || !point_to_body(geometry, R_x, K_M, points.K)
        || !point_to_body(geometry, R_x, F_M, points.F)) return 0;
    *out = points;
    return 1;
}

int leg_foot_position(const LegGeometry *geometry,
                     const double q_rad[JOINT_COUNT], double foot_B_m[3])
{
    if (foot_B_m == NULL) return 0;
    LegPointsBody points;
    if (!leg_forward_kinematics(geometry, q_rad, &points)) return 0;
    for (int i = 0; i < 3; i++) foot_B_m[i] = points.F[i];
    return 1;
}
