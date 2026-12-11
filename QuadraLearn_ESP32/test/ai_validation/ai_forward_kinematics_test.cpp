/*
 * AI VALIDATION ONLY: isolated FK software checks, removable with this folder.
 * Compare against independent CAD points and simple hand-calculated poses.
 * A pass establishes code/frame consistency, not physical servo accuracy.
 */
#include "forward_kinematics.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks;
static void check(int ok, const char *why)
{
    checks++;
    if (!ok) { fprintf(stderr, "FAIL: %s\n", why); exit(1); }
}
static void point(const double a[3], const double b[3], const char *why)
{
    for (int i = 0; i < 3; i++) check(isfinite(a[i]) && fabs(a[i]-b[i]) < 1e-8, why);
}
static LegGeometry simple_geometry(void)
{
    LegGeometry g = {};
    g.verified = 1;
    g.upper_link_length_m = .1;
    g.lower_link_length_m = .2;
    for (int i = 0; i < 3; i++) g.R_BH[i][i] = 1;
    return g;
}
int main(void)
{
    //An independent CAD measurement must match every point on all four legs.
    check(ROBOT_CAD_CHECK_POSE.available, "CAD reference pose is available");
    for (int l = 0; l < LEG_COUNT; l++) {
        LegPointsBody p;
        double foot[3];
        const double *q = ROBOT_CAD_CHECK_POSE.model_angles.q_rad[l];
        check(leg_forward_kinematics(&ROBOT_GEOMETRY.leg[l], q, &p), "CAD geometry and angles produce FK");
        point(p.H, ROBOT_GEOMETRY.leg[l].hip_position_B_m, "H equals the measured hip origin");
        point(p.P, ROBOT_CAD_CHECK_POSE.hip_pitch_position_B_m[l], "P matches independent CAD position");
        point(p.K, ROBOT_CAD_CHECK_POSE.knee_position_B_m[l], "K matches independent CAD position");
        point(p.F, ROBOT_CAD_CHECK_POSE.foot_center_B_m[l], "F matches CAD ball centre, not bottom");
        check(leg_foot_position(&ROBOT_GEOMETRY.leg[l], q, foot), "foot-only function accepts the same inputs");
        point(foot, ROBOT_CAD_CHECK_POSE.foot_center_B_m[l], "foot-only output also matches CAD");
    }
    puts("PASS: all four legs match independently recorded CAD P/K/F coordinates.");

    //These simple poses catch sign, relative-knee and frame-transpose mistakes.
    const double half_pi = 1.57079632679489661923;
    LegGeometry g = simple_geometry();
    double q[3] = {0, 0, 0};
    LegPointsBody p;
    check(leg_forward_kinematics(&g, q, &p), "straight pose works");
    const double down[3] = {0, 0, -.3}; point(p.F, down, "zero angles point down -z");
    q[1] = q[2] = half_pi;
    check(leg_forward_kinematics(&g, q, &p), "folded pose works");
    const double folded[3] = {.1, 0, .2}; point(p.F, folded, "lower link uses theta_1 + theta_2");

    q[0] = half_pi; q[1] = 0; q[2] = half_pi;
    g.hip_position_B_m[0] = 1; g.hip_position_B_m[1] = 2; g.hip_position_B_m[2] = 3;
    g.hip_roll_to_pitch_M_m[0] = .01; g.hip_roll_to_pitch_M_m[1] = .02; g.hip_roll_to_pitch_M_m[2] = -.03;
    g.upper_lateral_offset_m = .004; g.lower_lateral_offset_m = -.006;
    g.R_BH[0][0] = 0; g.R_BH[0][1] = -1; g.R_BH[1][0] = 1; g.R_BH[1][1] = 0;
    check(leg_forward_kinematics(&g, q, &p), "hip roll and a non-identity R_BH work together");
    const double P[3] = {.97, 2.01, 3.02}, K[3] = {.87, 2.01, 3.024}, F[3] = {.87, 2.21, 3.018};
    point(p.P, P, "d rotates with hip roll"); point(p.K, K, "signed a1 and body rotation match hand calculation");
    point(p.F, F, "signed a2 and translation match hand calculation");

    LegPointsBody previous = p;
    g.verified = 0;
    check(!leg_forward_kinematics(&g, q, &p) && memcmp(&p, &previous, sizeof(p)) == 0, "unverified geometry cannot overwrite a result");
    g = simple_geometry();
    q[0] = NAN;
    check(!leg_forward_kinematics(&g, q, &p), "invalid angle rejected");
    q[0] = 0; g.R_BH[0][0] = NAN;
    check(!leg_forward_kinematics(&g, q, &p), "unknown rotation rejected");
    g = simple_geometry(); g.upper_link_length_m = 0;
    check(!leg_forward_kinematics(&g, q, &p), "missing link length rejected");
    check(!leg_forward_kinematics(NULL, q, &p) && !leg_forward_kinematics(&g, NULL, &p)
        && !leg_forward_kinematics(&g, q, NULL), "null inputs/outputs handled");
    double foot[3] = {7, 8, 9};
    check(!leg_foot_position(&g, q, foot) && foot[0] == 7 && foot[1] == 8 && foot[2] == 9,
        "foot-only failure preserves the previous result");
    puts("PASS: signs, relative knee, rotations, offsets and invalid inputs.");
    printf("AI HOST PASS: %d FK checks. No hardware or PWM.\n", checks);
    return 0;
}
