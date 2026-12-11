/*
 * AI VALIDATION ONLY: optional/removable IK and frame-calculation checks.
 * Compare independent CAD data, hand-calculated poses and FK/IK reconstruction.
 * Failures identify the calculation or contract that needs attention.
 * A pass does not establish servo accuracy, balance or physical commissioning.
 */
#include "coordinate_transform.h"
#include "inverse_kinematics.h"
#include "forward_kinematics.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks;
static const double PI = 3.14159265358979323846;
static const double IDENTITY[3][3] = {{1,0,0},{0,1,0},{0,0,1}};

static void check(int ok, const char *why)
{
    checks++;
    if (!ok) { fprintf(stderr, "FAIL: %s\n", why); exit(1); }
}

static void close_point(const double actual[3], const double expected[3], double tolerance, const char *why)
{
    for (int i = 0; i < 3; i++) check(isfinite(actual[i]) && fabs(actual[i]-expected[i]) <= tolerance, why);
}

static void unchanged(const double actual[3], const char *why)
{
    const double sentinel[3] = {7,8,9};
    check(memcmp(actual, sentinel, sizeof(sentinel)) == 0, why);
}

static LegGeometry simple_geometry(double upper, double lower)
{
    LegGeometry g = {};
    g.verified = 1;
    g.upper_link_length_m = upper;
    g.lower_link_length_m = lower;
    g.ball_radius_m = .02;
    memcpy(g.R_BH, IDENTITY, sizeof(g.R_BH));
    return g;
}

static void ik_failure(const LegGeometry *geometry, const double target[3], KinematicsResult expected, const char *why)
{
    double q[3] = {7,8,9};
    check(leg_inverse_kinematics(geometry,target,q) == expected, why);
    unchanged(q, "failed IK leaves all output angles unchanged");
}

static void transforms(void)
{
    //Known axes catch wrong signs, order and use of R instead of R^T.
    double R[3][3];
    check(body_rotation_matrix(0,0,0,R) == KINEMATICS_OK, "zero attitude builds a rotation");
    for (int i = 0; i < 3; i++) close_point(R[i],IDENTITY[i],1e-14,"zero attitude is identity");
    const double origin[3] = {0,0,0}, ex[3] = {1,0,0}, ey[3] = {0,1,0};
    const double minus_z[3] = {0,0,-1}, plus_z[3] = {0,0,1};
    double p[3];
    check(body_rotation_matrix(PI/2,0,0,R) == KINEMATICS_OK, "positive yaw rotation builds");
    check(point_body_to_world(ex,origin,R,p) == KINEMATICS_OK, "yaw rotates a point");
    close_point(p,ey,1e-14,"positive yaw turns body +x toward world +y");
    check(body_rotation_matrix(0,PI/2,0,R) == KINEMATICS_OK, "positive pitch builds");
    check(point_body_to_world(ex,origin,R,p) == KINEMATICS_OK, "pitch rotates a point");
    close_point(p,minus_z,1e-14,"positive pitch lowers forward +x");
    check(body_rotation_matrix(0,0,PI/2,R) == KINEMATICS_OK, "positive roll builds");
    check(point_body_to_world(ey,origin,R,p) == KINEMATICS_OK, "roll rotates a point");
    close_point(p,plus_z,1e-14,"positive roll raises left +y");
    check(body_rotation_matrix(PI/2,0,PI/2,R) == KINEMATICS_OK, "combined rotation builds");
    const double expected[3][3] = {{0,0,1},{1,0,0},{0,1,0}};
    for (int i = 0; i < 3; i++) close_point(R[i],expected[i],1e-14,"combined attitude uses Rz Ry Rx order");

    const double b[3] = {1,2,3}, c_W[3] = {1,3,3};
    check(body_rotation_matrix(PI/2,0,0,R) == KINEMATICS_OK, "known pose rotation builds");
    check(point_world_to_body(c_W,b,R,p) == KINEMATICS_OK, "translated world target converts");
    close_point(p,ex,1e-14,"subtract b before rotating world point into body");
    check(point_body_to_world(p,b,R,p) == KINEMATICS_OK, "B to W allows output to reuse point buffer");
    close_point(p,c_W,1e-14,"in-place reverse transform is complete");
    check(point_world_to_body(p,b,R,p) == KINEMATICS_OK, "W to B allows output to reuse point buffer");
    close_point(p,ex,1e-14,"in-place forward transform is complete");

    //Multiple attitudes/translations test the reusable point conversion, not gait.
    for (int i = -4; i <= 4; i++) for (int j = -3; j <= 3; j++) {
        double body[3] = {.03*i,-.04*j,.16};
        double point[3] = {.12+.01*j,-.08+.02*i,-.15};
        double world[3], back[3];
        check(body_rotation_matrix(.31*i,.11*j,-.09*i,R) == KINEMATICS_OK,"sample rotation builds");
        check(point_body_to_world(point,body,R,world) == KINEMATICS_OK,"sample B to W works");
        check(point_world_to_body(world,body,R,back) == KINEMATICS_OK,"sample W to B works");
        close_point(back,point,1e-13,"frame round trip preserves the original point");
    }
    puts("PASS: rotation signs/order, translations and frame round trips.");
}

static void transform_failures(void)
{
    //Malformed rotations must not silently scale, reflect or shear a target.
    const double point[3] = {.1,.2,.3}, origin[3] = {0,0,0};
    double R[3][3], out[3] = {7,8,9};
    memcpy(R,IDENTITY,sizeof(R)); R[2][2] = -1;
    check(point_world_to_body(point,origin,R,out) == KINEMATICS_INVALID_INPUT,"reflection is not a proper rotation");
    unchanged(out,"reflection failure preserves output");
    memcpy(R,IDENTITY,sizeof(R)); R[0][1] = 1e-5;
    check(point_body_to_world(point,origin,R,out) == KINEMATICS_INVALID_INPUT,"shear is not a rotation");
    unchanged(out,"shear failure preserves output");
    memcpy(R,IDENTITY,sizeof(R)); R[0][0] = 2;
    check(point_world_to_body(point,origin,R,out) == KINEMATICS_INVALID_INPUT,"scale is not a rotation");
    R[0][0] = NAN;
    check(point_body_to_world(point,origin,R,out) == KINEMATICS_INVALID_INPUT,"nonfinite matrix rejected");
    unchanged(out,"invalid matrix preserves output");
    double invalid[3] = {NAN,0,0};
    check(point_world_to_body(invalid,origin,IDENTITY,out) == KINEMATICS_INVALID_INPUT,"nonfinite world point rejected");
    check(point_body_to_world(point,invalid,IDENTITY,out) == KINEMATICS_INVALID_INPUT,"nonfinite body origin rejected");
    check(point_world_to_body(NULL,origin,IDENTITY,out) == KINEMATICS_INVALID_INPUT,"null world point rejected");
    check(point_body_to_world(point,NULL,IDENTITY,out) == KINEMATICS_INVALID_INPUT,"null body origin rejected");
    check(point_world_to_body(point,origin,NULL,out) == KINEMATICS_INVALID_INPUT,"null rotation rejected");
    check(point_body_to_world(point,origin,IDENTITY,NULL) == KINEMATICS_INVALID_INPUT,"null output rejected");
    unchanged(out,"invalid transform inputs preserve output");

    double before[3][3]; memcpy(before,R,sizeof(R));
    check(body_rotation_matrix(INFINITY,0,0,R) == KINEMATICS_INVALID_INPUT,"invalid Euler input rejected");
    check(memcmp(R,before,sizeof(R)) == 0,"rotation failure preserves whole output matrix");
    check(body_rotation_matrix(0,0,0,NULL) == KINEMATICS_INVALID_INPUT,"null rotation output rejected");
    const double huge[3] = {DBL_MAX,0,0}, negative[3] = {-DBL_MAX,0,0};
    check(point_world_to_body(huge,negative,IDENTITY,out) == KINEMATICS_NUMERICAL_ERROR,"finite subtraction overflow reported");
    check(point_body_to_world(huge,huge,IDENTITY,out) == KINEMATICS_NUMERICAL_ERROR,"finite addition overflow reported");
    unchanged(out,"numerical transform failure preserves output");
    puts("PASS: bad input/matrix and arithmetic failures return reasons without overwriting outputs.");
}

static void foot_reference(void)
{
    //Radius belongs along W +z, and is added once even with a tilted body.
    const double p_W[3] = {.1,-.2,.03}, expected[3] = {.1,-.2,.05};
    const double b_W[3] = {.02,-.03,.15};
    double c_W[3], c_B[3], back[3], R[3][3];
    check(foot_bottom_to_center_world(p_W,.02,c_W) == KINEMATICS_OK,"swinging ball bottom converts to centre");
    close_point(c_W,expected,1e-14,"radius changes only world z");
    check(body_rotation_matrix(.3,.2,-.4,R) == KINEMATICS_OK,"tilted pose rotation builds");
    check(point_world_to_body(c_W,b_W,R,c_B) == KINEMATICS_OK,"centre converts into tilted body frame");
    check(point_body_to_world(c_B,b_W,R,back) == KINEMATICS_OK,"centre returns to world frame");
    close_point(back,expected,1e-14,"generic point transforms do not add another radius");
    double inplace[3] = {.1,-.2,.03};
    check(foot_bottom_to_center_world(inplace,.02,inplace) == KINEMATICS_OK,"bottom/centre can reuse its point buffer");
    close_point(inplace,expected,1e-14,"in-place radius conversion is complete");

    double out[3] = {7,8,9};
    check(foot_bottom_to_center_world(p_W,0,out) == KINEMATICS_INVALID_INPUT,"zero radius rejected");
    check(foot_bottom_to_center_world(p_W,-.02,out) == KINEMATICS_INVALID_INPUT,"negative radius rejected");
    check(foot_bottom_to_center_world(p_W,NAN,out) == KINEMATICS_INVALID_INPUT,"nonfinite radius rejected");
    check(foot_bottom_to_center_world(NULL,.02,out) == KINEMATICS_INVALID_INPUT,"null bottom rejected");
    check(foot_bottom_to_center_world(p_W,.02,NULL) == KINEMATICS_INVALID_INPUT,"null centre output rejected");
    const double huge[3] = {0,0,DBL_MAX};
    check(foot_bottom_to_center_world(huge,DBL_MAX,out) == KINEMATICS_NUMERICAL_ERROR,"centre overflow is a numerical error");
    unchanged(out,"failed bottom/centre conversion preserves output");
    puts("PASS: foot bottom/centre convention, world-up radius and invalid radius handling.");
}

static void cad_and_reconstruction(void)
{
    //These foot centres were measured independently in Fusion, not made by this IK.
    check(ROBOT_CAD_CHECK_POSE.available,"independent CAD reference is available");
    for (int leg = 0; leg < LEG_COUNT; leg++) {
        const LegGeometry *g = &ROBOT_GEOMETRY.leg[leg];
        double q[3], rebuilt[3];
        check(leg_inverse_kinematics(g,ROBOT_CAD_CHECK_POSE.foot_center_B_m[leg],q) == KINEMATICS_OK,"CAD ball centre solves on selected branch");
        close_point(q,ROBOT_CAD_CHECK_POSE.model_angles.q_rad[leg],1e-8,"IK matches independent CAD mathematical angles");
        check(leg_foot_position(g,q,rebuilt),"existing FK accepts IK result");
        close_point(rebuilt,ROBOT_CAD_CHECK_POSE.foot_center_B_m[leg],1e-10,"IK result reconstructs CAD ball centre");
    }

    //Known signed offsets + a nonidentity R_BH catch hidden symmetry assumptions.
    LegGeometry g = simple_geometry(.1,.2);
    g.hip_position_B_m[0]=1; g.hip_position_B_m[1]=2; g.hip_position_B_m[2]=3;
    g.hip_roll_to_pitch_M_m[0]=.01; g.hip_roll_to_pitch_M_m[1]=.02; g.hip_roll_to_pitch_M_m[2]=-.03;
    g.upper_lateral_offset_m=.004; g.lower_lateral_offset_m=-.006;
    const double R[3][3] = {{0,-1,0},{1,0,0},{0,0,1}};
    memcpy(g.R_BH,R,sizeof(R));
    const double target[3] = {.87,2.21,3.018}, expected[3] = {PI/2,0,PI/2};
    double q[3];
    check(leg_inverse_kinematics(&g,target,q) == KINEMATICS_OK,"nonidentity hip frame and signed offsets solve");
    close_point(q,expected,1e-12,"hand-calculated target returns the expected angles");

    int poses = 0;
    for (int leg = 0; leg < LEG_COUNT; leg++) for (int a = 0; a < 5; a++)
        for (int p = 0; p < 5; p++) for (int k = 0; k < 5; k++) {
            double given[3] = {-.6+.3*a,-1.0+.3*p,.3+.3*k};
            double centre[3], solved[3], rebuilt[3];
            check(leg_foot_position(&ROBOT_GEOMETRY.leg[leg],given,centre),"sweep FK produces a centre");
            check(leg_inverse_kinematics(&ROBOT_GEOMETRY.leg[leg],centre,solved) == KINEMATICS_OK,"sweep centre solves");
            close_point(solved,given,1e-10,"selected-branch FK/IK recovers angles");
            check(leg_foot_position(&ROBOT_GEOMETRY.leg[leg],solved,rebuilt),"sweep solution reconstructs");
            close_point(rebuilt,centre,1e-11,"selected-branch result reaches target centre");
            poses++;
        }
    printf("PASS: independent CAD poses, nonidentity hip frame and %d selected-branch poses.\n", poses);
}

static void reach_and_boundaries(void)
{
    //A defined straight solution remains allowed; no hidden operational margin.
    LegGeometry g = simple_geometry(.1,.2);
    double q[3], reconstructed[3];
    double target[3] = {0,0,-.3};
    check(leg_inverse_kinematics(&g,target,q) == KINEMATICS_OK,"straight outer boundary is allowed");
    check(fabs(q[1]) < 1e-7 && fabs(q[2]) < 1e-7,"straight angles are zero within roundoff");
    check(leg_foot_position(&g,q,reconstructed),"straight solution reconstructs");
    close_point(reconstructed,target,1e-8,"straight boundary reaches requested point");
    target[2] = -nextafter(.1+.2,INFINITY);
    check(leg_inverse_kinematics(&g,target,q) == KINEMATICS_OK,"one-ULP outer-boundary roundoff is tolerated");
    target[2] = -.300001;
    ik_failure(&g,target,KINEMATICS_UNREACHABLE,"genuinely too-far target rejected, not clamped");
    target[2] = -.099999;
    ik_failure(&g,target,KINEMATICS_UNREACHABLE,"genuinely too-close target rejected");
    target[2] = -.1;
    check(leg_inverse_kinematics(&g,target,q) == KINEMATICS_OK,"defined unequal-link inner boundary is allowed");
    check(leg_foot_position(&g,q,reconstructed),"inner boundary reconstructs");
    close_point(reconstructed,target,1e-8,"inner boundary reaches requested point");

    g = simple_geometry(.1,.1);
    g.hip_roll_to_pitch_M_m[1] = .03;
    g.hip_roll_to_pitch_M_m[2] = -.04;
    target[0]=.1; target[1]=.03; target[2]=0;
    check(leg_inverse_kinematics(&g,target,q) == KINEMATICS_OK,"r=0 with a defined roll direction is allowed");
    check(leg_foot_position(&g,q,reconstructed),"roll boundary reconstructs");
    close_point(reconstructed,target,1e-10,"roll boundary reaches target");
    target[1] = nextafter(.03,0);
    check(leg_inverse_kinematics(&g,target,q) == KINEMATICS_OK,"tiny negative r squared from roundoff is tolerated");
    target[1] = .02;
    ik_failure(&g,target,KINEMATICS_UNREACHABLE,"true lateral-roll reach failure rejected");

    g = simple_geometry(.1,.1);
    target[0]=.1; target[1]=0; target[2]=0;
    ik_failure(&g,target,KINEMATICS_SINGULAR,"zero roll radius cannot determine alpha");
    g.hip_roll_to_pitch_M_m[2] = -.05;
    target[0]=0; target[2]=-.05;
    ik_failure(&g,target,KINEMATICS_SINGULAR,"folded equal links at pitch origin cannot determine hip pitch");

    //IK is centre-based and independent of radius/calibration/installed limits.
    g = simple_geometry(.1,.1); g.ball_radius_m = NAN;
    target[0]=.1; target[1]=0; target[2]=-.1;
    check(leg_inverse_kinematics(&g,target,q) == KINEMATICS_OK,"centre-based IK does not require unused ball radius");
    double inplace[3] = {.1,0,-.1};
    check(leg_inverse_kinematics(&g,inplace,inplace) == KINEMATICS_OK,"IK publishes after reading full target");
    close_point(inplace,q,1e-14,"in-place IK gives the same complete angle result");
    puts("PASS: reachable boundaries, tiny roundoff, unreachable targets and undefined angles.");
}

static void ik_bad_inputs(void)
{
    //Every failure must preserve previous output and return a useful category.
    LegGeometry g = simple_geometry(.1,.1);
    const double target[3] = {.1,0,-.1};
    ik_failure(NULL,target,KINEMATICS_INVALID_INPUT,"missing geometry pointer is invalid input");
    ik_failure(&g,NULL,KINEMATICS_INVALID_INPUT,"missing centre pointer rejected");
    check(leg_inverse_kinematics(&g,target,NULL) == KINEMATICS_INVALID_INPUT,"missing angle output rejected");
    const double invalid[3] = {NAN,0,-.1};
    ik_failure(&g,invalid,KINEMATICS_INVALID_INPUT,"nonfinite centre rejected");
    g.verified=0; ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"unverified geometry rejected");
    g=simple_geometry(0,.1); ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"zero upper link rejected");
    g=simple_geometry(.1,-.1); ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"negative lower link rejected");
    g=simple_geometry(.1,.1); g.hip_position_B_m[1]=INFINITY;
    ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"invalid hip origin rejected");
    g=simple_geometry(.1,.1); g.hip_roll_to_pitch_M_m[2]=NAN;
    ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"invalid d rejected");
    g=simple_geometry(.1,.1); g.lower_lateral_offset_m=NAN;
    ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"invalid lateral offset rejected");
    g=simple_geometry(.1,.1); g.R_BH[2][2]=-1;
    ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"reflected hip frame rejected");
    g=simple_geometry(.1,.1); g.R_BH[0][1]=.001;
    ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"nonorthogonal hip frame rejected");
    g=simple_geometry(.1,.1); g.R_BH[1][1]=NAN;
    ik_failure(&g,target,KINEMATICS_INVALID_GEOMETRY,"nonfinite hip rotation rejected");
    g=simple_geometry(.1,.1);
    const double huge[3] = {DBL_MAX,DBL_MAX,DBL_MAX};
    ik_failure(&g,huge,KINEMATICS_NUMERICAL_ERROR,"finite overflowing target reports numerical failure");
    g=simple_geometry(DBL_MAX,DBL_MAX);
    ik_failure(&g,target,KINEMATICS_NUMERICAL_ERROR,"finite overflowing link arithmetic reports numerical failure");
    puts("PASS: IK input/geometry checks and numerical errors preserve previous outputs.");
}

int main(void)
{
    check(KINEMATICS_OK == 0,"new shared result uses OK=0, unlike legacy FK int success");
    transforms(); transform_failures(); foot_reference();
    cad_and_reconstruction(); reach_and_boundaries(); ik_bad_inputs();
    printf("AI HOST PASS: %d IK/transform checks. No hardware, upload or PWM.\n",checks);
    return 0;
}
