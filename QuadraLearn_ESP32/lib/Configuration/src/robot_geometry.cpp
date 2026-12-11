/*
 * Geometry measured read-only from Fusion on 2026-12-05; frames in robot_geometry.h.
 * HOME geometry was checked against the separate assembled nominal standing pose.
 * Values are metres/radians. CAD verification does not replace physical calibration.
 * CoM uses the existing Fusion marker; measured mass and IMU axes remain unknown.
 * This file stores data only: it does not command a pose or enable any motors.
 */
#include "robot_geometry.h"
#include <math.h>

const RobotGeometry ROBOT_GEOMETRY = {
    "Assembly_chassis_v2 v42; Chassis_v2 v27; right leg v61; left leg v23; inspected 2026-12-05",
    "Inspected rear-hole placement: same-side hip spacing 219 mm; individual origins stored below.",
    1, //body_frame_verified. B is the chassis shell + four Split_lock bounding-box centre.
    {0.062000000000, 0.147500000000, 0.023250000000}, //body_origin_C_m.
    { //R_BC: +x_B = +y_C; +y_B = -x_C; +z_B = +z_C.
        {0.000000000000, 1.000000000000, 0.000000000000},
        {-1.000000000000, 0.000000000000, 0.000000000000},
        {0.000000000000, 0.000000000000, 1.000000000000},
    },
    { //Chassis drawing envelope; equipment mounts are outside this box.
        1, //verified.
        {-0.151500000000, -0.066000000000, -0.024250000000}, //min_B_m.
        {0.151500000000, 0.066000000000, 0.024250000000}  //max_B_m.
    },
    { //Leg order: FL, FR, RL, RR. Each R_BH is identity in this assembly.
        { //FL.
            1, //verified in CAD.
            {0.147000000000, 0.094904733709, -0.010791640723}, //h_B: body origin -> hip roll.
            {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}, //R_BH.
            {-0.023750000000, 0.016500000000, -0.010000000000}, //d: roll -> pitch, with roll undone.
            0.075813393704, //L1: upper link, projected in x_M-z_M.
            0.061591401264, //L2: lower link to ball centre, projected in x_M-z_M.
            0.006597000000, //a1: upper-link signed lateral offset.
            0.024000000000, //a2: lower-link signed lateral offset.
            0.019500000000 //ball_radius_m: unloaded sphere.
        },
        { //FR.
            1, //verified in CAD.
            {0.146000000000, -0.094904733709, -0.010791640723}, //h_B: body origin -> hip roll.
            {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}, //R_BH.
            {-0.021750000000, -0.017500000000, -0.010000000000}, //d: roll -> pitch, with roll undone.
            0.075813393704, //L1: upper link, projected in x_M-z_M.
            0.061591401268, //L2: lower link to ball centre, projected in x_M-z_M.
            -0.006097000000, //a1: upper-link signed lateral offset.
            -0.022000000000, //a2: lower-link signed lateral offset.
            0.019500000000 //ball_radius_m: unloaded sphere.
        },
        { //RL.
            1, //verified in CAD.
            {-0.072000000000, 0.094904733709, -0.010791640723}, //h_B: body origin -> hip roll.
            {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}, //R_BH.
            {-0.023750000000, 0.016500000000, -0.010000000000}, //d: roll -> pitch, with roll undone.
            0.075813393704, //L1: upper link, projected in x_M-z_M.
            0.061591401264, //L2: lower link to ball centre, projected in x_M-z_M.
            0.006597000000, //a1: upper-link signed lateral offset.
            0.024000000000, //a2: lower-link signed lateral offset.
            0.019500000000 //ball_radius_m: unloaded sphere.
        },
        { //RR.
            1, //verified in CAD.
            {-0.073000000000, -0.094904733709, -0.010791640723}, //h_B: body origin -> hip roll.
            {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}, //R_BH.
            {-0.021750000000, -0.017500000000, -0.010000000000}, //d: roll -> pitch, with roll undone.
            0.075813393704, //L1: upper link, projected in x_M-z_M.
            0.061591401268, //L2: lower link to ball centre, projected in x_M-z_M.
            -0.006097000000, //a1: upper-link signed lateral offset.
            -0.022000000000, //a2: lower-link signed lateral offset.
            0.019500000000 //ball_radius_m: unloaded sphere.
        },
    },
    { //CAD references: verified, c_0, q_0, s_c, s_q, |delta CAD|/|delta shaft|.
        { //FL: roll, pitch, relative knee.
            {1, 0.000000000000, -0.785398163397, -1, 1, 1.0},
            {1, 0.000000000000, -1.825038223275, -1, 1, 1.0},
            {1, 0.000000000000, 2.341683720422, 1, -1, 1.0},
        },
        { //FR: roll, pitch, relative knee.
            {1, 0.000000000000, 0.785398163397, -1, -1, 1.0},
            {1, 0.000000000000, -1.825038223275, -1, 1, 1.0},
            {1, 0.000000000000, 2.341683723885, 1, -1, 1.0},
        },
        { //RL: roll, pitch, relative knee.
            {1, 0.000000000000, -0.785398163397, -1, 1, 1.0},
            {1, 0.000000000000, -1.825038223275, -1, 1, 1.0},
            {1, 0.000000000000, 2.341683720422, 1, -1, 1.0},
        },
        { //RR: roll, pitch, relative knee.
            {1, 0.000000000000, 0.785398163397, -1, -1, 1.0},
            {1, 0.000000000000, -1.825038223275, -1, 1, 1.0},
            {1, 0.000000000000, 2.341683723885, 1, -1, 1.0},
        },
    },
    { //Existing CenterOfMass36 marker; no CAD mass imported.
        1, //com_available: Fusion estimate, not a physical measurement.
        {0.005708000000, 0.000054000000, -0.033691000000}, //com_B_m, at the inspected standing pose.
        NAN //measured_mass_kg: fill after weighing the complete robot.
    },
    { //IMU mounting from observed tilt directions; verify in the orientation bench.
        1, //position_verified: package centre used as an approximate sensing origin.
        {0.007500000000, -0.001698243556, 0.119340000000}, //position_B_m.
        1, //axes_verified: sensor +x left, +y backward, +z up.
        {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}} //R_BI: sensor vectors -> robot vectors.
    },
    { //Pi camera: centre of the front lens opening; not calibrated optical centre.
        1, //position_verified in CAD.
        {0.168700000000, -0.000023667860, 0.043226331812} //position_B_m.
    },
    { //TF-Luna: midpoint of the two front lens centres, in the inspected pan pose.
        1, //position_verified in CAD; ranging origin/pan transform remain to confirm.
        {0.209759719938, -0.005400000000, -0.033800000000} //position_B_m.
    }
};

//Independent assembly pose measured directly in CAD, not a commanded starting pose.
const RobotCadCheckPose ROBOT_CAD_CHECK_POSE = {
    1, //available.
    "Assembly v42 nominal pose: approx. H_hip=150 mm, outward=20 mm; x=-37.04 mm left/-35.07 mm right.",
    { //cad_joint_rad: Fusion roll, pitch, knee; HOME is zero.
        {-0.572467994654, -1.183333232852, 1.151917306316}, //FL.
        {-0.584685299418, -1.190314549860, 1.167625269584}, //FR.
        {-0.572467994654, -1.183333232852, 1.151917306316}, //RL.
        {-0.584685299418, -1.190314549860, 1.167625269584}, //RR.
    },
    { { //model_angles: alpha, theta_1, theta_2 [rad].
        {-0.212930168743, -0.641704990422, 1.189766414106}, //FL.
        {0.200712863979, -0.634723673414, 1.174058454301}, //FR.
        {-0.212930168743, -0.641704990422, 1.189766414106}, //RL.
        {0.200712863979, -0.634723673414, 1.174058454301}, //RR.
    } },
    { //hip_pitch_position_B_m: independently measured in the assembly.
        {0.123250000000, 0.108918848000, -0.024052658808}, //FL.
        {0.124250000000, -0.110059736695, -0.024079826622}, //FR.
        {-0.095750000000, 0.108918848000, -0.024052658808}, //RL.
        {-0.094750000000, -0.110059736695, -0.024079826622}, //RR.
    },
    { //knee_position_B_m: independently measured in the assembly.
        {0.077870972956, 0.102532615706, -0.084807502363}, //FL.
        {0.079296066938, -0.103863395376, -0.085117465259}, //FR.
        {-0.141129027044, 0.102532615706, -0.084807502363}, //RL.
        {-0.139703933062, -0.103863395376, -0.085117465259}, //RR.
    },
    { //foot_center_B_m: independently measured in the assembly.
        {0.109962160266, 0.114881149095, -0.141262529861}, //FL.
        {0.110927274253, -0.114885436029, -0.141291142847}, //FR.
        {-0.109037839734, 0.114881149095, -0.141262529861}, //RL.
        {-0.108072725747, -0.114885436029, -0.141291142847}, //RR.
    }
};
