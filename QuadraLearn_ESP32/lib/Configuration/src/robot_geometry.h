/**
 * Shared CAD dimensions, joint references and sensor reference locations.
 * FK, IK, mapping and later balance code will read the same geometry here.
 * Definitions are in this header; measured values belong in robot_geometry.cpp.
 * CAD values are separate from physical endpoint readings and walking settings.
 * Diagram: Configuration F01/F06/D07; data definitions only at this stage.
 */
#ifndef QUADRALEARN_ROBOT_GEOMETRY_H
#define QUADRALEARN_ROBOT_GEOMETRY_H

#include "robot_types.h"

/* Frames and units used by every field below:
 * B: fixed body origin at the centre of the main chassis shell + Split_lock bounds.
 *    +x forward (camera), +y robot-left, +z up with the chassis level.
 *    Hip offsets may differ on all four legs. Body height is this origin's height.
 *    The CoM and nominal footprint centre are separate positions expressed in B.
 * H: fixed leg frame at its hip-roll origin; +x follows the model roll axis.
 * M: H axes with hip roll undone; SAME origin as H, not the hip-pitch origin.
 * C: Fusion assembly coordinates. I: the IMU measurement axes, not its package edges.
 * Lengths [m], angles [rad], mass [kg]. Convert CAD display/API units explicitly.
 * Matrices multiply column vectors: p_B = h_B + R_BH*p_H.
 */

/** Dimensions for one leg, using the same L1, L2, d, a1 and a2 as before.
 * alpha is right-hand about +x_H. theta_1 goes from -z_M toward +x_M.
 * theta_2 is relative to the upper link; lower-link angle is theta_1+theta_2.
 * Verify parallel pitch/knee axes along y_M and fixed lateral offsets in Fusion.
 * If this model does not fit, report it; do not force measurements into the fields.
 */
typedef struct {
    int verified;                     /**< CAD dimensions, frames and model assumptions checked; not hardware commissioning. */
    double hip_position_B_m[3];        /**< h_B: body origin to hip-roll origin, in B. */
    double R_BH[3][3];                 /**< H -> B; columns are H axes in B. Verify identity if parallel. */
    double hip_roll_to_pitch_M_m[3];   /**< d={d_x,d_y,d_z}: roll origin to pitch origin, in M. */
    double upper_link_length_m;       /**< L1: hip-pitch to knee distance PROJECTED onto x_M-z_M. */
    double lower_link_length_m;       /**< L2: knee to foot-ball CENTRE, projected onto x_M-z_M. */
    double upper_lateral_offset_m;    /**< a1: signed y_M displacement from hip pitch to knee. */
    double lower_lateral_offset_m;    /**< a2: signed y_M displacement from knee to ball centre. */
    double ball_radius_m;             /**< Unloaded ball radius; ground contact is separate from its centre. */
} LegGeometry;

/** CAD half of the eventual a -> CAD -> q conversion, for one joint.
 * HOME means the assembled reference stop to be captured later, not necessarily
 * CAD angle zero or mathematical angle zero. Inspect ALL twelve joints.
 * q is alpha, theta_1 or relative theta_2, according to the joint index.
 */
typedef struct {
    int verified;                /**< 0 until HOME, both directions and the coupling have been checked. */
    double cad_home_rad;         /**< c_0: Fusion joint angle at the chosen HOME reference. */
    double model_home_rad;       /**< q_0: mathematical angle at exactly that same pose. */
    int cad_away_sign;           /**< s_c: +1/-1 if the CAD angle increases/decreases away from HOME; 0 unknown. */
    int model_away_sign;         /**< s_q: +1/-1 for mathematical q away from HOME; 0 unknown. */
    double servo_to_cad_ratio;   /**< Positive |delta CAD|/|delta servo shaft|; verify 1 for direct drive. */
} JointCadReference;

/** Outer bounds of the main chassis shell and its four Split_lock joining pieces in B.
 * Excludes legs, equipment, battery/sensor mounts and the IMU tower.
 * Drawing size = max-min; centre = (max+min)/2 = {0,0,0} with the chosen B origin.
 * These bounds describe a drawing envelope, not a detailed collision model.
 */
typedef struct {
    int verified;          /**< 0 until the assembled chassis bounds are measured in Fusion. */
    double min_B_m[3];     /**< Minimum x/y/z: rearward, rightward and lower extents. */
    double max_B_m[3];     /**< Maximum x/y/z: forward, leftward and upper extents. */
} ChassisGeometry;

/** Use Fusion's CoM position initially; replace it with the measured position later.
 * Store total mass only after weighing the real robot. No component-mass bookkeeping.
 * The stored CoM is a fixed estimate for the reference standing pose, not live feedback.
 */
typedef struct {
    int com_available;          /**< CoM can be available while measured_mass_kg remains NAN. */
    double com_B_m[3];          /**< Whole-robot CoM location in B, including its vertical coordinate. */
    double measured_mass_kg;    /**< User's later measurement of the complete robot; NAN until supplied. */
} RobotMassProperties;

/** Fixed IMU mounting geometry; position and sensor axes are confirmed separately. */
typedef struct {
    int position_verified;        /**< Location can be collected from Fusion before axes are confirmed. */
    double position_B_m[3];       /**< CAD chip-package centre in B; an approximate sensing origin, not a measured die position. */
    int axes_verified;            /**< 0 until the real installation's sensor axes are confirmed. */
    double R_BI[3][3];            /**< IMU axes -> B: v_B=R_BI*v_I. Not a complete attitude correction. */
} ImuMountGeometry;

/** A named point measured in CAD, not a calibrated optical/ranging origin.
 * For TF-Luna this position belongs to the inspected forward-facing mount pose.
 * It moves when the pan servo turns; this record does not implement that transform.
 */
typedef struct {
    int position_verified;        /**< CAD reference point identified and measured. */
    double position_B_m[3];       /**< Reference point in the shared body frame B. */
} SensorReferenceGeometry;

/** The single owner of physical geometry; fill unknown numbers with NAN, not zero. */
typedef struct {
    const char *cad_source;                 /**< Assembly/revision and left/right leg revisions inspected. */
    const char *assembly_configuration;     /**< Actual rear mounting holes and other adjustable placements used. */
    int body_frame_verified;               /**< 0 until B and its relation to C are documented. */
    double body_origin_C_m[3];              /**< B origin expressed in the Fusion assembly frame C. */
    double R_BC[3][3];                      /**< C -> B: p_B=R_BC*(p_C-body_origin_C_m). */
    ChassisGeometry chassis;               /**< Bounds used to draw the chassis independently of hip positions. */
    LegGeometry leg[LEG_COUNT];             /**< FL, FR, RL, RR; do not assume front/rear or left/right equality. */
    JointCadReference joint[LEG_COUNT][JOINT_COUNT]; /**< Each row: hip roll, hip pitch, knee pitch. */
    RobotMassProperties mass;              /**< CoM location and later measured total mass. */
    ImuMountGeometry imu_mount;             /**< CAD location and separately confirmed physical axes. */
    SensorReferenceGeometry pi_camera;     /**< Centre of the front lens opening in the CAD model. */
    SensorReferenceGeometry tf_luna;       /**< Midpoint of the two front lens centres, at the inspected pan pose. */
} RobotGeometry;

/** Independent CAD measurements for checking FK after collecting the geometry.
 * Choose a documented pose away from HOME, and measure angles/points in Fusion.
 * Do not generate the reference points using our FK: that would test it against itself.
 * This is reference data only, not a commanded starting or standing pose.
 */
typedef struct {
    int available;
    const char *pose_description;                    /**< Explain the saved/reference pose and coordinate choices. */
    double cad_joint_rad[LEG_COUNT][JOINT_COUNT];     /**< Fusion joint settings for reproducing this pose. */
    JointAngles model_angles;                       /**< Independently measured alpha/theta_1/theta_2. */
    double hip_pitch_position_B_m[LEG_COUNT][3];     /**< P_B: pitch-axis reference points. */
    double knee_position_B_m[LEG_COUNT][3];          /**< K_B: knee-axis reference points. */
    double foot_center_B_m[LEG_COUNT][3];            /**< F_B: ball centres, not ball bottoms. */
} RobotCadCheckPose;

/* One Fusion inspection should:
 * 1. Identify model revisions, actual instances and rear mounting positions. Measure the
 *    chassis bounding box in body-axis directions; its centre defines B in the CAD frame.
 *    Record chassis min/max in B. All hips, CoM and reference points use this SAME frame.
 * 2. Fill each leg's h, R_BH, d, L1, L2, a1, a2 and ball radius. Use consistent axis origins.
 *    d is unrolled: measure it in M, not directly in B when HOME has nonzero alpha.
 * 3. Record c_0 and q_0 at physical-reference HOME; compare HOME and an existing nonzero pose for EACH joint
 *    to obtain s_c/s_q without moving it. Verify direct shaft coupling and HOME zero.
 * 4. Collect an independent check pose for later FK verification. Read Fusion's CoM
 *    location at the reference standing pose; do not audit components or import CAD mass.
 * 5. Record IMU package, camera opening and TF-Luna front-lens midpoint locations.
 *    Leave IMU axes unverified until checked on the robot; optical origins remain provisional.
 * Total mass comes from weighing the real robot later. The chosen footprint does not
 * redefine B when walking settings change; its centre is calculated from the foot positions.
 * Physical endpoints, ADC settings, gait choices and feedback calibration
 * do not come from Fusion. CAD motion limits are not the assembled robot's measured stops.
 */

#ifdef __cplusplus
extern "C" {
#endif
extern const RobotGeometry ROBOT_GEOMETRY;
extern const RobotCadCheckPose ROBOT_CAD_CHECK_POSE;
#ifdef __cplusplus
}
#endif

#endif
