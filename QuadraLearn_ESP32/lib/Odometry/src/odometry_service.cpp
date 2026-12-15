#include "odometry_service.h"
#include "internal/odometry_core_bridge.h"
#include "forward_kinematics.h"
#include "robot_geometry.h"
#include <math.h>
#include <string.h>

static const uint64_t ODOM_MAX_SENSOR_AGE_US = 250000ULL;
static const uint64_t ODOM_UPDATE_PERIOD_US = 20000ULL; /* Match 50 Hz IMU/locomotion rate. */
static const double ODOM_SVC_PI = 3.14159265358979323846;
static const uint64_t ODOM_TOUCHDOWN_SETTLE_US = 120000ULL; /* Wait for servo + RC filter to settle before anchoring. */

typedef struct
{
    int initialized;
    int has_reset;
    int prev_floor_confirmed;
    uint32_t last_boot_id;
    LegPhase last_leg_phase[LEG_COUNT];
    uint32_t last_leg_transition[LEG_COUNT];
    uint32_t last_imu_epoch;
    double imu_yaw_offset_rad;
    double last_raw_imu_yaw_rad;
    uint64_t last_tick_us;
    OdometrySnapshot snapshot;
    uint64_t touchdown_settle_until_us[LEG_COUNT];
} OdometryServiceState;

static OdometryServiceState g_svc;

static double wrap_pi(double a)
{
    if (!isfinite(a))
        return a;
    while (a > ODOM_SVC_PI)
        a -= 2.0 * ODOM_SVC_PI;
    while (a < -ODOM_SVC_PI)
        a += 2.0 * ODOM_SVC_PI;
    return a;
}

static int angle_fresh(const AngleMeasurement *m, uint64_t now_us)
{
    return m && m->quality == MEASUREMENT_VALID && isfinite(m->value_rad) && m->sampled_at_us <= now_us && (now_us - m->sampled_at_us) <= ODOM_MAX_SENSOR_AGE_US;
}

static int build_core_input(const JointFeedbackSnapshot *feedback,
                            const ImuSnapshot *imu,
                            const LocomotionStatus *walking,
                            uint64_t now_us,
                            int use_raw_yaw,
                            OdomCoreInput *out)
{
    if (!feedback || !imu || !walking || !out)
        return 0;
    if (!angle_fresh(&imu->roll, now_us) || !angle_fresh(&imu->pitch, now_us) || !angle_fresh(&imu->yaw, now_us))
    {
        return 0;
    }

    int stance_count = 0;
    for (int l = 0; l < LEG_COUNT; ++l)
    {
        if (walking->leg[l].valid && walking->leg[l].phase == PHASE_STANCE)
            stance_count++;
    }

    for (int l = 0; l < LEG_COUNT; ++l)
    {
        if (!walking->leg[l].valid)
            return 0;
        if (walking->leg[l].phase != PHASE_STANCE && walking->leg[l].phase != PHASE_SWING)
            return 0;

        double q[JOINT_COUNT];
        for (int j = 0; j < JOINT_COUNT; ++j)
        {
            if (!angle_fresh(&feedback->joint[l][j], now_us))
                return 0;
            q[j] = feedback->joint[l][j].value_rad;
        }
        double foot[3];
        if (!leg_foot_position(&ROBOT_GEOMETRY.leg[l], q, foot))
            return 0;
        if (!isfinite(foot[0]) || !isfinite(foot[1]) || !isfinite(foot[2]))
            return 0;

        out->foot_pos_body_m[l][0] = foot[0];
        out->foot_pos_body_m[l][1] = foot[1];
        out->foot_pos_body_m[l][2] = foot[2];
        int settling = (!use_raw_yaw &&
                        stance_count == LEG_COUNT &&
                        walking->leg[l].phase == PHASE_STANCE &&
                        now_us < g_svc.touchdown_settle_until_us[l]);
        out->leg_is_swing[l] = (walking->leg[l].phase == PHASE_SWING || settling) ? 1 : 0;
        out->transition_count[l] = walking->leg[l].transition_count;
    }

    out->roll_rad = imu->roll.value_rad;
    out->pitch_rad = imu->pitch.value_rad;
    if (use_raw_yaw)
    {
        out->yaw_rad = imu->yaw.value_rad;
    }
    else
    {
        if (imu->reference_epoch != g_svc.last_imu_epoch)
        {
            double prev_cont = wrap_pi(g_svc.last_raw_imu_yaw_rad + g_svc.imu_yaw_offset_rad);
            g_svc.imu_yaw_offset_rad = wrap_pi(prev_cont - imu->yaw.value_rad);
            g_svc.last_imu_epoch = imu->reference_epoch;
        }
        out->yaw_rad = wrap_pi(imu->yaw.value_rad + g_svc.imu_yaw_offset_rad);
    }
    out->timestamp_s = (double)now_us * 1e-6;
    return 1;
}

static void publish_pose_from_core(OdometryServiceStatus status, uint64_t sampled_at_us)
{
    OdomCorePose pose;
    odom_core_get_pose(&pose);
    g_svc.snapshot.x_m = pose.x_m;
    g_svc.snapshot.y_m = pose.y_m;
    g_svc.snapshot.z_m = pose.z_m;
    g_svc.snapshot.roll_rad = pose.roll_rad;
    g_svc.snapshot.pitch_rad = pose.pitch_rad;
    g_svc.snapshot.yaw_rad = pose.yaw_rad;
    g_svc.snapshot.quality = MEASUREMENT_VALID;
    g_svc.snapshot.status = status;
    g_svc.snapshot.sampled_at_us = sampled_at_us;
}

static OdometryResetResult perform_reset(const JointFeedbackSnapshot *feedback,
                                         const ImuSnapshot *imu,
                                         const LocomotionStatus *walking,
                                         uint64_t now_us)
{
    if (!walking || !walking->floor_confirmed)
        return ODOM_RESET_NOT_ON_FLOOR;

    OdomCoreInput in;
    if (!build_core_input(feedback, imu, walking, now_us, 1, &in))
    {
        return ODOM_RESET_SENSORS_UNAVAILABLE;
    }
    if (odom_core_reset(&in) != ODOM_CORE_OK)
    {
        return ODOM_RESET_FAILED;
    }

    g_svc.has_reset = 1;
    g_svc.prev_floor_confirmed = 1;
    g_svc.last_boot_id = walking->boot_id;
    for (int l = 0; l < LEG_COUNT; ++l)
    {
        g_svc.last_leg_phase[l] = walking->leg[l].phase;
        g_svc.last_leg_transition[l] = walking->leg[l].transition_count;
        g_svc.touchdown_settle_until_us[l] = 0ULL;
    }
    g_svc.last_imu_epoch = imu->reference_epoch;
    g_svc.imu_yaw_offset_rad = 0.0;
    g_svc.last_raw_imu_yaw_rad = imu->yaw.value_rad;
    g_svc.last_tick_us = now_us;
    g_svc.snapshot.reset_epoch++;
    publish_pose_from_core(ODOM_SVC_OK, now_us);
    return ODOM_RESET_OK;
}

int odometry_service_initialize(void)
{
    if (g_svc.initialized)
        return 1;

    memset(&g_svc, 0, sizeof(g_svc));
    g_svc.snapshot.quality = MEASUREMENT_UNAVAILABLE;
    g_svc.snapshot.status = ODOM_SVC_UNINITIALIZED;

    /* Bench tuning constants paced at 50 Hz: trust BNO085 Game Rotation Vector during turns; legs only bound long-term drift. */
    OdomCoreConfig cfg;
    cfg.foot_pos_variance_m2 = 4.0e-4;
    cfg.imu_yaw_process_noise_rad2 = 1.0e-9;
    cfg.yaw_variance_floor_rad2 = 1.0e-8;
    cfg.min_stance_spread = 1.0e-3;
    cfg.slip_residual_threshold_m = 0.02;
    cfg.slip_variance_inflation = 1.0e4;

    if (odom_core_init(&cfg) != ODOM_CORE_OK)
        return 0;

    g_svc.initialized = 1;
    g_svc.snapshot.status = ODOM_SVC_WAITING_FOR_FLOOR;
    return 1;
}

void odometry_service_update(const JointFeedbackSnapshot *feedback,
                             const ImuSnapshot *imu,
                             const LocomotionStatus *walking,
                             uint64_t now_us)
{
    if (!g_svc.initialized && !odometry_service_initialize())
        return;
    if (!feedback || !imu || !walking)
        return;

    if (!walking->floor_confirmed)
    {
        g_svc.has_reset = 0;
        g_svc.prev_floor_confirmed = 0;
        g_svc.snapshot.quality = MEASUREMENT_UNAVAILABLE;
        g_svc.snapshot.status = ODOM_SVC_WAITING_FOR_FLOOR;
        return;
    }

    if (!g_svc.has_reset || !g_svc.prev_floor_confirmed || walking->boot_id != g_svc.last_boot_id)
    {
        if (perform_reset(feedback, imu, walking, now_us) != ODOM_RESET_OK)
        {
            g_svc.snapshot.quality = MEASUREMENT_UNAVAILABLE;
            g_svc.snapshot.status = ODOM_SVC_WAITING_FOR_FLOOR;
        }
        return;
    }

    int leg_event = 0;
    for (int l = 0; l < LEG_COUNT; ++l)
    {
        if (walking->leg[l].phase != g_svc.last_leg_phase[l] ||
            walking->leg[l].transition_count != g_svc.last_leg_transition[l])
        {
            leg_event = 1;
            break;
        }
    }
    int time_due = (now_us >= g_svc.last_tick_us) && ((now_us - g_svc.last_tick_us) >= ODOM_UPDATE_PERIOD_US);
    if (!leg_event && !time_due)
        return;

    int stance_count = 0;
    for (int l = 0; l < LEG_COUNT; ++l)
    {
        if (walking->leg[l].phase == PHASE_STANCE)
            stance_count++;
    }
    for (int l = 0; l < LEG_COUNT; ++l)
    {
        if (walking->leg[l].phase == PHASE_SWING)
        {
            g_svc.touchdown_settle_until_us[l] = 0ULL;
        }
        else if (walking->leg[l].phase == PHASE_STANCE &&
                 (g_svc.last_leg_phase[l] == PHASE_SWING ||
                  walking->leg[l].transition_count != g_svc.last_leg_transition[l]) &&
                 g_svc.touchdown_settle_until_us[l] == 0ULL)
        {
            // Keep one anchored tick before the opposite diagonal lifts.
            // The crawl's normal 120 ms filter would outlast the trot overlap.
            uint64_t settle = ODOM_TOUCHDOWN_SETTLE_US;
            if (walking->gait == GAIT_TROT && walking->trot_settle_us && walking->trot_settle_us < settle)
                settle = walking->trot_settle_us;
            g_svc.touchdown_settle_until_us[l] =
                (stance_count == LEG_COUNT) ? (now_us + settle) : 0ULL;
        }
    }

    OdomCoreInput in;
    if (!build_core_input(feedback, imu, walking, now_us, 0, &in))
    {
        /* Keep last valid pose and timestamp so age_us grows truthfully. */
        return;
    }

    OdomCoreStatus st = odom_core_update(&in);
    g_svc.last_tick_us = now_us;
    for (int l = 0; l < LEG_COUNT; ++l)
    {
        g_svc.last_leg_phase[l] = walking->leg[l].phase;
        g_svc.last_leg_transition[l] = walking->leg[l].transition_count;
        if (now_us >= g_svc.touchdown_settle_until_us[l])
            g_svc.touchdown_settle_until_us[l] = 0ULL;
    }
    g_svc.last_raw_imu_yaw_rad = imu->yaw.value_rad;

    if (st == ODOM_CORE_OK)
    {
        publish_pose_from_core(ODOM_SVC_OK, now_us);
    }
    else if (st == ODOM_CORE_INSUFFICIENT_STANCE_LEGS)
    {
        /* Core freezes pose; preserve original sampled_at_us while reporting freeze status. */
        g_svc.snapshot.status = ODOM_SVC_INSUFFICIENT_STANCE_LEGS;
    }
    else
    {
        g_svc.snapshot.status = ODOM_SVC_INVALID_INPUT;
    }
}

OdometryResetResult odometry_service_reset(uint64_t now_us)
{
    if (!g_svc.initialized && !odometry_service_initialize())
    {
        return ODOM_RESET_FAILED;
    }
    JointFeedbackSnapshot feedback;
    ImuSnapshot imu;
    static LocomotionStatus walking; // large snapshot, keep off the Arduino loop stack
    servo_feedback_get_snapshot(&feedback);
    imu_get_snapshot(&imu);
    locomotion_get_status(&walking);
    return perform_reset(&feedback, &imu, &walking, now_us);
}

void odometry_service_get_snapshot(OdometrySnapshot *out)
{
    if (!out)
        return;
    if (!g_svc.initialized)
    {
        memset(out, 0, sizeof(*out));
        out->quality = MEASUREMENT_UNAVAILABLE;
        out->status = ODOM_SVC_UNINITIALIZED;
        return;
    }
    *out = g_svc.snapshot;
}