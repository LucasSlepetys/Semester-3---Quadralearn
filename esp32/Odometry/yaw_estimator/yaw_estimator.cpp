#include "yaw_estimator.h"

#include <math.h>
#include <stddef.h>

void yaw_estimator_reset(YawEstimator *est,
                         const OdometryConfig *config,
                         double imu_yaw_rad)
{
    if (est == NULL || config == NULL)
    {
        return;
    }

    est->yaw_rad = 0.0;
    est->yaw_variance = config->yaw_variance_floor_rad2;
    est->prev_imu_yaw = imu_yaw_rad;
}

void yaw_estimator_freeze_tick(YawEstimator *est, double imu_yaw_rad)
{
    if (est == NULL)
    {
        return;
    }

    est->prev_imu_yaw = imu_yaw_rad;
}

bool yaw_estimator_update(YawEstimator *est,
                          const OdometryConfig *config,
                          const Vec3 anchors[NUM_LEGS],
                          const Vec3 leveled_feet[NUM_LEGS],
                          const bool active[NUM_LEGS],
                          double imu_yaw_rad)
{
    int i;
    int active_count = 0;
    double d_imu;
    double yaw_pred;
    double p_pred;
    double sum_ax = 0.0;
    double sum_ay = 0.0;
    double sum_fx = 0.0;
    double sum_fy = 0.0;
    double inv_n;
    double mean_ax;
    double mean_ay;
    double mean_fx;
    double mean_fy;
    double c_sum = 0.0;
    double s_sum = 0.0;
    double m_spread;
    double psi_leg;
    double r_leg;
    double d_psi;
    double innov_std;

    if (est == NULL || config == NULL || anchors == NULL ||
        leveled_feet == NULL || active == NULL)
    {
        return false;
    }

    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (active[i])
        {
            ++active_count;
        }
    }

    if (active_count < 2)
    {
        return false;
    }

    /* 1. Predict */
    d_imu = wrap_angle_rad(imu_yaw_rad - est->prev_imu_yaw);
    yaw_pred = wrap_angle_rad(est->yaw_rad + d_imu);
    p_pred = est->yaw_variance + config->imu_yaw_process_noise_rad2;

    /* 2. 2D horizontal centroids and cross/dot sums */
    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (active[i])
        {
            sum_ax += anchors[i].x;
            sum_ay += anchors[i].y;
            sum_fx += leveled_feet[i].x;
            sum_fy += leveled_feet[i].y;
        }
    }

    inv_n = 1.0 / (double)active_count;
    mean_ax = sum_ax * inv_n;
    mean_ay = sum_ay * inv_n;
    mean_fx = sum_fx * inv_n;
    mean_fy = sum_fy * inv_n;

    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (active[i])
        {
            double ax_tilde = anchors[i].x - mean_ax;
            double ay_tilde = anchors[i].y - mean_ay;
            double fx_tilde = leveled_feet[i].x - mean_fx;
            double fy_tilde = leveled_feet[i].y - mean_fy;
            c_sum += fx_tilde * ax_tilde + fy_tilde * ay_tilde;
            s_sum += fx_tilde * ay_tilde - fy_tilde * ax_tilde;
        }
    }

    m_spread = sqrt(c_sum * c_sum + s_sum * s_sum);

    /* 3. Geometry spread gate */
    if (!isfinite(m_spread) || m_spread < config->min_stance_spread)
    {
        est->yaw_rad = yaw_pred;
        est->yaw_variance = (p_pred > config->yaw_variance_floor_rad2)
                                ? p_pred
                                : config->yaw_variance_floor_rad2;
        est->prev_imu_yaw = imu_yaw_rad;
        return true;
    }

    /* 4. Leg-yaw measurement, 3-sigma gate, and Kalman update */
    psi_leg = atan2(s_sum, c_sum);
    r_leg = (2.0 * config->foot_pos_variance_m2) / m_spread;
    d_psi = wrap_angle_rad(psi_leg - yaw_pred);
    innov_std = sqrt(p_pred + r_leg);

    if (!(innov_std > 0.0) || (fabs(d_psi) / innov_std) > 3.0)
    {
        est->yaw_rad = yaw_pred;
        est->yaw_variance = (p_pred > config->yaw_variance_floor_rad2)
                                ? p_pred
                                : config->yaw_variance_floor_rad2;
    }
    else
    {
        double k_gain = p_pred / (p_pred + r_leg);
        double p_upd = (1.0 - k_gain) * p_pred;
        est->yaw_rad = wrap_angle_rad(yaw_pred + k_gain * d_psi);
        est->yaw_variance = (p_upd > config->yaw_variance_floor_rad2)
                                ? p_upd
                                : config->yaw_variance_floor_rad2;
    }

    est->prev_imu_yaw = imu_yaw_rad;
    return true;
}
