#include "position_estimator.h"
#include <math.h>
#include <stddef.h>

static void sort_doubles(double *vals, int count)
{
    int i;
    for (i = 1; i < count; ++i)
    {
        double key = vals[i];
        int j = i - 1;
        while (j >= 0 && vals[j] > key)
        {
            vals[j + 1] = vals[j];
            --j;
        }
        vals[j + 1] = key;
    }
}

static double median_of_vals(double *vals, int count)
{
    sort_doubles(vals, count);
    if ((count % 2) != 0)
    {
        return vals[count / 2];
    }
    return 0.5 * (vals[(count / 2) - 1] + vals[count / 2]);
}

static Vec3 compute_coordinate_median(const Vec3 *positions, int count)
{
    double xs[NUM_LEGS];
    double ys[NUM_LEGS];
    double zs[NUM_LEGS];
    int i;
    Vec3 med;

    for (i = 0; i < count; ++i)
    {
        xs[i] = positions[i].x;
        ys[i] = positions[i].y;
        zs[i] = positions[i].z;
    }

    med.x = median_of_vals(xs, count);
    med.y = median_of_vals(ys, count);
    med.z = median_of_vals(zs, count);
    return med;
}

bool position_estimator_update(const OdometryConfig *config,
                               const Vec3 anchors[NUM_LEGS],
                               const Vec3 leveled_feet[NUM_LEGS],
                               const bool active[NUM_LEGS],
                               double yaw_rad,
                               Vec3 prev_body_pos,
                               Vec3 *out_body_pos)
{
    Vec3 active_pos[NUM_LEGS];
    int active_count = 0;
    int i;
    Mat3 r_z;
    Vec3 p_ref;
    double sum_inv_var = 0.0;
    Vec3 weighted_sum;

    if (config == NULL || out_body_pos == NULL)
    {
        return false;
    }

    if (anchors == NULL || leveled_feet == NULL || active == NULL)
    {
        *out_body_pos = prev_body_pos;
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
        *out_body_pos = prev_body_pos;
        return false;
    }

    r_z = mat3_r_z(yaw_rad);
    active_count = 0;
    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (active[i])
        {
            Vec3 rotated_foot = mat3_mul_vec3(r_z, leveled_feet[i]);
            active_pos[active_count] = vec3_sub(anchors[i], rotated_foot);
            ++active_count;
        }
    }

    if (active_count == 2)
    {
        p_ref = prev_body_pos;
    }
    else
    {
        p_ref = compute_coordinate_median(active_pos, active_count);
    }

    weighted_sum = vec3_make(0.0, 0.0, 0.0);

    for (i = 0; i < active_count; ++i)
    {
        Vec3 diff = vec3_sub(active_pos[i], p_ref);
        double e_k = vec3_norm(diff);
        double var_k = (e_k > config->slip_residual_threshold_m)
                           ? (config->foot_pos_variance_m2 * config->slip_variance_inflation)
                           : config->foot_pos_variance_m2;
        double inv_var_k = 1.0 / var_k;

        sum_inv_var += inv_var_k;
        weighted_sum = vec3_add(weighted_sum, vec3_scale(active_pos[i], inv_var_k));
    }

    if (!(sum_inv_var > 0.0) || !isfinite(sum_inv_var) ||
        !isfinite(weighted_sum.x) || !isfinite(weighted_sum.y) || !isfinite(weighted_sum.z))
    {
        *out_body_pos = prev_body_pos;
        return false;
    }

    *out_body_pos = vec3_scale(weighted_sum, 1.0 / sum_inv_var);
    return true;
}
