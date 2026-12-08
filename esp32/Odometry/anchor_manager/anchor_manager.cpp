#include "anchor_manager.h"
#include <stddef.h>
#include <string.h>

void anchor_manager_clear(AnchorManager *mgr)
{
    int i;
    if (mgr == NULL)
    {
        return;
    }
    memset(mgr, 0, sizeof(*mgr));
    for (i = 0; i < NUM_LEGS; ++i)
    {
        mgr->anchors[i] = vec3_make(0.0, 0.0, 0.0);
        mgr->anchor_valid[i] = false;
        mgr->prev_transition_count[i] = 0U;
    }
}

double anchor_manager_reset(AnchorManager *mgr,
                            double roll_rad,
                            double pitch_rad,
                            const Vec3 foot_pos_body[NUM_LEGS],
                            const LegContactState leg_states[NUM_LEGS],
                            const uint32_t transition_count[NUM_LEGS])
{
    int i;
    int stance_count = 0;
    double sum_z = 0.0;
    double z0 = 0.0;
    Mat3 r_tilt;
    Vec3 leveled_feet[NUM_LEGS];
    Vec3 p_b0;

    if (mgr == NULL)
    {
        return 0.0;
    }

    for (i = 0; i < NUM_LEGS; ++i)
    {
        mgr->anchors[i] = vec3_make(0.0, 0.0, 0.0);
        mgr->anchor_valid[i] = false;
        mgr->prev_transition_count[i] = 0U;
        leveled_feet[i] = vec3_make(0.0, 0.0, 0.0);
    }

    if (foot_pos_body == NULL || leg_states == NULL || transition_count == NULL)
    {
        return 0.0;
    }

    r_tilt = mat3_r_tilt(roll_rad, pitch_rad);

    for (i = 0; i < NUM_LEGS; ++i)
    {
        mgr->prev_transition_count[i] = transition_count[i];
        if (leg_states[i] == STANCE)
        {
            leveled_feet[i] = mat3_mul_vec3(r_tilt, foot_pos_body[i]);
            sum_z += -leveled_feet[i].z;
            stance_count++;
        }
    }

    if (stance_count > 0)
    {
        z0 = sum_z / (double)stance_count;
    }
    else
    {
        z0 = 0.0;
    }

    p_b0 = vec3_make(0.0, 0.0, z0);

    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (leg_states[i] == STANCE)
        {
            mgr->anchors[i] = vec3_add(p_b0, leveled_feet[i]);
            mgr->anchor_valid[i] = true;
        }
    }

    return z0;
}

int anchor_manager_prepare_tick(AnchorManager *mgr,
                                const LegContactState leg_states[NUM_LEGS],
                                const uint32_t transition_count[NUM_LEGS],
                                bool active_out[NUM_LEGS])
{
    int i;
    int active_count = 0;

    if (mgr == NULL || leg_states == NULL || transition_count == NULL || active_out == NULL)
    {
        if (active_out != NULL)
        {
            for (i = 0; i < NUM_LEGS; ++i)
            {
                active_out[i] = false;
            }
        }
        return 0;
    }

    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (leg_states[i] == SWING)
        {
            mgr->anchor_valid[i] = false;
            active_out[i] = false;
        }
        else
        {
            if (mgr->anchor_valid[i] && (transition_count[i] != mgr->prev_transition_count[i]))
            {
                mgr->anchor_valid[i] = false;
            }
            active_out[i] = mgr->anchor_valid[i];
            if (active_out[i])
            {
                active_count++;
            }
        }
    }

    return active_count;
}

void anchor_manager_finalize_tick(AnchorManager *mgr,
                                  Vec3 body_pos_odom,
                                  Mat3 o_r_b,
                                  const Vec3 foot_pos_body[NUM_LEGS],
                                  const LegContactState leg_states[NUM_LEGS],
                                  const uint32_t transition_count[NUM_LEGS])
{
    int i;

    if (mgr == NULL || foot_pos_body == NULL || leg_states == NULL || transition_count == NULL)
    {
        return;
    }

    for (i = 0; i < NUM_LEGS; ++i)
    {
        if ((leg_states[i] == STANCE) && (!mgr->anchor_valid[i]))
        {
            mgr->anchors[i] = vec3_add(body_pos_odom, mat3_mul_vec3(o_r_b, foot_pos_body[i]));
            mgr->anchor_valid[i] = true;
        }
        mgr->prev_transition_count[i] = transition_count[i];
    }
}
