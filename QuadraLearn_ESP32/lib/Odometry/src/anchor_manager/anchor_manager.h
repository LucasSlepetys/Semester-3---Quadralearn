#ifndef ODOMETRY_ANCHOR_MANAGER_H
#define ODOMETRY_ANCHOR_MANAGER_H

#include "../odometry_types.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct
    {
        Vec3 anchors[NUM_LEGS];
        bool anchor_valid[NUM_LEGS];
        uint32_t prev_transition_count[NUM_LEGS];
    } AnchorManager;

    void anchor_manager_clear(AnchorManager *mgr);

    double anchor_manager_reset(AnchorManager *mgr,
                                double roll_rad,
                                double pitch_rad,
                                const Vec3 foot_pos_body[NUM_LEGS],
                                const LegContactState leg_states[NUM_LEGS],
                                const uint32_t transition_count[NUM_LEGS]);

    int anchor_manager_prepare_tick(AnchorManager *mgr,
                                    const LegContactState leg_states[NUM_LEGS],
                                    const uint32_t transition_count[NUM_LEGS],
                                    bool active_out[NUM_LEGS]);

    void anchor_manager_finalize_tick(AnchorManager *mgr,
                                      Vec3 body_pos_odom,
                                      Mat3 o_r_b,
                                      const Vec3 foot_pos_body[NUM_LEGS],
                                      const LegContactState leg_states[NUM_LEGS],
                                      const uint32_t transition_count[NUM_LEGS]);

#ifdef __cplusplus
}
#endif

#endif /* ODOMETRY_ANCHOR_MANAGER_H */
