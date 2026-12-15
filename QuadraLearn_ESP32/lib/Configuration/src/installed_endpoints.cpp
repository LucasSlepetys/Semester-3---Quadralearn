/* Installed endpoints captured from the physical robot; voltages [V].
 * HOME / OTHER are mechanical labels, not minimum / maximum.
 * Unrecorded endpoints stay unknown. Clearances are applied later.
 */
#include "installed_endpoints.h"
#include <math.h>

const InstalledJointEndpoints ROBOT_INSTALLED_ENDPOINTS[LEG_COUNT][JOINT_COUNT] = {
    { //FL
        {"S13", {1, 2.049875}, {1, 0.641375}}, //Hip roll
        {"S14", {1, 2.89375}, {1, 0.605875}}, //Hip pitch
        {"S03", {1, 0.427375}, {1, 2.265375}}, //Knee pitch
    },
    { //FR
        {"S04", {1, 0.962375}, {1, 2.277625}}, //Hip roll
        {"S05", {1, 0.236875}, {1, 2.474125}}, //Hip pitch
        {"S06", {1, 2.22725}, {1, 0.313}}, //Knee pitch
    },
    { //RL
        {"S07", {1, 2.151375}, {1, 0.829625}}, //Hip roll
        {"S08", {1, 2.51425}, {1, 0.320875}}, //Hip pitch
        {"S09", {1, 0.234125}, {1, 2.175875}}, //Knee pitch
    },
    { //RR
        {"S10", {1, 0.333625}, {1, 1.633875}}, //Hip roll
        {"S11", {1, 0.26625}, {1, 2.23575}}, //Hip pitch
        {"S12", {1, 2.5525}, {1, 0.424}}, //Knee pitch
    },
};
