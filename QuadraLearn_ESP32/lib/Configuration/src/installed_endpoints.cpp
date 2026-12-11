/* Installed endpoints captured from the physical robot; voltages [V].
 * HOME / OTHER are mechanical labels, not minimum / maximum.
 * Unrecorded endpoints stay unknown. Clearances are applied later.
 */
#include "installed_endpoints.h"
#include <math.h>

/* Installed endpoints captured from the physical robot; voltages [V].
 * HOME / OTHER are mechanical labels, not minimum / maximum.
 * Unrecorded endpoints stay unknown. Clearances are applied later.
 */
#include "installed_endpoints.h"
#include <math.h>


const InstalledJointEndpoints ROBOT_INSTALLED_ENDPOINTS[LEG_COUNT][JOINT_COUNT] = {
    { //FL
        {"S13", {1, 2.053875}, {1, 0.5845}}, //Hip roll
        {"S14", {1, 2.9075}, {1, 0.51475}}, //Hip pitch
        {"S03", {1, 0.445}, {1, 2.502625}}, //Knee pitch
    },
    { //FR
        {"S04", {1, 0.914875}, {1, 2.380125}}, //Hip roll
        {"S05", {1, 0.252875}, {1, 2.445125}}, //Hip pitch
        {"S06", {1, 2.237625}, {1, 0.358875}}, //Knee pitch
    },
    { //RL
        {"S07", {1, 1.90425}, {1, 0.483125}}, //Hip roll
        {"S08", {1, 2.520375}, {1, 0.325875}}, //Hip pitch
        {"S09", {1, 0.2485}, {1, 2.25375}}, //Knee pitch
    },
    { //RR
        {"S10", {1, 0.80425}, {1, 2.200375}}, //Hip roll
        {"S11", {1, 0.288875}, {1, 2.390875}}, //Hip pitch
        {"S12", {1, 2.5685}, {1, 0.513875}}, //Knee pitch
    },
};
