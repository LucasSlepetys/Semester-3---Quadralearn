/* Installed endpoints captured from the physical robot; voltages [V].
 * HOME / OTHER are mechanical labels, not minimum / maximum.
 * Unrecorded endpoints stay unknown. Clearances are applied later.
 */
#include "installed_endpoints.h"
#include <math.h>

const InstalledJointEndpoints ROBOT_INSTALLED_ENDPOINTS[LEG_COUNT][JOINT_COUNT] = {
    { //FL
        {"S13", {1, 2.05025}, {1, 0.783625}}, //Hip roll
        {"S14", {1, 2.896125}, {1, 0.688375}}, //Hip pitch
        {"S03", {1, 0.49025}, {1, 2.414375}}, //Knee pitch
    },
    { //FR
        {"S04", {1, 0.97025}, {1, 2.2375}}, //Hip roll
        {"S05", {1, 0.240875}, {1, 2.486625}}, //Hip pitch
        {"S06", {1, 2.243875}, {1, 0.32825}}, //Knee pitch
    },
    { //RL
        {"S07", {1, 2.13425}, {1, 0.7185}}, //Hip roll
        {"S08", {1, 2.501875}, {1, 0.36925}}, //Hip pitch
        {"S09", {1, 0.445125}, {1, 2.43725}}, //Knee pitch
    },
    { //RR
        {"S10", {1, 0.358}, {1, 1.5106249999999997}}, //Hip roll
        {"S11", {1, 0.261375}, {1, 2.382375}}, //Hip pitch
        {"S12", {1, 2.164125}, {1, 0.36525}}, //Knee pitch
    },
};
