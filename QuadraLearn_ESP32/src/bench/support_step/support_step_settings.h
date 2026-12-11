/* Editable trial durations and PC tuning bounds. Motion defaults are in locomotion_settings.cpp. */
#ifndef QUADRALEARN_SUPPORT_STEP_SETTINGS_H
#define QUADRALEARN_SUPPORT_STEP_SETTINGS_H
#include "locomotion_trial.h"

//Trial-only observation pause and denser offline preview; motion defaults stay shared.
static const SupportStepTiming SUPPORT_STEP_TIMING={2.0,24};

typedef struct { const char *name; double minimum, maximum; } SupportTuneBound;
//Wire units: metres, seconds and radians. PC displays mm and degrees.
static const SupportTuneBound SUPPORT_TUNE_BOUNDS[]={
    {"margin_m",0,0.030},                //Desired model distance inside the support triangle.
    {"trim_forward_m",-0.050,0.050},     //Selected leg's extra forward/backward body shift.
    {"trim_left_m",-0.050,0.050},        //Selected leg's extra left/right body shift.
    {"maximum_shift_m",0.005,0.100},     //Maximum target displacement from the standing origin.
    {"shift_speed_m_s",0.001,1.0},     //Peak commanded body translation speed.
    {"swing_lift_m",0.001,0.050},        //Bottom-of-foot lift above the planned floor.
    {"step_forward_m",-0.040,0.040},     //Small-step travel; ignored in lift-only mode.
    {"foot_speed_m_s",0.001,1.0},      //Peak commanded lift/forward/lower speed.
    {"com_allowance_m",0,0.020},         //Extra model margin; not a measured uncertainty bound.
    {"correction_reserve_rad",0,0.13962634015954636}, //Tilt variation sampled around held PID output.
    {"minimum_motion_s",0.02,10},        //Minimum duration of each nonzero movement.
    {"shift_hold_s",0,10},              //Pause on four feet after shifting.
    {"raised_hold_s",0,10},             //Pause before moving/lowering the raised foot.
};
#endif
