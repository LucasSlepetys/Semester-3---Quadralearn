/** Shared results for IK and coordinate transforms (diagram 13D-13F).
 * Pure calculations only; callers own joint limits and robot fault responses.
 * Unlike the existing FK int return, KINEMATICS_OK is zero.
 */
#ifndef QUADRALEARN_KINEMATICS_TYPES_H
#define QUADRALEARN_KINEMATICS_TYPES_H

typedef enum {
    KINEMATICS_OK = 0,             /**< Complete output written. */
    KINEMATICS_INVALID_INPUT,      /**< Bad pointer/value/radius or supplied rotation. */
    KINEMATICS_INVALID_GEOMETRY,   /**< Unverified or unusable leg geometry. */
    KINEMATICS_UNREACHABLE,        /**< Target outside reach on the chosen branch. */
    KINEMATICS_SINGULAR,           /**< A required angle cannot be determined. */
    KINEMATICS_NUMERICAL_ERROR     /**< Calculation cannot produce usable finite values. */
} KinematicsResult;

#endif
