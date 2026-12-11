/**
 * @file robot_types.h
 * @brief Shared leg IDs, mathematical joint angles and measurement records.
 * These types can be used without the locomotion controller or hardware drivers.
 * Robot dimensions and calibration values belong in Configuration.
 * Diagram: tab 05 R01-R02; tab 06 I01.
 */
#ifndef QUADRALEARN_ROBOT_TYPES_H
#define QUADRALEARN_ROBOT_TYPES_H

#include <stdint.h>

/** @brief Leg indices, using the robot's left/right while facing forward. */
typedef enum {
    LEG_NONE = -1, /**< No affected leg; never use as an array index. */
    LEG_FL = 0,   /**< Front left. */
    LEG_FR,       /**< Front right. */
    LEG_RL,       /**< Rear left. */
    LEG_RR,       /**< Rear right. */
    LEG_COUNT     /**< Number of legs; not a leg index. */
} LegId;

/** @brief Joint indices within each leg, in mathematical model order. */
typedef enum {
    JOINT_NONE = -1,       /**< No affected joint; not an array index. */
    JOINT_HIP_ROLL = 0,    /**< alpha. */
    JOINT_HIP_PITCH,       /**< theta_1. */
    JOINT_KNEE_PITCH,      /**< Relative knee angle theta_2. */
    JOINT_COUNT           /**< Number of joints per leg. */
} JointId;

/**
 * @brief The twelve mathematical joint angles, indexed by leg and joint.
 * Values are radians in the shared robot model, not physical servo angles,
 * CAD joint settings or PWM values. This record alone does not state validity.
 * Diagram: R02.
 */
typedef struct {
    double q_rad[LEG_COUNT][JOINT_COUNT]; /**< q[leg][joint], in radians. */
} JointAngles;

/**
 * @brief Acquisition/conversion quality supplied by a measurement service.
 * Freshness is separate: each consumer compares sampled_at_us with its clock.
 * A zero-initialized measurement is unavailable, not a valid zero angle.
 * Diagram: I01, I04.
 */
typedef enum {
    MEASUREMENT_UNAVAILABLE,      /**< No usable sample has been supplied. */
    MEASUREMENT_VALID,            /**< Sample acquisition and conversion succeeded. */
    MEASUREMENT_READ_ERROR,       /**< Acquisition failed. */
    MEASUREMENT_CONVERSION_ERROR, /**< Conversion to the reported angle failed. */
    MEASUREMENT_INVALID_VALUE     /**< The sample value is invalid. */
} MeasurementQuality;

/**
 * @brief One angle measurement, its quality and its acquisition time.
 * The owning record defines the angle's frame/reference. All timestamps use
 * the same ESP32 microsecond time base; consumers choose their own age limits.
 * Diagram: I01.
 */
typedef struct {
    double value_rad;            /**< Angle [rad]; use only with suitable quality. */
    MeasurementQuality quality;  /**< Service result, independent of sample age. */
    uint64_t sampled_at_us;       /**< Time of this value; Feedback uses mean acquisition time, never getter time. */
} AngleMeasurement;

#endif
