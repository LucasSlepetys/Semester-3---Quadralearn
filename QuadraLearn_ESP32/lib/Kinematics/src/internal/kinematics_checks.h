/* Private numerical checks shared by transforms and IK.
 * These tolerances handle arithmetic, not servo clearances or gait settings.
 * R_BH is checked per call; no cached validation or initialization is needed.
 */
#ifndef QUADRALEARN_INTERNAL_KINEMATICS_CHECKS_H
#define QUADRALEARN_INTERNAL_KINEMATICS_CHECKS_H
#include <float.h>
#include <math.h>
#include <stddef.h>

//Dimensionless tolerance on R^T R and det(R); not a commanded tilt limit.
static const double KINEMATICS_ROTATION_TOLERANCE = 1e-8;
//Relative double roundoff allowance; scale by the quantity's units where used.
static const double KINEMATICS_RELATIVE_ROUNDOFF = 64.0 * DBL_EPSILON;

static inline int kinematics_vector_is_finite(const double vector[3])
{
    return vector != NULL && isfinite(vector[0]) && isfinite(vector[1]) && isfinite(vector[2]);
}

static inline int kinematics_rotation_is_valid(const double rotation[3][3])
{
    if (rotation == NULL) return 0;
    for (int i = 0; i < 3; i++) if (!kinematics_vector_is_finite(rotation[i])) return 0;
    const double (*R)[3] = rotation;
    //R^T R = I; a reflection also needs to fail det(R) = +1 below.
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
        double dot = R[0][i]*R[0][j] + R[1][i]*R[1][j] + R[2][i]*R[2][j];
        if (!isfinite(dot) || fabs(dot - (i == j ? 1.0 : 0.0)) > KINEMATICS_ROTATION_TOLERANCE) return 0;
    }
    double det = R[0][0]*(R[1][1]*R[2][2] - R[1][2]*R[2][1])
               - R[0][1]*(R[1][0]*R[2][2] - R[1][2]*R[2][0])
               + R[0][2]*(R[1][0]*R[2][1] - R[1][1]*R[2][0]);
    return isfinite(det) && fabs(det - 1.0) <= KINEMATICS_ROTATION_TOLERANCE;
}

//Only correct acos-domain overshoot within double roundoff, never a real target.
static inline int kinematics_unit_cosine(double *cosine_value)
{
    if (!isfinite(*cosine_value) || *cosine_value < -1.0 - KINEMATICS_RELATIVE_ROUNDOFF
        || *cosine_value > 1.0 + KINEMATICS_RELATIVE_ROUNDOFF) return 0;
    if (*cosine_value < -1.0) *cosine_value = -1.0;
    if (*cosine_value > 1.0) *cosine_value = 1.0;
    return 1;
}

#endif
