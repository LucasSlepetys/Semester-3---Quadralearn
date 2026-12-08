#include "math_transforms.h"
#include <math.h>

Vec3 vec3_make(double x, double y, double z)
{
    Vec3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

Vec3 vec3_add(Vec3 a, Vec3 b)
{
    Vec3 v;
    v.x = a.x + b.x;
    v.y = a.y + b.y;
    v.z = a.z + b.z;
    return v;
}

Vec3 vec3_sub(Vec3 a, Vec3 b)
{
    Vec3 v;
    v.x = a.x - b.x;
    v.y = a.y - b.y;
    v.z = a.z - b.z;
    return v;
}

Vec3 vec3_scale(Vec3 v, double s)
{
    Vec3 res;
    res.x = v.x * s;
    res.y = v.y * s;
    res.z = v.z * s;
    return res;
}

double vec3_norm(Vec3 v)
{
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

double wrap_angle_rad(double alpha)
{
    double w;
    if (!isfinite(alpha)) {
        return alpha;
    }
    if (alpha >= -ODOM_PI && alpha <= ODOM_PI) {
        return alpha;
    }
    w = fmod(alpha + ODOM_PI, ODOM_TWO_PI);
    if (w < 0.0) {
        w += ODOM_TWO_PI;
    }
    return w - ODOM_PI;
}

Mat3 mat3_r_x(double phi_rad)
{
    double c = cos(phi_rad);
    double s = sin(phi_rad);
    Mat3 r;
    r.m[0][0] = 1.0;
    r.m[0][1] = 0.0;
    r.m[0][2] = 0.0;
    r.m[1][0] = 0.0;
    r.m[1][1] = c;
    r.m[1][2] = -s;
    r.m[2][0] = 0.0;
    r.m[2][1] = s;
    r.m[2][2] = c;
    return r;
}

Mat3 mat3_r_y(double theta_rad)
{
    double c = cos(theta_rad);
    double s = sin(theta_rad);
    Mat3 r;
    r.m[0][0] = c;
    r.m[0][1] = 0.0;
    r.m[0][2] = s;
    r.m[1][0] = 0.0;
    r.m[1][1] = 1.0;
    r.m[1][2] = 0.0;
    r.m[2][0] = -s;
    r.m[2][1] = 0.0;
    r.m[2][2] = c;
    return r;
}

Mat3 mat3_r_z(double psi_rad)
{
    double c = cos(psi_rad);
    double s = sin(psi_rad);
    Mat3 r;
    r.m[0][0] = c;
    r.m[0][1] = -s;
    r.m[0][2] = 0.0;
    r.m[1][0] = s;
    r.m[1][1] = c;
    r.m[1][2] = 0.0;
    r.m[2][0] = 0.0;
    r.m[2][1] = 0.0;
    r.m[2][2] = 1.0;
    return r;
}

Mat3 mat3_r_tilt(double phi_rad, double theta_rad)
{
    return mat3_mul(mat3_r_y(theta_rad), mat3_r_x(phi_rad));
}

Mat3 mat3_o_r_b(double roll_rad, double pitch_rad, double yaw_rad)
{
    return mat3_mul(mat3_r_z(yaw_rad), mat3_r_tilt(roll_rad, pitch_rad));
}

Mat3 mat3_mul(Mat3 a, Mat3 b)
{
    Mat3 res;
    int i;
    int j;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            res.m[i][j] = a.m[i][0] * b.m[0][j] +
                          a.m[i][1] * b.m[1][j] +
                          a.m[i][2] * b.m[2][j];
        }
    }
    return res;
}

Vec3 mat3_mul_vec3(Mat3 m, Vec3 v)
{
    Vec3 res;
    res.x = m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z;
    res.y = m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z;
    res.z = m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z;
    return res;
}

Vec3 level_foot_vector(double roll_rad, double pitch_rad, Vec3 foot_body)
{
    return mat3_mul_vec3(mat3_r_tilt(roll_rad, pitch_rad), foot_body);
}
