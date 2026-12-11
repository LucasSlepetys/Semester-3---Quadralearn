#ifndef ODOMETRY_MATH_TRANSFORMS_H
#define ODOMETRY_MATH_TRANSFORMS_H

#ifdef __cplusplus
extern "C" {
#endif

#define ODOM_PI     3.14159265358979323846
#define ODOM_TWO_PI 6.28318530717958647692

typedef struct {
    double x;
    double y;
    double z;
} Vec3;

typedef struct {
    double m[3][3]; /* Row-major: m[row][col] */
} Mat3;

Vec3 vec3_make(double x, double y, double z);
Vec3 vec3_add(Vec3 a, Vec3 b);
Vec3 vec3_sub(Vec3 a, Vec3 b);
Vec3 vec3_scale(Vec3 v, double s);
double vec3_norm(Vec3 v);

double wrap_angle_rad(double alpha);

Mat3 mat3_r_x(double phi_rad);
Mat3 mat3_r_y(double theta_rad);
Mat3 mat3_r_z(double psi_rad);
Mat3 mat3_r_tilt(double phi_rad, double theta_rad);
Mat3 mat3_o_r_b(double roll_rad, double pitch_rad, double yaw_rad);
Mat3 mat3_mul(Mat3 a, Mat3 b);
Vec3 mat3_mul_vec3(Mat3 m, Vec3 v);

Vec3 level_foot_vector(double roll_rad, double pitch_rad, Vec3 foot_body);

#ifdef __cplusplus
}
#endif

#endif /* ODOMETRY_MATH_TRANSFORMS_H */
