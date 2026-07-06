#include "mahony.h"
#include <math.h>

static inline float inv_sqrt(float x)
{
    return 1.0f / sqrtf(x);
}

void Mahony_Init(MahonyAHRS_t *ahrs, float Kp, float Ki)
{
    ahrs->q0 = 1.0f;
    ahrs->q1 = 0.0f;
    ahrs->q2 = 0.0f;
    ahrs->q3 = 0.0f;

    ahrs->Kp = Kp;
    ahrs->Ki = Ki;

    ahrs->exInt = 0.0f;
    ahrs->eyInt = 0.0f;
    ahrs->ezInt = 0.0f;
}

void Mahony_Update9DOF(MahonyAHRS_t *ahrs,
                       float gx, float gy, float gz,
                       float ax, float ay, float az,
                       float mx, float my, float mz,
                       float dt)
{
    float q0 = ahrs->q0;
    float q1 = ahrs->q1;
    float q2 = ahrs->q2;
    float q3 = ahrs->q3;

    float norm;
    float hx, hy, hz;
    float bx, bz;
    float vx, vy, vz;
    float wx, wy, wz;
    float ex, ey, ez;

    /* ---------- 1. 加速度归一化 ---------- */
    norm = inv_sqrt(ax * ax + ay * ay + az * az);
    ax *= norm;
    ay *= norm;
    az *= norm;

    /* ---------- 2. 磁力计归一化 ---------- */
    norm = inv_sqrt(mx * mx + my * my + mz * mz);
    mx *= norm;
    my *= norm;
    mz *= norm;

    /* ---------- 3. 地磁向量旋转到机体坐标 ---------- */
    hx = 2.0f * (mx * (0.5f - q2*q2 - q3*q3)
               + my * (q1*q2 - q0*q3)
               + mz * (q1*q3 + q0*q2));

    hy = 2.0f * (mx * (q1*q2 + q0*q3)
               + my * (0.5f - q1*q1 - q3*q3)
               + mz * (q2*q3 - q0*q1));

    hz = 2.0f * (mx * (q1*q3 - q0*q2)
               + my * (q2*q3 + q0*q1)
               + mz * (0.5f - q1*q1 - q2*q2));

    bx = sqrtf(hx * hx + hy * hy);
    bz = hz;

    /* ---------- 4. 重力 & 地磁估计 ---------- */
    vx = 2.0f * (q1*q3 - q0*q2);
    vy = 2.0f * (q0*q1 + q2*q3);
    vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

    wx = 2.0f * bx * (0.5f - q2*q2 - q3*q3)
       + 2.0f * bz * (q1*q3 - q0*q2);

    wy = 2.0f * bx * (q1*q2 - q0*q3)
       + 2.0f * bz * (q0*q1 + q2*q3);

    wz = 2.0f * bx * (q0*q2 + q1*q3)
       + 2.0f * bz * (0.5f - q1*q1 - q2*q2);

    /* ---------- 5. 叉积求误差 ---------- */
    ex = (ay * vz - az * vy) + (my * wz - mz * wy);
    ey = (az * vx - ax * vz) + (mz * wx - mx * wz);
    ez = (ax * vy - ay * vx) + (mx * wy - my * wx);

    /* ---------- 6. PI 积分 ---------- */
    ahrs->exInt += ex * dt;
    ahrs->eyInt += ey * dt;
    ahrs->ezInt += ez * dt;

    /* ---------- 7. 修正角速度 ---------- */
    gx += ahrs->Kp * ex + ahrs->Ki * ahrs->exInt;
    gy += ahrs->Kp * ey + ahrs->Ki * ahrs->eyInt;
    gz += ahrs->Kp * ez + ahrs->Ki * ahrs->ezInt;

    /* ---------- 8. 四元数积分 ---------- */
    q0 += (-q1 * gx - q2 * gy - q3 * gz) * 0.5f * dt;
    q1 += ( q0 * gx + q2 * gz - q3 * gy) * 0.5f * dt;
    q2 += ( q0 * gy - q1 * gz + q3 * gx) * 0.5f * dt;
    q3 += ( q0 * gz + q1 * gy - q2 * gx) * 0.5f * dt;

    /* ---------- 9. 归一化 ---------- */
    norm = inv_sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    ahrs->q0 = q0 * norm;
    ahrs->q1 = q1 * norm;
    ahrs->q2 = q2 * norm;
    ahrs->q3 = q3 * norm;
}

void Mahony_GetEuler(const MahonyAHRS_t *ahrs,
                     float *roll,
                     float *pitch,
                     float *yaw)
{
    *roll  = atan2f(2.0f * (ahrs->q0 * ahrs->q1 +
                            ahrs->q2 * ahrs->q3),
                    1.0f - 2.0f * (ahrs->q1 * ahrs->q1 +
                                   ahrs->q2 * ahrs->q2)) * 57.29578f;

    *pitch = asinf(2.0f * (ahrs->q0 * ahrs->q2 -
                           ahrs->q3 * ahrs->q1)) * 57.29578f;

    *yaw   = atan2f(2.0f * (ahrs->q0 * ahrs->q3 +
                            ahrs->q1 * ahrs->q2),
                    1.0f - 2.0f * (ahrs->q2 * ahrs->q2 +
                                   ahrs->q3 * ahrs->q3)) * 57.29578f;
}
