#ifndef MAHONY_H
#define MAHONY_H

#include <stdint.h>

typedef struct {
    float q0;
    float q1;
    float q2;
    float q3;

    float Kp;
    float Ki;
    float exInt;
    float eyInt;
    float ezInt;
} MahonyAHRS_t;

void Mahony_Init(MahonyAHRS_t *ahrs,
                 float Kp,
                 float Ki);

void Mahony_Update9DOF(MahonyAHRS_t *ahrs,
                       float gx, float gy, float gz,
                       float ax, float ay, float az,
                       float mx, float my, float mz,
                       float dt);

void Mahony_GetEuler(const MahonyAHRS_t *ahrs,
                     float *roll,
                     float *pitch,
                     float *yaw);

#endif