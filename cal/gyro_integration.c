#include "gyro_integration.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

// 初始化姿态解算器
void init_gyro_integrator(gyro_integrator_t* integrator) {
    if (!integrator) return;
    
    integrator->q.w = 1.0f;
    integrator->q.x = 0.0f;
    integrator->q.y = 0.0f;
    integrator->q.z = 0.0f;
    
    integrator->roll = 0.0f;
    integrator->pitch = 0.0f;
    integrator->yaw = 0.0f;
    
    // 使用当前时间作为初始时间戳
    integrator->last_timestamp_us = esp_timer_get_time();
    integrator->initialized = true;
    
    printf("Gyro integrator initialized.\n");
}

void update_gyro_attitude(gyro_integrator_t* integrator, 
                         float gyro_x, float gyro_y, float gyro_z, 
                         int64_t current_timestamp_us) {
    if (!integrator) return;
    
    // 计算时间差（秒）
    float dt = (current_timestamp_us - integrator->last_timestamp_us) / 1000000.0f;
    integrator->last_timestamp_us = current_timestamp_us;
    
    // 时间间隔验证
    if (dt <= 0.0f || dt > 0.1f) {  // 限制最大时间间隔为100ms
        if (dt > 0.1f) {
            printf("Warning: Large time gap detected (%.3fs), resetting integrator.\n", dt);
            init_gyro_integrator(integrator); // 重置积分器
        }
        return;
    }
    
    // 角速度转弧度/秒
    float wx = gyro_x * M_PI / 180.0f;
    float wy = gyro_y * M_PI / 180.0f;
    float wz = gyro_z * M_PI / 180.0f;
    
    // 四元数微分更新
    float half_dt = dt * 0.5f;
    
    // 计算四元数增量
    float dq_w = (-wx * integrator->q.x - wy * integrator->q.y - wz * integrator->q.z) * half_dt;
    float dq_x = (wx * integrator->q.w + wz * integrator->q.y - wy * integrator->q.z) * half_dt;
    float dq_y = (wy * integrator->q.w - wz * integrator->q.x + wx * integrator->q.z) * half_dt;
    float dq_z = (wz * integrator->q.w + wy * integrator->q.x - wx * integrator->q.y) * half_dt;
    
    // 更新四元数
    float new_w = integrator->q.w + dq_w;
    float new_x = integrator->q.x + dq_x;
    float new_y = integrator->q.y + dq_y;
    float new_z = integrator->q.z + dq_z;
    
    // 归一化四元数
    float norm_sq = new_w * new_w + new_x * new_x + new_y * new_y + new_z * new_z;
    if (norm_sq > 0.0f) {
        float inv_norm = 1.0f / sqrtf(norm_sq);
        integrator->q.w = new_w * inv_norm;
        integrator->q.x = new_x * inv_norm;
        integrator->q.y = new_y * inv_norm;
        integrator->q.z = new_z * inv_norm;
    }
    
    // 四元数转欧拉角 (ZYX顺序)
    float q0 = integrator->q.w;
    float q1 = integrator->q.x;
    float q2 = integrator->q.y;
    float q3 = integrator->q.z;
    
    // Roll (x-axis rotation)
    float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    integrator->roll = atan2f(sinr_cosp, cosr_cosp) * 180.0f / M_PI;
    
    // Pitch (y-axis rotation)
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (sinp >= 1.0f) {
        integrator->pitch = 90.0f; // 俯仰角限制在±90度
    } else if (sinp <= -1.0f) {
        integrator->pitch = -90.0f;
    } else {
        integrator->pitch = asinf(sinp) * 180.0f / M_PI;
    }
    
    // Yaw (z-axis rotation)
    float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    integrator->yaw = atan2f(siny_cosp, cosy_cosp) * 180.0f / M_PI;
}

void get_current_euler_angles(gyro_integrator_t* integrator, 
                             float* roll, float* pitch, float* yaw) {
    if (!integrator) return;
    
    if (roll) *roll = integrator->roll;
    if (pitch) *pitch = integrator->pitch;
    if (yaw) *yaw = integrator->yaw;
}

void get_current_quaternion(gyro_integrator_t* integrator, 
                           quaternion_t* quat) {
    if (!integrator || !quat) return;
    
    *quat = integrator->q;
}

void reset_gyro_integrator(gyro_integrator_t* integrator) {
    if (!integrator) return;
    
    init_gyro_integrator(integrator);
}

void print_attitude_info(gyro_integrator_t* integrator) {
    if (!integrator) return;
    
    printf("Attitude - Roll: %.2f°, Pitch: %.2f°, Yaw: %.2f°\n",
           integrator->roll, integrator->pitch, integrator->yaw);
}