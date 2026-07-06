#ifndef GYRO_INTEGRATION_H
#define GYRO_INTEGRATION_H

#include "esp_timer.h"  // 用于获取时间戳
#include <stdint.h>

// 四元数结构体
typedef struct {
    float w, x, y, z;
} quaternion_t;

// 姿态解算器结构体
typedef struct {
    quaternion_t q;             // 当前姿态四元数
    float roll;                 // 横滚角 (度)
    float pitch;                // 俯仰角 (度)  
    float yaw;                  // 偏航角 (度)
    int64_t last_timestamp_us;  // 上次更新的时间戳 (微秒)
    bool initialized;           // 是否已初始化
} gyro_integrator_t;

// 初始化姿态解算器
void init_gyro_integrator(gyro_integrator_t* integrator);

// 更新姿态（传入校准后的陀螺仪数据和时间戳）
void update_gyro_attitude(gyro_integrator_t* integrator, 
                         float gyro_x, float gyro_y, float gyro_z, 
                         int64_t current_timestamp_us);

// 获取当前欧拉角
void get_current_euler_angles(gyro_integrator_t* integrator, 
                             float* roll, float* pitch, float* yaw);

// 获取当前四元数
void get_current_quaternion(gyro_integrator_t* integrator, 
                           quaternion_t* quat);

// 重置姿态到初始状态
void reset_gyro_integrator(gyro_integrator_t* integrator);

// 打印当前姿态信息
void print_attitude_info(gyro_integrator_t* integrator);

#endif /* GYRO_INTEGRATION_H */