#ifndef DATA_TYPES_H
#define DATA_TYPES_H
#include <stdint.h>
typedef struct {
    int64_t timestamp_us;
    float bx, by, bz;   // 单位 μT
} up_hmc_data_t;
typedef struct {
    int64_t timestamp_us;
    float ax, ay, az;   // 单位 m/s²
    float gx, gy, gz;   // 单位 °/s
} up_imu_data_t;
typedef struct {
    int64_t timestamp_us;
    float roll_imu, pitch_imu, yaw_imu;   // 单位 °，翻滚角、俯仰角、航向角
    float roll_hbf, pitch_hbf, yaw_hbf;   //互补滤波计算结果
    float roll_mho, pitch_mho, yaw_mho;   //mahony滤波计算结果
} up_euler_data_t;

typedef struct {
    bool allen_s;
    bool mag_adj_s;
    float alpha;
    float ki,kp;
} ctrl_param_t;

#endif // DATA_TYPES_H