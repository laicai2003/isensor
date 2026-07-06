#ifndef IMU_TYPES_H
#define IMU_TYPES_H

/* ==================== 数据结构 ==================== */
typedef struct {
    float accel_bias[3];
    float accel_scale[3];
    float gyro_bias[3];           // 陀螺仪零偏
    float gyro_temp_coeff[3];     // 陀螺仪温度系数 [X, Y, Z]
    bool is_calibrated;
} six_pos_cal_t;

extern six_pos_cal_t cal_param;

#endif /* IMU_TYPES_H */