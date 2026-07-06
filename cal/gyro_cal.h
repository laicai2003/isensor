#ifndef GYRO_CAL_H
#define GYRO_CAL_H
#include "esp_err.h"
// 读取陀螺仪和温度数据
esp_err_t read_gyro_and_temp(int16_t gyro[3], float *temp_c);

// 执行陀螺仪零偏校准
void gyro_bias_calibration(void);

// 执行陀螺仪温度系数校准
void gyro_temp_coeff_calibration(void);

#endif /* GYRO_CAL_H */