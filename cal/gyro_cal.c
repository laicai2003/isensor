#include <stdio.h>
#include <math.h>
#include "gyro_cal.h"
#include "inc/imu_config.h"
#include "inc/imu_types.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "string.h"

extern six_pos_cal_t cal_param;

// 从总入口模块获取等待函数
void wait_for_enter(void);

esp_err_t mpu_read_bytes(uint8_t reg, uint8_t *buf, size_t len);
esp_err_t mpu_read_byte(uint8_t reg, uint8_t *data);

// 读取陀螺仪和温度数据
esp_err_t read_gyro_and_temp(int16_t gyro[3], float *temp_c) {
    uint8_t raw[8];
    esp_err_t ret = mpu_read_bytes(REG_GYRO_XOUT_H, raw, 8);
    if (ret != ESP_OK) return ret;
    
    gyro[0] = (int16_t)((raw[0] << 8) | raw[1]);
    gyro[1] = (int16_t)((raw[2] << 8) | raw[3]);
    gyro[2] = (int16_t)((raw[4] << 8) | raw[5]);
    
    int16_t temp_raw = (int16_t)((raw[6] << 8) | raw[7]);
    *temp_c = temp_raw / TEMP_SENSITIVITY + TEMP_OFFSET;
    
    return ESP_OK;
}

void gyro_bias_calibration(void) {
    printf("Starting gyroscope bias calibration...\n");
    printf("Please keep the sensor completely still for 5 seconds.\n");
    printf("Do not touch or move the device during this time.\n");
    
    int64_t gyro_sum[3] = {0};
    double temp_sum = 0.0f;
    int valid_samples = 0;
    float caled_gyro_bias[3] = {-144.27 ,-9.89, 10.02};
    // 等待稳定
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    printf("陀螺仪校准中... ");
    for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
        int16_t gyro_raw[3];
        float temp_c;
        esp_err_t ret = read_gyro_and_temp(gyro_raw, &temp_c);
        
        if (ret == ESP_OK) {
            gyro_sum[0] += gyro_raw[0];
            gyro_sum[1] += gyro_raw[1];
            gyro_sum[2] += gyro_raw[2];
            temp_sum += temp_c;
            valid_samples++;
        }
        vTaskDelay(pdMS_TO_TICKS(GYRO_CALIBRATION_DELAY));
        if ((i + 1) % 200 == 0) printf(".");
    }
    printf("valid_samples=%d\n", valid_samples);

    if (valid_samples > 0) {
        cal_param.gyro_bias[0] = (float)gyro_sum[0] / valid_samples;
        cal_param.gyro_bias[1] = (float)gyro_sum[1] / valid_samples;
        cal_param.gyro_bias[2] = (float)gyro_sum[2] / valid_samples;
        
        float avg_temp = temp_sum / valid_samples;
        printf("Average temperature during calibration: %.2f°C\n", avg_temp);
        
        // 初始化温度系数为0（需要在不同温度下重新标定才能获得准确系数）
        for (int i = 0; i < 3; i++) {
            cal_param.gyro_temp_coeff[i] = 0.0f;
        }
        
        printf("Gyroscope bias calculated: \n");
        printf("X: %.2f, Y: %.2f, Z: %.2f (LSB)\n", 
               cal_param.gyro_bias[0], cal_param.gyro_bias[1], cal_param.gyro_bias[2]);
        
        printf("经验陀螺仪零偏值: [%.2f, %.2f, %.2f] (LSB)\n", 
               caled_gyro_bias[0], caled_gyro_bias[1], caled_gyro_bias[2]);
        cal_param.gyro_bias[0] = cal_param.gyro_bias[0]*0.5 + caled_gyro_bias[0]*0.5;
        cal_param.gyro_bias[1] = cal_param.gyro_bias[1]*0.5 + caled_gyro_bias[1]*0.5;
        cal_param.gyro_bias[2] = cal_param.gyro_bias[2]*0.5 + caled_gyro_bias[2]*0.5;
        printf("最终陀螺仪零偏值: [%.2f, %.2f, %.2f] (LSB)\n", 
               cal_param.gyro_bias[0], cal_param.gyro_bias[1], cal_param.gyro_bias[2]);
    } else {
        printf("Failed to collect gyroscope data.\n");
        cal_param.gyro_bias[0] = caled_gyro_bias[0];
        cal_param.gyro_bias[1] = caled_gyro_bias[1];    
        cal_param.gyro_bias[2] = caled_gyro_bias[2];
        printf("Using default gyroscope bias: [%.2f, %.2f, %.2f] (LSB)\n", 
               cal_param.gyro_bias[0], cal_param.gyro_bias[1], cal_param.gyro_bias[2]);
    }
}

void gyro_temp_coeff_calibration(void) {
    printf("\nStarting gyroscope temperature coefficient calibration...\n");
    printf("This requires temperature changes. Place in different temperatures.\n");
    printf("Recommended: Room temperature -> Warmer place -> Cooler place\n");
    
    float initial_temps[3];
    int16_t initial_gyros[3];
    
    // 采集初始数据
    read_gyro_and_temp(initial_gyros, &initial_temps[0]);
    initial_temps[1] = initial_temps[0];
    initial_temps[2] = initial_temps[0];
    
    printf("Initial temperature: %.2f°C\n", initial_temps[0]);
    printf("Initial gyro readings: X=%.2f, Y=%.2f, Z=%.2f\n", 
           (float)initial_gyros[0] - cal_param.gyro_bias[0],
           (float)initial_gyros[1] - cal_param.gyro_bias[1],
           (float)initial_gyros[2] - cal_param.gyro_bias[2]);
    
    printf("Please change the temperature now and press ENTER when ready...\n");
    wait_for_enter();
    
    // 采集第二个温度点数据
    float new_temp;
    int16_t new_gyro[3];
    read_gyro_and_temp(new_gyro, &new_temp);
    
    printf("New temperature: %.2f°C\n", new_temp);
    printf("Temperature difference: %.2f°C\n", new_temp - initial_temps[0]);
    
    // 计算温度系数 (单位: LSB/°C)
    for (int i = 0; i < 3; i++) {
        float initial_bias_corrected = (float)initial_gyros[i] - cal_param.gyro_bias[i];
        float new_bias_corrected = (float)new_gyro[i] - cal_param.gyro_bias[i];
        float temp_diff = new_temp - initial_temps[0];
        
        if (fabs(temp_diff) > 0.1f) {  // 避免除以接近0的数
            cal_param.gyro_temp_coeff[i] = (new_bias_corrected - initial_bias_corrected) / temp_diff;
        } else {
            cal_param.gyro_temp_coeff[i] = 0.0f;  // 如果温度变化太小，保持为0
        }
    }
    
    printf("Calculated temperature coefficients:\n");
    printf("X: %.6f LSB/°C, Y: %.6f LSB/°C, Z: %.6f LSB/°C\n",
           cal_param.gyro_temp_coeff[0], cal_param.gyro_temp_coeff[1], cal_param.gyro_temp_coeff[2]);
}