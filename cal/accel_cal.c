#include <stdio.h>
#include <math.h>
#include "accel_cal.h"
#include "inc/imu_config.h"
#include "inc/imu_types.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "string.h"

extern six_pos_cal_t cal_param;

// 从总入口模块获取等待函数
void wait_for_enter(void);

esp_err_t mpu_read_bytes(uint8_t reg, uint8_t *buf, size_t len);

void capture_position(float sample[3]) {
    int32_t sum[3] = {0};
    int valid_samples = 0;
    
    printf("Sampling... ");
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        uint8_t raw[6];
        esp_err_t ret = mpu_read_bytes(REG_ACCEL_XOUT_H, raw, 6);
        
        if (ret == ESP_OK) {
            sum[0] += (int16_t)((raw[0] << 8) | raw[1]);
            sum[1] += (int16_t)((raw[2] << 8) | raw[3]);
            sum[2] += (int16_t)((raw[4] << 8) | raw[5]);
            valid_samples++;
        }
        vTaskDelay(pdMS_TO_TICKS(CALIBRATION_DELAY));
        if ((i + 1) % 100 == 0) printf(".");
    }
    printf("\n");

    if (valid_samples > 0) {
        sample[0] = (float)sum[0] / valid_samples / ACCEL_SCALE_2G;
        sample[1] = (float)sum[1] / valid_samples / ACCEL_SCALE_2G;
        sample[2] = (float)sum[2] / valid_samples / ACCEL_SCALE_2G;
    } else {
        sample[0] = sample[1] = sample[2] = 0.0f;
    }
}

void six_position_accel_calibration(void) {
    float pos[6][3];
    const char *prompt[6] = {
        "Place +Z up (chip facing sky)",
        "Place -Z down (chip facing table)",
        "Place +X down",
        "Place -X up", 
        "Place +Y down",
        "Place -Y up"
    };

    printf("Starting 6-position accelerometer calibration...\n");
    for (int i = 0; i < 6; i++) {
        printf("\n>>> %s\n", prompt[i]);
        wait_for_enter();
        capture_position(pos[i]);
        printf("Sampled: %.3f %.3f %.3f g\n", pos[i][0], pos[i][1], pos[i][2]);
    }

    // 计算校准参数
    cal_param.accel_bias[0] = (pos[2][0] + pos[3][0]) / 2.0f;
    cal_param.accel_scale[0] = fabs((pos[2][0] - pos[3][0]) / 2.0f);
    
    cal_param.accel_bias[1] = (pos[4][1] + pos[5][1]) / 2.0f;
    cal_param.accel_scale[1] = fabs((pos[4][1] - pos[5][1]) / 2.0f);

    cal_param.accel_bias[2] = (pos[0][2] + pos[1][2]) / 2.0f;
    cal_param.accel_scale[2] = fabs((pos[0][2] - pos[1][2]) / 2.0f);

    // 确保标度因数为正
    if (cal_param.accel_scale[0] < 0) cal_param.accel_scale[0] = -cal_param.accel_scale[0];
    if (cal_param.accel_scale[1] < 0) cal_param.accel_scale[1] = -cal_param.accel_scale[1];
    if (cal_param.accel_scale[2] < 0) cal_param.accel_scale[2] = -cal_param.accel_scale[2];

    cal_param.is_calibrated = true;

    printf("\n=== Accelerometer Calibration Results ===\n");
    printf("X: Bias=%.6f, Scale=%.6f\n", cal_param.accel_bias[0], cal_param.accel_scale[0]);
    printf("Y: Bias=%.6f, Scale=%.6f\n", cal_param.accel_bias[1], cal_param.accel_scale[1]);
    printf("Z: Bias=%.6f, Scale=%.6f\n", cal_param.accel_bias[2], cal_param.accel_scale[2]);
}