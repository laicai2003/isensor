#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "string.h"
#include "inc/imu_config.h"
#include "inc/imu_types.h"
#include "drv/flash_storage.h"
#include "cal/accel_cal.h"
#include "cal/gyro_cal.h"
#include "cal/gyro_integration.h"

gyro_integrator_t attitude_integrator; // 全局变量，用于存储当前姿态和时间戳
six_pos_cal_t cal_param = {0};         // 全局变量，用于存储校准参数

/* ==================== I2C 函数 ==================== */
static esp_err_t mpu_write_byte(uint8_t reg, uint8_t val) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, val, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

esp_err_t mpu_read_byte(uint8_t reg, uint8_t *data) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);  // 重复起始
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, data, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}

esp_err_t mpu_read_bytes(uint8_t reg, uint8_t *buf, size_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, buf, len - 1, I2C_MASTER_ACK);
    i2c_master_read_byte(cmd, buf + len - 1, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    return ret;
}


/* ==================== MPU6050 初始化 ==================== */
static esp_err_t __mpu6050_init(void) {
    uint8_t id;
    esp_err_t ret = mpu_read_byte(REG_WHO_AM_I, &id);
    if (ret != ESP_OK || id != MPU_EXPECTED_ID) return ESP_FAIL;

    mpu_write_byte(REG_PWR_MGMT_1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(100));

    mpu_write_byte(REG_SMPLRT_DIV, 39);
    mpu_write_byte(REG_CONFIG, 0x03);
    mpu_write_byte(REG_GYRO_CONFIG, 0x08);  // ±500°/s
    mpu_write_byte(REG_ACCEL_CONFIG, 0x00); // ±2g

    /* 2. 禁用 MPU 内部 I2C Master */
    ret = mpu_write_byte(REG_USER_CTRL, 0x00);
    if (ret != ESP_OK) {
        printf("MPU6050 :Failed to disable MPU internal I2C Master\n");
        return ESP_FAIL;
    }

    /* 3. 启用 BYPASS 模式（关键！） */
    ret = mpu_write_byte(REG_BYPASS, 0x02);
    if (ret != ESP_OK) {
        printf("MPU6050 :Failed to enable BYPASS mode\n");
        return ESP_FAIL;
    }
    return ESP_OK;
}

static void get_accel_data(float *ax, float *ay, float *az) 
{
    uint8_t accel_raw[6];
    if (mpu_read_bytes(REG_ACCEL_XOUT_H, accel_raw, 6) != ESP_OK) {
        printf("❌ Error reading accelerometer data.\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
        *ax = 0.0f;
        *ay = 0.0f;
        *az = 0.0f;
        return;
    }
    if (cal_param.is_calibrated) {
        int16_t raw_ax = ((int16_t)(accel_raw[0] << 8 | accel_raw[1])) - cal_param.accel_bias[0];
        int16_t raw_ay = ((int16_t)(accel_raw[2] << 8 | accel_raw[3])) - cal_param.accel_bias[1];
        int16_t raw_az = ((int16_t)(accel_raw[4] << 8 | accel_raw[5])) - cal_param.accel_bias[2];

        // 应用比例因子
        *ax = (float)raw_ax / cal_param.accel_scale[0];
        *ay = (float)raw_ay / cal_param.accel_scale[1];
        *az = (float)raw_az / cal_param.accel_scale[2];
    } else {
        *ax = ((float)((int16_t)(accel_raw[0] << 8 | accel_raw[1]))) / ACCEL_SCALE_2G;
        *ay = ((float)((int16_t)(accel_raw[2] << 8 | accel_raw[3]))) / ACCEL_SCALE_2G;
        *az = ((float)((int16_t)(accel_raw[4] << 8 | accel_raw[5]))) / ACCEL_SCALE_2G;
    }
}
void imu_acc_get(float *roll, float *pitch)
{
    float ax, ay, az;
    get_accel_data(&ax, &ay, &az);
    //计算由加速度计得到的俯仰角和横滚角
    float roll_acc = atan2f(ay, az) * 180.0f / M_PI;
    float pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / M_PI;
    *roll = roll_acc;
    *pitch = pitch_acc;
}
static inline void adjust_gyro_data(int16_t gyro_raw[3], float *gx, float *gy, float *gz, float temp_c) {
    // if (cal_param.is_calibrated) {
    //     // 应用零偏校准
    //     *gx -= cal_param.gyro_bias[0];
    //     *gy -= cal_param.gyro_bias[1];
    //     *gz -= cal_param.gyro_bias[2];

    //     // 应用温度补偿
    //     float temp_diff = temp_c - 25.0f; // 使用校准时的参考温度
    //     *gx -= cal_param.gyro_temp_coeff[0] * temp_diff;
    //     *gy -= cal_param.gyro_temp_coeff[1] * temp_diff;
    //     *gz -= cal_param.gyro_temp_coeff[2] * temp_diff;
    // }
    if (cal_param.is_calibrated) {
        float raw_gx = (float)gyro_raw[0];
        float raw_gy = (float)gyro_raw[1];
        float raw_gz = (float)gyro_raw[2];

        // 应用零偏校准
        float corrected_gx = raw_gx - cal_param.gyro_bias[0];
        float corrected_gy = raw_gy - cal_param.gyro_bias[1];
        float corrected_gz = raw_gz - cal_param.gyro_bias[2];

        // 应用温度补偿
        float temp_diff = temp_c - 25.0f; // 使用校准时的参考温度
        corrected_gx -= cal_param.gyro_temp_coeff[0] * temp_diff;
        corrected_gy -= cal_param.gyro_temp_coeff[1] * temp_diff;
        corrected_gz -= cal_param.gyro_temp_coeff[2] * temp_diff;

        // 转换为度/秒
        *gx = corrected_gx / GYRO_SCALE_500;
        *gy = corrected_gy / GYRO_SCALE_500;
        *gz = corrected_gz / GYRO_SCALE_500;
    } else {
        *gx = ((float)gyro_raw[0]) / GYRO_SCALE_500;
        *gy = ((float)gyro_raw[1]) / GYRO_SCALE_500;
        *gz = ((float)gyro_raw[2]) / GYRO_SCALE_500;
    }
}
static void get_gyro_data(float *gx, float *gy, float *gz, float *temp_c) 
{
    int16_t gyro_raw[3];
    if (read_gyro_and_temp(gyro_raw, temp_c) != ESP_OK) {
        printf("❌ Error reading gyro and temp data.\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
        *gx = 0.0f;
        *gy = 0.0f;
        *gz = 0.0f;
        return;
    }
    adjust_gyro_data(gyro_raw, gx, gy, gz, *temp_c);
}
void mpu6050_read_6(float *ax, float *ay, float *az,
                    float *gx, float *gy, float *gz)
{
    float _temp_c;
    get_gyro_data(gx, gy, gz, &_temp_c);
    get_accel_data(ax, ay, az);
}
// 在数据读取循环中（比如在 imu_task() 中）
void imu_task(void *arg) {
    static int counter = 0;
    printf("\n=== IMU Data Output (Calibrated) ===\n");
    
    while (1) {
        // uint8_t ch;
        // if (uart_read_bytes(UART_PORT_NUM, &ch, 1, pdMS_TO_TICKS(10)) > 0) {
        //     printf("Exit requested.\n");
        //     break;
        // }

        // ... 读取传感器数据的代码 ...
        float gx, gy, gz, temp_c;
        get_gyro_data(&gx, &gy, &gz, &temp_c);

        // 更新姿态（使用校准后的陀螺仪数据）
        int64_t current_time = esp_timer_get_time();
        update_gyro_attitude(&attitude_integrator, gx, gy, gz, current_time);


        float roll_acc, pitch_acc;
        // 处理加速度计数据（应用校准）
        imu_acc_get(&roll_acc, &pitch_acc);

        counter ++;
        if (counter % 200 == 0) { // 每200次输出一次
            printf("count: %d | Gyr: [%.2f, %.2f, %.2f] °/s | ", counter, gx, gy, gz);
            printf("Temp: %.2f°C \n", temp_c);
            printf("Att: R:%.1f° P:%.1f° Y:%.1f°\n", 
                   attitude_integrator.roll, 
                   attitude_integrator.pitch, 
                   attitude_integrator.yaw);
            printf("Acc: R:%.1f° P:%.1f°\n", roll_acc, pitch_acc);
        }

        vTaskDelay(pdMS_TO_TICKS(10)); // 更频繁的更新，提高姿态精度
    }
}

static void i2c_master_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_IO,
        .scl_io_num = I2C_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

void mpu6050_init(void)
{
    i2c_master_init();
    __mpu6050_init();

    printf("IMU System Started (ESP-IDF v6.0.1)\n");
    int ret = load_calibration_params();
    if (ret == ESP_OK) {
        printf("✅ Loaded existing calibration from NVS.\n");
        printf("acc bias: [%.2f, %.2f, %.2f]\n", 
               cal_param.accel_bias[0], cal_param.accel_bias[1], cal_param.accel_bias[2]);
        printf("acc scale: [%.6f, %.6f, %.6f]\n", 
               cal_param.accel_scale[0], cal_param.accel_scale[1], cal_param.accel_scale[2]);
    } else {
        printf("❌ NVS read error: %s....\n", esp_err_to_name(ret));
        return ;
    }
    printf("\nNow starting gyroscope calibration...\n");
    gyro_bias_calibration();
    cal_param.is_calibrated = true;
    // 初始化姿态解算器
    init_gyro_integrator(&attitude_integrator);
}
// 在 app_main() 或初始化函数中
void app_mpu6050(void) {
    mpu6050_init();
    xTaskCreate(imu_task, "app_mpu6050", 4096*2, NULL, 5, NULL);
}

void app_main_bak(void) {
    i2c_master_init();
    mpu6050_init();

    printf("IMU System Started (ESP-IDF v6.0.1)\n");

    int ret = load_calibration_params();
    if (ret == ESP_OK) {
        printf("✅ Loaded existing calibration from NVS.\n");
        printf("Gyro bias: [%.2f, %.2f, %.2f]\n", 
               cal_param.gyro_bias[0], cal_param.gyro_bias[1], cal_param.gyro_bias[2]);
        printf("Gyro temp coeff: [%.6f, %.6f, %.6f]\n", 
               cal_param.gyro_temp_coeff[0], cal_param.gyro_temp_coeff[1], cal_param.gyro_temp_coeff[2]);
    } else if (ret == ESP_ERR_NOT_FOUND) {
        printf("⚠️  No calibration found. Starting full calibration...\n");
        six_position_accel_calibration();
        
        printf("\nNow starting gyroscope calibration...\n");
        gyro_bias_calibration();
        
        printf("\nWould you like to perform temperature coefficient calibration? (y/N): ");
        uint8_t ch;
        if (uart_read_bytes(UART_PORT_NUM, &ch, 1, pdMS_TO_TICKS(2000)) > 0 && 
            (ch == 'y' || ch == 'Y')) {
            gyro_temp_coeff_calibration();
        } else {
            // 如果跳过温度校准，将系数设为0
            for (int i = 0; i < 3; i++) {
                cal_param.gyro_temp_coeff[i] = 0.0f;
            }
            printf("Temperature compensation skipped, coefficients set to 0.\n");
        }
        
        save_calibration_params();
    } else {
        printf("❌ NVS read error: %s. Starting calibration...\n", esp_err_to_name(ret));
        six_position_accel_calibration();
        
        printf("\nNow starting gyroscope calibration...\n");
        gyro_bias_calibration();
        
        printf("\nWould you like to perform temperature coefficient calibration? (y/N): ");
        uint8_t ch;
        if (uart_read_bytes(UART_PORT_NUM, &ch, 1, pdMS_TO_TICKS(2000)) > 0 && 
            (ch == 'y' || ch == 'Y')) {
            gyro_temp_coeff_calibration();
        } else {
            for (int i = 0; i < 3; i++) {
                cal_param.gyro_temp_coeff[i] = 0.0f;
            }
            printf("Temperature compensation skipped, coefficients set to 0.\n");
        }
        
        save_calibration_params();
    }

    imu_task(NULL);

    printf("\nRe-calibrate? (y/N): ");
    uint8_t ch;
    if (uart_read_bytes(UART_PORT_NUM, &ch, 1, pdMS_TO_TICKS(2000)) > 0 && 
        (ch == 'y' || ch == 'Y')) {
        six_position_accel_calibration();
        
        printf("\nNow starting gyroscope calibration...\n");
        gyro_bias_calibration();
        
        printf("\nWould you like to perform temperature coefficient calibration? (y/N): ");
        if (uart_read_bytes(UART_PORT_NUM, &ch, 1, pdMS_TO_TICKS(2000)) > 0 && 
            (ch == 'y' || ch == 'Y')) {
            gyro_temp_coeff_calibration();
        } else {
            for (int i = 0; i < 3; i++) {
                cal_param.gyro_temp_coeff[i] = 0.0f;
            }
            printf("Temperature compensation skipped, coefficients set to 0.\n");
        }
        
        save_calibration_params();
        imu_task(NULL);
    }
}