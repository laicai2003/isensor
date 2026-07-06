#ifndef IMU_CONFIG_H
#define IMU_CONFIG_H

/* ==================== 硬件配置 ==================== */
#include "driver/gpio.h"
#define I2C_MASTER_NUM   I2C_NUM_1
#define I2C_SDA_IO       GPIO_NUM_18
#define I2C_SCL_IO       GPIO_NUM_19
#define I2C_FREQ_HZ      400000

#define UART_PORT_NUM    UART_NUM_0
#define UART_TXD_PIN     GPIO_NUM_1
#define UART_RXD_PIN     GPIO_NUM_3
#define UART_BAUD_RATE   115200
#define BUF_SIZE         (1024)

#define MPU_ADDR         0x68
#define REG_WHO_AM_I     0x75
#define REG_PWR_MGMT_1   0x6B
#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_TEMP_OUT_H   0x41
#define REG_GYRO_XOUT_H  0x43
#define REG_USER_CTRL    0x6A
#define REG_BYPASS       0x37
#define MPU_EXPECTED_ID  0x68

/* ==================== 量程定义 ==================== */
#define ACCEL_SCALE_2G   16384.0f   // ±2g
#define GYRO_SCALE_500   65.5f      // ±500°/s

/* ==================== 采样参数 ==================== */
#define CALIBRATION_SAMPLES 500
#define CALIBRATION_DELAY   10
#define GYRO_CALIBRATION_SAMPLES 1000  // 陀螺仪需要更多样本
#define GYRO_CALIBRATION_DELAY   5     // 更快的采样频率

/* ==================== 温度补偿参数 ==================== */
#define TEMP_SENSITIVITY 333.87f      // MPU6050 温度灵敏度 (LSB/°C)
#define TEMP_OFFSET      25.0f        // MPU6050 温度偏移 (°C)

#endif /* IMU_CONFIG_H */