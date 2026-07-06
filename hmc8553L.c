#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <math.h>
extern void imu_acc_get(float *roll, float *pitch);
#define I2C_NUM      I2C_NUM_1
#define I2C_SDA      GPIO_NUM_18
#define I2C_SCL      GPIO_NUM_19
#define I2C_FREQ     400000

#define HMC_ADDR     0x1E   // 固定地址
#define HMC_REG_CRA  0x00
#define HMC_REG_CRB  0x01
#define HMC_REG_MODE 0x02
#define HMC_REG_DOUT 0x03   // X_H 起点
#define HMC_REG_SR   0x09
#define HMC_REG_IDA  0x0A

static const char *TAG = "HMC";

// 量程 ±1.3G 时的灵敏度
//#define HMC_GAIN   1090.0f  // LSB/Gauss
//#define HMC_REG_CRB_VAL 0x20 // ±1.3G

// 推荐配置 ±1.9G 量程
#define HMC_GAIN   820.0f   // LSB/Gauss
#define HMC_REG_CRB_VAL 0x40 // ±1.9G

typedef struct {
    int64_t timestamp_us;
    float bx, by, bz;   // μT
    float magnitude;     // 磁场强度 |B| μT
} mag_data_t;

// 从 Python 生成的校准参数 v1版本
// static const float MAG_C[3] = {23.30807508f, -19.21659754f, -28.26502472f};
// static const float MAG_W[3][3] = {
//     {0.031079f, -0.000047f, -0.001270f},
//     {-0.000047f, 0.029548f, 0.003004f},
//     {-0.001270f, 0.003004f, 0.032039f},
// };

// 磁力计校准参数 v2版本
// 硬铁偏移 c = (6.4486, -14.9525, -8.4141) μT
static float MAG_C[3] = {6.448569f, -14.952468f, -8.414138f};
// 软铁变换矩阵 W (3×3)
static float MAG_W[3][3] = {
    {0.016105f, 0.000102f, 0.001030f},
    {0.000102f, 0.014557f, -0.001347f},
    {0.001030f, -0.001347f, 0.015963f},
};

// 应用校准
static void mag_calibrate(float bx, float by, float bz,
                   float *bx_cal, float *by_cal, float *bz_cal) {
    float m[3] = {bx - MAG_C[0], by - MAG_C[1], bz - MAG_C[2]};
    *bx_cal = MAG_W[0][0]*m[0] + MAG_W[0][1]*m[1] + MAG_W[0][2]*m[2];
    *by_cal = MAG_W[1][0]*m[0] + MAG_W[1][1]*m[1] + MAG_W[1][2]*m[2];
    *bz_cal = MAG_W[2][0]*m[0] + MAG_W[2][1]*m[1] + MAG_W[2][2]*m[2];
}

// 平面航向角
static float compute_yaw(float bx, float by) {
    float yaw = atan2f(-by, bx) * (180.0f / M_PI);
    //if (yaw < 0) yaw += 360.0f;
    return yaw;
}

// I²C 工具函数(和实验四相同,复用)
static esp_err_t hmc_write(uint8_t reg, uint8_t val) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (HMC_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, val, true);
    i2c_master_stop(cmd);
    esp_err_t r = i2c_master_cmd_begin(I2C_NUM, cmd, 50 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return r;
}

static esp_err_t hmc_read(uint8_t reg, uint8_t *buf, uint8_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (HMC_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (HMC_ADDR << 1) | I2C_MASTER_READ, true);
    //i2c_master_read(cmd, buf, len - 1, I2C_MASTER_ACK);
    //i2c_master_read_byte(cmd, buf + len - 1, I2C_MASTER_NACK);
    i2c_master_read(cmd, buf, len , I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    esp_err_t r = i2c_master_cmd_begin(I2C_NUM, cmd, 50 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return r;
}

// HMC5883L 初始化
static esp_err_t __hmc5883l_init(void) {
    // 1. 验证 ID(读 3 个字节应该是 'H','4','3')
    uint8_t id[3];
    hmc_read(HMC_REG_IDA, id, 3);
    if (id[0] != 'H' || id[1] != '4' || id[2] != '3') {
        ESP_LOGE(TAG, "ID wrong: 0x%02X 0x%02X 0x%02X (expected H,4,3)",
                 id[0], id[1], id[2]);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "✓ ID verified: %c%c%c", id[0], id[1], id[2]);
    
    // 2. 配置 A:75 Hz,8 次平均
    hmc_write(HMC_REG_CRA, 0x70);
    
    // 3. 配置 B:量程 ±1.3 或者 ±1.9 Gauss(增益 1090 LSB/Gauss)
    //    福州地磁约 52μT = 0.52 Gauss,在此量程中间
    hmc_write(HMC_REG_CRB, HMC_REG_CRB_VAL);
    
    // 4. 连续测量模式
    hmc_write(HMC_REG_MODE, 0x00);
    
    vTaskDelay(10 / portTICK_PERIOD_MS);  // 等第一次测量完成
    
    ESP_LOGI(TAG, "HMC5883L initialized: 75Hz, ±1.9G");
    return ESP_OK;
}

static esp_err_t hmc5883l_read(mag_data_t *out) {
    // 等数据就绪
    uint8_t sr;
    int retry = 0;
    do {
        hmc_read(HMC_REG_SR, &sr, 1);
        if (++retry > 100) return ESP_ERR_TIMEOUT;
        vTaskDelay(1 / portTICK_PERIOD_MS);
    } while (!(sr & 0x01));  // bit0 = RDY
    
    // 读 6 字节:顺序是 X_H,X_L, Z_H,Z_L, Y_H,Y_L (注意 Z 在 Y 前!)
    uint8_t raw[6];
    hmc_read(HMC_REG_DOUT, raw, 6);
    
    int16_t rx = (int16_t)((raw[0] << 8) | raw[1]);   // X
    int16_t rz = (int16_t)((raw[2] << 8) | raw[3]);   // Z ← 注意!
    int16_t ry = (int16_t)((raw[4] << 8) | raw[5]);   // Y
    
    // 检查溢出 (0x07FF = -4096 是溢出标志)
    if (rx == -4096 || ry == -4096 || rz == -4096) {
        ESP_LOGW(TAG, "Overflow detected! Reduce gain.");
        return ESP_ERR_INVALID_RESPONSE;
    }
    
    // LSB → Gauss → μT (1 Gauss = 100 μT)
    out->timestamp_us = esp_timer_get_time();
    out->bx = (float)rx / HMC_GAIN * 100.0f;
    out->by = (float)ry / HMC_GAIN * 100.0f;
    out->bz = (float)rz / HMC_GAIN * 100.0f;
    out->magnitude = sqrtf(out->bx*out->bx + out->by*out->by + out->bz*out->bz);
    
    return ESP_OK;
}
void hmc5883l_read_m3(float *mx, float *my, float *mz)
{
    mag_data_t mag;
    if (hmc5883l_read(&mag) == ESP_OK) {
        // 补偿
        float bx_cal, by_cal, bz_cal;
        mag_calibrate(mag.bx, mag.by, mag.bz, &bx_cal, &by_cal, &bz_cal);
        // 映射到 MPU6050 坐标系,方便融合
        // *mx = by_cal;
        // *my = -bx_cal;
        // *mz = bz_cal;
        *mx = bx_cal;
        *my = by_cal;   
        *mz = bz_cal;
    } else {
        *mx = 0.0f;
        *my = 0.0f;
        *mz = 0.0f;
    }
}

void mag_task(void *arg) {
    mag_data_t mag;
    while (1) {
        if (hmc5883l_read(&mag) == ESP_OK) {
            ESP_LOGI(TAG, "Bx=%6.2f By=%6.2f Bz=%6.2f |B|=%6.2f μT",
                     mag.bx, mag.by, mag.bz, mag.magnitude);
            
            // CSV 格式输出(后面用来采集校准数据)
            printf("MAG,%.3f,%.4f,%.4f,%.4f\n",
                   (float)mag.timestamp_us / 1e6f,
                   mag.bx, mag.by, mag.bz);
        }
        //vTaskDelay(13 / portTICK_PERIOD_MS);  // 75Hz
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
float rollpitch_comp_yaw(float bx, float by, float bz)
{
    float roll_acc, pitch_acc;
    imu_acc_get(&roll_acc, &pitch_acc);
    float roll_rad  = roll_acc * M_PI / 180.0f;
    float pitch_rad = pitch_acc * M_PI / 180.0f;
    // 倾斜补偿
    float Bx_h = bx*cosf(pitch_rad)
                + by*sinf(roll_rad)*sinf(pitch_rad)
                + bz*cosf(roll_rad)*sinf(pitch_rad);
    float By_h = by*cosf(roll_rad) - bz*sinf(roll_rad);
    
    float yaw = atan2f(-By_h, Bx_h) * (180.0f / M_PI);
    return yaw;
}

void heading_task(void *arg) {
    mag_data_t mag;
    while (1) {
        hmc5883l_read(&mag);
        
        // 补偿
        float bx_cal, by_cal, bz_cal;
        mag_calibrate(mag.bx, mag.by, mag.bz, &bx_cal, &by_cal, &bz_cal);
        
        // 未校准航向
        float yaw_raw = compute_yaw(mag.bx, mag.by);
        // 校准后航向
        float yaw_cal = compute_yaw(bx_cal, by_cal);
        // 倾斜补偿航向
        float yaw_tilt = rollpitch_comp_yaw(bx_cal, by_cal, bz_cal);
        
        ESP_LOGI(TAG, "Yaw_raw=%6.1f° | Yaw_cal=%6.1f° | Yaw_tilt=%6.1f° | |B_cal|=%6.2f μT",
                 yaw_raw, yaw_cal, yaw_tilt,
                 sqrtf(bx_cal*bx_cal + by_cal*by_cal + bz_cal*bz_cal));
        
        vTaskDelay(2000 / portTICK_PERIOD_MS);  // 2秒钟输出一次
    }
}

void hmc5883l_init(void)
{
    ESP_ERROR_CHECK(__hmc5883l_init());
}

void app_hmc8553L(void) {
    // 初始化 I²C,级联不需要这段
    // i2c_config_t conf = {
    //     .mode = I2C_MODE_MASTER,
    //     .sda_io_num = I2C_SDA,
    //     .scl_io_num = I2C_SCL,
    //     .sda_pullup_en = GPIO_PULLUP_ENABLE,
    //     .scl_pullup_en = GPIO_PULLUP_ENABLE,
    //     .master.clk_speed = I2C_FREQ,
    // };
    // i2c_param_config(I2C_NUM, &conf);
    // i2c_driver_install(I2C_NUM, conf.mode, 0, 0, 0);
    
    ESP_ERROR_CHECK(__hmc5883l_init());
    ESP_LOGI(TAG, "init complete.");
    // xTaskCreate(mag_task, "mag_task", 4096, NULL, 5, NULL);
    // ESP_LOGI(TAG, "Step 2 finished.");
    xTaskCreate(heading_task, "heading_task", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Heading task started.");
}