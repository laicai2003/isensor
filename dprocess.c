#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "mqtt_client.h"
#include "cJSON.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "inc/data_types.h"
#include "drv/gpio_led.h"
#include "cal/gyro_integration.h"
static const char *TAG = "DATA_PROCESS";
#define TASK_WAIT_MS 10  //毫秒
#define MQTT_TOPIC_PUB_IMU  "sensor/imudata"       // 发布主题
#define IMU_QUEUE_LENGTH  256
#define IMU_QUEUE_ITEM_SIZE sizeof(up_imu_data_t)
#define IMU_UPDATA_BATCH_SIZE 10
#define MQTT_TOPIC_PUB_EULER  "sensor/eulerdata"       // 发布主题
#define EULER_QUEUE_LENGTH  256
#define EULER_QUEUE_ITEM_SIZE sizeof(up_euler_data_t)
#define EULER_UPDATA_BATCH_SIZE 5
#define MQTT_TOPIC_PUB_HMC  "sensor/hmcdata"       // 发布主题
#define HMC_QUEUE_LENGTH  256
#define HMC_QUEUE_ITEM_SIZE sizeof(up_hmc_data_t)
#define HMC_UPDATA_BATCH_SIZE 10
#define EULER_MA_LEN 20
extern void mpu6050_read_6(float *ax, float *ay, float *az,float *gx, float *gy, float *gz);
extern void hmc5883l_read_m3(float *mx, float *my, float *mz);
extern void init_mahony(float kp,float ki);
extern void mahony_update_and_get(float gx,float gy,float gz,
                           float ax,float ay,float az,
                           float mx,float my,float mz,float dt,
                           float *roll,float *pitch,float *yaw);
QueueHandle_t imu_queue;
QueueHandle_t euler_queue;
QueueHandle_t hmc_queue;
ctrl_param_t ctrl_param = { .allen_s=false, .mag_adj_s=false,.alpha=0.9f,.ki=0.002f,.kp=1.0f };
static float init_roll=0;
static float init_pitch=0;
static float init_yaw=0;
static gyro_integrator_t gyro_integrator; // 全局变量，用于存储当前姿态和时间戳
static void imu_queue_init(void)
{
    imu_queue = xQueueCreate(
        IMU_QUEUE_LENGTH,
        IMU_QUEUE_ITEM_SIZE
    );
    assert(imu_queue != NULL);
}
static void euler_queue_init(void)
{
    euler_queue = xQueueCreate(
        EULER_QUEUE_LENGTH,
        EULER_QUEUE_ITEM_SIZE
    );
    assert(euler_queue != NULL);
}
static void hmc_queue_init(void)
{
    hmc_queue = xQueueCreate(
        HMC_QUEUE_LENGTH,
        HMC_QUEUE_ITEM_SIZE
    );
    assert(hmc_queue != NULL);
}
/*========================欧拉角数据上传==============================*/
static void cal_raw_eulers(float *roll,float *pitch,float *yaw)
{
    float ax, ay, az;
    float gx, gy, gz;
    float mx, my, mz;

    mpu6050_read_6(&ax, &ay, &az, &gx, &gy, &gz);
    hmc5883l_read_m3(&mx, &my, &mz);
    //计算由加速度计得到的俯仰角和横滚角
    *roll = atan2f(ay, az) * 180.0f / M_PI;
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / M_PI;
    //计算由磁力计计得到的航向角
    *yaw = atan2f(-my, mx) * (180.0f / M_PI);
}
static void init_eulerdatas(void)
{
    #define INIT_EULER_NUM 1000
    int i=0; bool led=true;
    float roll,pitch,yaw;
    for (i=0;i<10;i++) {
        led = !led;
        set_led_hold(led);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    for (i=0;i<INIT_EULER_NUM;i++) {
        cal_raw_eulers(&roll,&pitch,&yaw);
        init_roll+=roll;
        init_pitch+=pitch;
        init_yaw += yaw;
        led = !led;
        set_led_hold(led);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    set_led_hold(true);
    init_roll /= INIT_EULER_NUM;
    init_pitch /= INIT_EULER_NUM;
    init_yaw /= INIT_EULER_NUM;
}
static void complementfilter(gyro_integrator_t *gi,float roll,float pitch,float yaw,
                             float *outroll,float *outpitch,float *outyaw)
{
    *outroll = init_roll + ctrl_param.alpha * gi->roll + (1.0f - ctrl_param.alpha)*(roll - init_roll);
    *outpitch = init_pitch + ctrl_param.alpha * gi->pitch + (1.0f - ctrl_param.alpha)*(pitch - init_pitch);
    *outyaw = init_yaw + ctrl_param.alpha * gi->yaw + (1.0f - ctrl_param.alpha)*(yaw - init_yaw);
}
static void collect_euler_data(up_euler_data_t *data)
{
    float ax, ay, az;
    float gx, gy, gz;
    float mx, my, mz;

    mpu6050_read_6(&ax, &ay, &az, &gx, &gy, &gz);
    hmc5883l_read_m3(&mx, &my, &mz);
    data->timestamp_us = esp_timer_get_time();
    mpu6050_read_6(&ax, &ay, &az, &gx, &gy, &gz);
    hmc5883l_read_m3(&mx, &my, &mz);
    //计算由加速度计得到的俯仰角和横滚角
    data->roll_imu = atan2f(ay, az) * 180.0f / M_PI;
    data->pitch_imu = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / M_PI;
    //计算由磁力计计得到的航向角
    data->yaw_imu = atan2f(-my, mx) * (180.0f / M_PI);

    // 更新姿态（使用校准后的陀螺仪数据）
    data->timestamp_us = esp_timer_get_time();
    update_gyro_attitude(&gyro_integrator, gx, gy, gz, data->timestamp_us);
    complementfilter(&gyro_integrator,data->roll_imu,data->pitch_imu,data->yaw_imu,
                     &data->roll_hbf,&data->pitch_hbf,&data->yaw_hbf);
    
    mahony_update_and_get(gx,gy,gz,ax,ay,az,mx,my,mz,1.0f/(1000.0f/TASK_WAIT_MS),
                          &data->roll_mho,&data->pitch_mho,&data->yaw_mho);

}

static void mqtt_publish_eulerdata(esp_mqtt_client_handle_t client)
{
    up_euler_data_t data;
    up_euler_data_t data_buffer[EULER_UPDATA_BATCH_SIZE];
    up_euler_data_t ma_buf[EULER_MA_LEN];
    char json_buf[2048]={0}; // 2KB 缓冲区
    static int count = 0,maindex=0;
    if (ctrl_param.allen_s == true || ctrl_param.mag_adj_s == true) {
        return;
    }
    collect_euler_data(&data);
    ma_buf[maindex] = data;
    maindex = (maindex+1) % EULER_MA_LEN;
    if (maindex < EULER_MA_LEN -1) {
        return;
    }
    memset(&data,0,sizeof(data));
    up_euler_data_t *dp = &ma_buf[0];
    for (int i=0;i<EULER_MA_LEN;i++) {
        data.roll_imu += dp->roll_imu;
        data.pitch_imu += dp->pitch_imu;
        data.yaw_imu += dp->yaw_imu;
        data.roll_hbf += dp->roll_hbf;
        data.pitch_hbf += dp->pitch_hbf;
        data.yaw_hbf += dp->yaw_hbf;
        data.roll_mho += dp->roll_mho;
        data.pitch_mho += dp->pitch_mho;
        data.yaw_mho += dp->yaw_mho;
        dp ++;
    }
    data.roll_imu /= EULER_MA_LEN;
    data.pitch_imu /= EULER_MA_LEN;
    data.yaw_imu /= EULER_MA_LEN;
    data.roll_hbf /= EULER_MA_LEN;
    data.pitch_hbf /= EULER_MA_LEN;
    data.yaw_hbf /= EULER_MA_LEN;
    data.roll_mho /= EULER_MA_LEN;
    data.pitch_mho /= EULER_MA_LEN;
    data.yaw_mho /= EULER_MA_LEN;
    data.timestamp_us = ma_buf[EULER_MA_LEN/2].timestamp_us;

    // 队列满则覆盖（循环队列逻辑）
    if (xQueueSend(euler_queue, &data, 0) != pdPASS) {
        // 队列满：丢弃最早数据
        up_euler_data_t dummy;
        xQueueReceive(euler_queue, &dummy, 0);
        xQueueSend(euler_queue, &data, 0);
    }

    // 批量读取
    while (count < EULER_UPDATA_BATCH_SIZE &&
        xQueueReceive(euler_queue, &data_buffer[count], 0) == pdPASS) {
        count++;
    }

    if (count == EULER_UPDATA_BATCH_SIZE) {
        cJSON *root = cJSON_CreateArray();
        for (int i = 0; i < count; i++) {
            cJSON *item = cJSON_CreateObject();
            cJSON_AddNumberToObject(item, "timestamp_us", data_buffer[i].timestamp_us);
            cJSON_AddNumberToObject(item, "roll_imu", data_buffer[i].roll_imu);
            cJSON_AddNumberToObject(item, "pitch_imu", data_buffer[i].pitch_imu);
            cJSON_AddNumberToObject(item, "yaw_imu", data_buffer[i].yaw_imu);
            cJSON_AddNumberToObject(item, "roll_hbf", data_buffer[i].roll_hbf);
            cJSON_AddNumberToObject(item, "pitch_hbf", data_buffer[i].pitch_hbf);
            cJSON_AddNumberToObject(item, "yaw_hbf", data_buffer[i].yaw_hbf);
            cJSON_AddNumberToObject(item, "roll_mho", data_buffer[i].roll_mho);
            cJSON_AddNumberToObject(item, "pitch_mho", data_buffer[i].pitch_mho);
            cJSON_AddNumberToObject(item, "yaw_mho", data_buffer[i].yaw_mho);
            cJSON_AddItemToArray(root, item);
        }
        if (cJSON_PrintPreallocated(root, json_buf, sizeof(json_buf), false) == true){
            esp_mqtt_client_publish(
                client,
                MQTT_TOPIC_PUB_EULER,
                json_buf,
                0,
                1,
                0
            );
        } else {
            ESP_LOGE(TAG, "cJSON_PrintPreallocated false");
        }
        cJSON_Delete(root);

        count = 0; // 重置计数器
        ESP_LOGI(TAG, "Published IMU data batch to " MQTT_TOPIC_PUB_EULER);
    }
}
/*========================MPU6050数据上传==============================*/
static void collect_imu_data(up_imu_data_t *data)
{
    data->timestamp_us = esp_timer_get_time();
    mpu6050_read_6(&data->ax, &data->ay, &data->az, &data->gx, &data->gy, &data->gz);
}

static void mqtt_publish_imudata(esp_mqtt_client_handle_t client)
{
    up_imu_data_t data_buffer[IMU_UPDATA_BATCH_SIZE];
    up_imu_data_t data;
    char json_buf[2048]={0}; // 2KB 缓冲区
    static int count = 0;

    if (ctrl_param.allen_s == false) {
        return;
    }
    collect_imu_data(&data);
    // 队列满则覆盖（循环队列逻辑）
    if (xQueueSend(imu_queue, &data, 0) != pdPASS) {
        // 队列满：丢弃最早数据
        up_imu_data_t dummy;
        xQueueReceive(imu_queue, &dummy, 0);
        xQueueSend(imu_queue, &data, 0);
    }

    // 批量读取
    while (count < IMU_UPDATA_BATCH_SIZE &&
        xQueueReceive(imu_queue, &data_buffer[count], 0) == pdPASS) {
        count++;
    }

    if (count == IMU_UPDATA_BATCH_SIZE) {
        cJSON *root = cJSON_CreateArray();
        for (int i = 0; i < count; i++) {
            cJSON *item = cJSON_CreateObject();
            cJSON_AddNumberToObject(item, "ts", data_buffer[i].timestamp_us);
            cJSON_AddNumberToObject(item, "ax", data_buffer[i].ax);
            cJSON_AddNumberToObject(item, "ay", data_buffer[i].ay);
            cJSON_AddNumberToObject(item, "az", data_buffer[i].az);
            cJSON_AddNumberToObject(item, "gx", data_buffer[i].gx);
            cJSON_AddNumberToObject(item, "gy", data_buffer[i].gy);
            cJSON_AddNumberToObject(item, "gz", data_buffer[i].gz);
            cJSON_AddItemToArray(root, item);
        }
        if (cJSON_PrintPreallocated(root, json_buf, sizeof(json_buf), false) == true){
            esp_mqtt_client_publish(
                client,
                MQTT_TOPIC_PUB_IMU,
                json_buf,
                0,
                1,
                0
            );
        } else {
            ESP_LOGE(TAG, "cJSON_PrintPreallocated false");
        }
        cJSON_Delete(root);

        count = 0; // 重置计数器
        ESP_LOGI(TAG, "Published IMU data batch to " MQTT_TOPIC_PUB_IMU);
    }
}

void sensor_collect_task(void *arg)
{
    esp_mqtt_client_handle_t mqtt_client = (esp_mqtt_client_handle_t)arg;
    set_led_hold(false);

    while (1) {
        mqtt_publish_imudata(mqtt_client);
        mqtt_publish_eulerdata(mqtt_client);
        vTaskDelay(pdMS_TO_TICKS(TASK_WAIT_MS)); // 10Hz
    }
}

void init_data_process(esp_mqtt_client_handle_t client)
{
    imu_queue_init();
    euler_queue_init();
    hmc_queue_init();
    init_eulerdatas();
    // 初始化姿态解算器
    init_gyro_integrator(&gyro_integrator);
    init_mahony(ctrl_param.kp,ctrl_param.ki);
    xTaskCreate(sensor_collect_task, "sensor_collect_task", 8192, (void*)client, 5, NULL);
}