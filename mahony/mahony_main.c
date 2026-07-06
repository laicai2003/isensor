#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mahony.h"

#define MAHONY_KP 1.0f
#define MAHONY_KI 0.002f

extern void mpu6050_init(void);
extern void hmc5883l_init(void);

extern void mpu6050_read_6(float *ax, float *ay, float *az,
                         float *gx, float *gy, float *gz);

extern void hmc5883l_read_m3(float *mx, float *my, float *mz);

static MahonyAHRS_t ahrs;

void mahony_init_from_sensor(MahonyAHRS_t *ahrs)
{
    float ax_sum=0, ay_sum=0, az_sum=0;
    float mx_sum=0, my_sum=0, mz_sum=0;

    const int samples = 1000;
    printf("请水平静置传感器，采集 %d 个样本以初始化 Mahony AHRS...\n", samples);
    for (int i = 0; i < samples; i++) {
        float ax,ay,az,gx,gy,gz,mx,my,mz;
        mpu6050_read_6(&ax,&ay,&az,&gx,&gy,&gz);
        hmc5883l_read_m3(&mx,&my,&mz);
        ax_sum += ax; ay_sum += ay; az_sum += az;
        mx_sum += mx; my_sum += my; mz_sum += mz;
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    float ax = ax_sum / samples;
    float ay = ay_sum / samples;
    float az = az_sum / samples;
    float mx = mx_sum / samples;
    float my = my_sum / samples;
    float mz = mz_sum / samples;

    // 1. roll / pitch
    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay*ay + az*az));

    // 2. tilt-compensated yaw
    float cosR = cosf(roll), sinR = sinf(roll);
    float cosP = cosf(pitch), sinP = sinf(pitch);

    float magX = mx * cosP + mz * sinP;
    float magY = mx * sinR * sinP + my * cosR - mz * sinR * cosP;

    float yaw = atan2f(-magY, magX);

    // 3. euler -> quaternion
    float cr = cosf(roll*0.5f), sr = sinf(roll*0.5f);
    float cp = cosf(pitch*0.5f), sp = sinf(pitch*0.5f);
    float cy = cosf(yaw*0.5f),   sy = sinf(yaw*0.5f);

    ahrs->q0 = cr*cp*cy + sr*sp*sy;
    ahrs->q1 = sr*cp*cy - cr*sp*sy;
    ahrs->q2 = cr*sp*cy + sr*cp*sy;
    ahrs->q3 = cr*cp*sy - sr*sp*cy;

    ahrs->exInt = ahrs->eyInt = ahrs->ezInt = 0;
    printf("Mahony 初始完成: Roll=%.2f,   Pitch=%.2f,   Yaw=%.2f\n", roll*180.0f/M_PI, pitch*180.0f/M_PI, yaw*180.0f/M_PI);
}

void init_mahony(float kp,float ki)
{
    Mahony_Init(&ahrs, kp, ki);
    mahony_init_from_sensor(&ahrs);     
}
void mahony_update_and_get(float gx,float gy,float gz,
                           float ax,float ay,float az,
                           float mx,float my,float mz,float dt,
                           float *roll,float *pitch,float *yaw)
{
    Mahony_Update9DOF(&ahrs,
                        gx, gy, gz,
                        ax, ay, az,
                        mx, my, mz,
                        dt);

    Mahony_GetEuler(&ahrs, roll, pitch, yaw);    
}

void app_mahony(void)
{
    static int counter = 0;
    //mpu6050_init();
    //hmc5883l_init();

    init_mahony(MAHONY_KP,MAHONY_KI);
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        float ax, ay, az;
        float gx, gy, gz;
        float mx, my, mz;

        mpu6050_read_6(&ax, &ay, &az, &gx, &gy, &gz);
        hmc5883l_read_m3(&mx, &my, &mz);

        float dt = 0.01f; // 100Hz

        Mahony_Update9DOF(&ahrs,
                           gx, gy, gz,
                           ax, ay, az,
                           mx, my, mz,
                           dt);

        float roll, pitch, yaw;
        Mahony_GetEuler(&ahrs, &roll, &pitch, &yaw);
        counter ++;
        if (counter % 200 == 0) { // 每200次输出一次
            printf("Mahony AHRS - mx: %.2f       my: %.2f        mz: %.2f\n", mx, my, mz);
            printf("Mahony AHRS - gx: %.2f       gy: %.2f        gz: %.2f\n", gx, gy, gz);
            printf("Mahony AHRS - Roll: %.2f     Pitch: %.2f     Yaw: %.2f\n", roll, pitch, yaw);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
    }
}