#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

extern void app_mqttwifi(void* arg);
//extern void app_mpu6050(void);
//extern void app_hmc8553L(void);
extern void mpu6050_init(void);
extern void hmc5883l_init(void);
extern void app_mahony(void);
extern void gpio_init(void);
extern void uart_init(void);
extern void flash_storage_init(void);

void app_main(void)
{
    // 修改这里：vtask_create -> xTaskCreate
    //xTaskCreate(app_mpu6050, "app_mpu6050", 4096, NULL, 5, NULL);
    //xTaskCreate(app_bmp280, "app_bmp280", 4096, NULL, 5, NULL);
    
    //app_mpu6050();
    //mpu6050_init();
    //app_hmc8553L();
    gpio_init();
    uart_init();
    flash_storage_init();
    mpu6050_init();
    hmc5883l_init();
    app_mqttwifi(NULL);

    while(1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        //app_mahony();
    }
}