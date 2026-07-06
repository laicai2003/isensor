#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "driver/gpio.h"

static const char *TAG = "GPIO_LED";
#define LED_INITED_PIN      GPIO_NUM_23     //初始化完成的灯
#define LED_HOLD_PIN    GPIO_NUM_15         //静置不能动的灯

// 初始化 GPIO 的函数（在 app_main 中调用一次即可）
void gpio_init(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_INITED_PIN) | (1ULL << LED_HOLD_PIN), // 掩码，同时配置两个引脚
        .mode = GPIO_MODE_OUTPUT,       // 设置为输出模式
        .pull_up_en = GPIO_PULLUP_DISABLE, // 关闭上拉
        .pull_down_en = GPIO_PULLDOWN_DISABLE, // 关闭下拉
        .intr_type = GPIO_INTR_DISABLE  // 关闭中断
    };
    gpio_config(&io_conf);
    
    // 默认状态：关闭所有灯
    gpio_set_level(LED_INITED_PIN, 0);
    gpio_set_level(LED_HOLD_PIN, 0);
}
void set_led_inited(bool inited) {
    // 如果 inited 为 true，点亮 LED_INITED_PIN，否则熄灭
    gpio_set_level(LED_INITED_PIN, inited ? 1 : 0);
    ESP_LOGI(TAG, "LED初始化完成状态: %s", inited ? "ON" : "OFF");
} 
void set_led_hold(bool hold) {
    // 如果 hold 为 true，点亮 LED_HOLD_PIN，否则熄灭
    gpio_set_level(LED_HOLD_PIN, hold ? 1 : 0);
    ESP_LOGI(TAG, "LED静置状态: %s", hold ? "ON" : "OFF");
}  