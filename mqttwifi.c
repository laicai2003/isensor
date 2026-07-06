#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "mqtt_client.h"
#include "cJSON.h"
#include "drv/gpio_led.h"
#include "inc/data_types.h"

extern ctrl_param_t ctrl_param;
// 配置宏定义
#define WIFI_SSID      "HONORllc"
#define WIFI_PASS      "abcd1234"
#define MQTT_BROKER_URI "mqtt://192.168.43.47:1884" // 主机的MQTT地址
#define MQTT_TOPIC_SUB  "env/control"        // 订阅主题
#define WIFI_CONNECTED_BIT BIT0

static const char *TAG = "MQTT_WIFI";
static EventGroupHandle_t s_wifi_event_group;

extern void init_data_process(void *arg);
// 根据 JSON 数据控制设备的函数
static void control_device_from_json(const char *json_str, int len) {
    // 1. 解析 JSON 字符串
    cJSON *root = cJSON_ParseWithLength(json_str, len);
    if (root == NULL) {
        ESP_LOGE("GPIO_CTRL", "JSON 解析失败");
        return;
    }

    // 2. 获取 "allan_s" 字段并控制 GPIO23
    cJSON *action_item = cJSON_GetObjectItem(root, "action");
    cJSON *devicetype_item = cJSON_GetObjectItem(root, "device_type");
    if (!cJSON_IsString(devicetype_item) || devicetype_item->valuestring == NULL) {
        ESP_LOGE("GPIO_CTRL", "设备类型字符串错误");
        return;
    }
    if (cJSON_IsString(action_item)) {
        bool ison;
        ESP_LOGI("GPIO_CTRL", "action_item->valuestring: %s", action_item->valuestring);
        if (strcmp(action_item->valuestring, "turn_on") == 0) {
            ison = true;
        } else {
            ison = false;
        }
        ESP_LOGI("GPIO_CTRL", "bool变量状态: %d", ison);
        // cJSON_IsTrue 返回 1，cJSON_IsFalse 返回 0
        if (strcmp(devicetype_item->valuestring, "allan") == 0) {
            set_led_inited(ison); // 设置 LED 状态
            ESP_LOGI("GPIO_CTRL", "Allan 状态: %s", ison==true ? "ON" : "OFF");
            ctrl_param.allen_s = ison;
        } else if (strcmp(devicetype_item->valuestring, "mag_adj") == 0) {
            set_led_hold(ison);
            ESP_LOGI("GPIO_CTRL", "Mag_adj 状态: %s", ison==true ? "ON" : "OFF");
            ctrl_param.mag_adj_s = ison;
        } else {
            ESP_LOGE("GPIO_CTRL", "设备类型错误: %s",devicetype_item->valuestring);
        }
    }

    // 3. 释放 cJSON 内存（极其重要！）
    cJSON_Delete(root);
}


// 1. Wi-Fi 事件处理函数
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect(); // 断线重连
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP:" IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

// 2. MQTT 事件处理函数
static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    esp_mqtt_event_handle_t event = event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT Connected");
            esp_mqtt_client_subscribe(event->client, MQTT_TOPIC_SUB, 0); // 订阅主题
            break;
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "MQTT Disconnected");
            break;
        case MQTT_EVENT_DATA:
            // 收到订阅主题的消息
            ESP_LOGI(TAG, "Received topic: %.*s", event->topic_len, event->topic);
            ESP_LOGI(TAG, "Received data: %.*s", event->data_len, event->data);
            control_device_from_json(event->data, event->data_len);
            break;
        case MQTT_EVENT_PUBLISHED:
            //ESP_LOGI(TAG, "Message published successfully");
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGE(TAG, "MQTT_EVENT_ERROR");
            if (event->error_handle) {
                esp_mqtt_error_codes_t *e = event->error_handle;
                ESP_LOGE(TAG, "error_type=%d, connect_return_code=%d",
                         e->error_type, e->connect_return_code);
            }
            break;
        default:
            ESP_LOGI(TAG, "Other MQTT event id: %d", event->event_id);
            break;
    }
}

// 3. Wi-Fi 初始化
static void wifi_init_sta(void) {
    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &instance_got_ip));

    wifi_config_t wifi_config = { .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS } };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

// 4. MQTT 初始化
static esp_mqtt_client_handle_t mqtt_app_start(void) {
    //esp_mqtt_client_config_t mqtt_cfg = { .broker.address.uri = MQTT_BROKER_URI};
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
        .credentials.client_id = "esp32_sensor_client",
        .session.protocol_ver = MQTT_PROTOCOL_V_3_1_1,
        //.session.clean = true,
        //.session.keepalive = 60,
        //.network.buffer_size = 4096,
    };
    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&mqtt_cfg);
    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(client);
    return client;
}

void app_mqttwifi(void* arg) 
{
    gpio_init();
    wifi_init_sta();
    // 等待 Wi-Fi 连接成功并获取 IP 后再启动 MQTT
    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, false, true, portMAX_DELAY);
    esp_mqtt_client_handle_t mqtt_client = mqtt_app_start();
    init_data_process(mqtt_client);
}
