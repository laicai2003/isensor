#include "flash_storage.h"
#include "inc/imu_types.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"


esp_err_t load_calibration_params(void) {
    nvs_handle_t my_handle;
    esp_err_t err;

    err = nvs_open("imu_cal", NVS_READONLY, &my_handle);
    if (err != ESP_OK) {
        printf("Error opening NVS handle!\n");
        return err;
    }

    int8_t calibrated_flag = 0;
    err = nvs_get_i8(my_handle, "is_calibrated", &calibrated_flag);
    if (err != ESP_OK) {
        nvs_close(my_handle);
        return err;
    }

    if (!calibrated_flag) {
        nvs_close(my_handle);
        return ESP_ERR_NOT_FOUND;
    }

    // 读取加速度计参数
    size_t required_size;
    err = nvs_get_blob(my_handle, "accel_bias", NULL, &required_size);
    if (err == ESP_OK && required_size == sizeof(cal_param.accel_bias)) {
        nvs_get_blob(my_handle, "accel_bias", cal_param.accel_bias, &required_size);
    } else {
        nvs_close(my_handle);
        return ESP_ERR_INVALID_SIZE;
    }

    err = nvs_get_blob(my_handle, "accel_scale", NULL, &required_size);
    if (err == ESP_OK && required_size == sizeof(cal_param.accel_scale)) {
        nvs_get_blob(my_handle, "accel_scale", cal_param.accel_scale, &required_size);
    } else {
        nvs_close(my_handle);
        return ESP_ERR_INVALID_SIZE;
    }

    // 读取陀螺仪参数
    // err = nvs_get_blob(my_handle, "gyro_bias", NULL, &required_size);
    // if (err == ESP_OK && required_size == sizeof(cal_param.gyro_bias)) {
    //     nvs_get_blob(my_handle, "gyro_bias", cal_param.gyro_bias, &required_size);
    // } else {
    //     nvs_close(my_handle);
    //     return ESP_ERR_INVALID_SIZE;
    // }

    // err = nvs_get_blob(my_handle, "gyro_temp_coeff", NULL, &required_size);
    // if (err == ESP_OK && required_size == sizeof(cal_param.gyro_temp_coeff)) {
    //     nvs_get_blob(my_handle, "gyro_temp_coeff", cal_param.gyro_temp_coeff, &required_size);
    // } else {
    //     nvs_close(my_handle);
    //     return ESP_ERR_INVALID_SIZE;
    // }

    //cal_param.is_calibrated = true;
    printf("ACCEL Calibration parameters loaded from NVS.\n");
    nvs_close(my_handle);
    return ESP_OK;
}

esp_err_t save_calibration_params(void) {
    nvs_handle_t my_handle;
    esp_err_t err;

    err = nvs_open("imu_cal", NVS_READWRITE, &my_handle);
    if (err != ESP_OK) {
        printf("Error opening NVS handle!\n");
        return err;
    }

    int8_t calibrated_flag = 1;
    err = nvs_set_i8(my_handle, "is_calibrated", calibrated_flag);
    if (err != ESP_OK) goto cleanup;

    // 保存加速度计参数
    err = nvs_set_blob(my_handle, "accel_bias", cal_param.accel_bias, sizeof(cal_param.accel_bias));
    if (err != ESP_OK) goto cleanup;

    err = nvs_set_blob(my_handle, "accel_scale", cal_param.accel_scale, sizeof(cal_param.accel_scale));
    if (err != ESP_OK) goto cleanup;

    // 保存陀螺仪参数
    err = nvs_set_blob(my_handle, "gyro_bias", cal_param.gyro_bias, sizeof(cal_param.gyro_bias));
    if (err != ESP_OK) goto cleanup;

    err = nvs_set_blob(my_handle, "gyro_temp_coeff", cal_param.gyro_temp_coeff, sizeof(cal_param.gyro_temp_coeff));
    if (err != ESP_OK) goto cleanup;

    err = nvs_commit(my_handle);
    if (err == ESP_OK) {
        printf("Calibration parameters saved to NVS.\n");
    } else {
        printf("Error committing NVS!\n");
    }

cleanup:
    nvs_close(my_handle);
    return err;
}
void flash_storage_init(void) 
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}