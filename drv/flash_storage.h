#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include "esp_err.h"

// 从Flash加载校准参数
esp_err_t load_calibration_params(void);

// 保存校准参数到Flash
esp_err_t save_calibration_params(void);

#endif /* FLASH_STORAGE_H */