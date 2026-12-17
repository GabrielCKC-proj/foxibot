#include "pca9685.hpp"

#include <cstdint>

#include "stm32l4xx_hal_def.h"

namespace foxibot::firmware {
Pca9685::Pca9685(I2C_HandleTypeDef * hi2c) : i2c_(hi2c) {}

bool Pca9685::isReady() {
  HAL_StatusTypeDef ready = HAL_I2C_IsDeviceReady(i2c_, PCA9685_ADDRESS, 3, 10);
  if (ready == HAL_OK) {
    return true;
  } else {
    return false;
  }
}

}  // namespace foxibot::firmware