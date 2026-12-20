#include "pca9685.hpp"

#include <cstdint>

#include "stm32l4xx_hal.h"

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
bool Pca9685::writeRegister_(std::uint8_t reg, std::uint8_t value) {
  HAL_StatusTypeDef isWritten =
      HAL_I2C_Mem_Write(i2c_, PCA9685_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 10);
  return isWritten == HAL_OK;
}

bool Pca9685::init() {
  if (Pca9685::writeRegister_(MODE1, MODE1_SLEEP) != true) {
    return false;
  }
  if (Pca9685::writeRegister_(PRE_SCALE, PRE_SCALE_50HZ) != true) {
    return false;
  }
  if (Pca9685::writeRegister_(MODE1, MODE1_AI) != true) {
    return false;
  }
  HAL_Delay(1);
  return true;
}

}  // namespace foxibot::firmware