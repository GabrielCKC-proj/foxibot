#include "pca9685.hpp"

#include <cstdint>

#include "stm32l4xx_hal.h"
#include "stm32l4xx_hal_i2c.h"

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
bool Pca9685::disableAll() {
  if (Pca9685::writeRegister_(ALL_LED_OFF, FULL_OFF) != true) {
    return false;
  }
  return true;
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

bool Pca9685::setPulseTicks(std::uint8_t voie, std::uint16_t pas) {
  if (voie >= 16) {
    return false;
  }
  if (pas > MAX_PWM_COUNT) {
    return false;
  }
  std::uint8_t l = static_cast<std::uint8_t>(pas & 0xFF);
  std::uint8_t h = static_cast<std::uint8_t>(pas >> 8);
  std::uint8_t data[4] = {
      0,
      0,
      l,
      h,
  };
  return HAL_I2C_Mem_Write(i2c_, PCA9685_ADDRESS, LED0_ON_L + 4 * voie, I2C_MEMADD_SIZE_8BIT, data,
                           4, 10) == HAL_OK;
}

bool Pca9685::setAngle(std::uint8_t voie, std::uint16_t centidegres) {
  if (centidegres > MAX_CENTIDEG) {
    return false;
  }

  std::uint32_t pas =
      PULSE_MIN + static_cast<std::uint32_t>(centidegres) * (PULSE_MAX - PULSE_MIN) / MAX_CENTIDEG;

  return setPulseTicks(voie, static_cast<std::uint16_t>(pas));
}
}  // namespace foxibot::firmware