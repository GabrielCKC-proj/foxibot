#pragma once

#include <cstdint>

#include "main.h"

namespace foxibot::firmware {
constexpr std::uint8_t PCA9685_ADDRESS = 0x40 << 1;
constexpr std::uint8_t LED0_ON_L = 0x06;
constexpr std::uint8_t ALL_LED_OFF = 0xFD;
constexpr std::uint8_t FULL_OFF = 0x10;
constexpr std::uint8_t MODE1 = 0x00;
constexpr std::uint8_t MODE1_SLEEP = 0x10;
constexpr std::uint8_t MODE1_AI = 0x20;
constexpr std::uint8_t MODE1_RESTART = 0x80;
constexpr std::uint8_t PRE_SCALE = 0xFE;
constexpr std::uint8_t PRE_SCALE_50HZ = 121;
constexpr std::uint16_t MAX_PWM_COUNT = 4095;
constexpr std::uint16_t PULSE_MIN = 105;
constexpr std::uint16_t PULSE_MAX = 500;
constexpr std::uint16_t MAX_CENTIDEG = 18000;

class Pca9685 {
public:
  // Constructor
  explicit Pca9685(I2C_HandleTypeDef * hi2c);

  bool init();
  bool isReady();
  bool setPulseTicks(std::uint8_t voie, std::uint16_t pas);
  bool setAngle(std::uint8_t voie, std::uint16_t centidegres);
  bool disableAll();

private:
  I2C_HandleTypeDef * i2c_ = nullptr;

  bool writeRegister_(std::uint8_t reg, std::uint8_t value);
};
}  // namespace foxibot::firmware