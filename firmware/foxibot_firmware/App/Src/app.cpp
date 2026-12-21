#include "app.h"

#include <cstdint>

#include "foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"
#include "main.h"
#include "pca9685.hpp"
#include "stm32l4xx_hal.h"
#include "stm32l4xx_hal_gpio.h"

extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef hi2c1;

void app_main(void) {
  // std::uint8_t octet = 0;
  // foxibot::protocol::ServoCommandV1 cmd{};
  // foxibot::protocol::DecoderFrame decoder;

  foxibot::firmware::Pca9685 pca(&hi2c1);

  bool ready = pca.isReady();
  while (!ready) {
  }
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);

  bool init = pca.init();
  while (!init) {
  }
  HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
  HAL_Delay(1000);

  while (true) {
    // if (HAL_UART_Receive(&huart2, &octet, 1, 10) == HAL_OK) {
    //   if (decoder.decoder(octet) == foxibot::protocol::DecodeResult::FRAME_READY &&
    //       foxibot::protocol::deserialize(decoder.getFrame(), decoder.getFrameSize(), cmd)) {
    //     HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    //   }
    // }

    pca.setPulseTicks(2, 105);  // flexion
    HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    HAL_Delay(1000);

    // pca.setPulseTicks(1, 120);  // 0
    // HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    // HAL_Delay(1000);

    // pca.setPulseTicks(0, 120);
    // HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    // HAL_Delay(1000);

    pca.setPulseTicks(2, 512);
    HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    HAL_Delay(1000);

    // pca.setPulseTicks(1, 500);
    // HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    // HAL_Delay(1000);

    // pca.setPulseTicks(0, 420);
    // HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    // HAL_Delay(1000);
  }
}