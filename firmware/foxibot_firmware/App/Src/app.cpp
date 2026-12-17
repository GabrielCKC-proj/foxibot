#include "app.h"

#include <cstdint>

#include "foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"
#include "main.h"
#include "pca9685.hpp"

extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef hi2c1;

void app_main(void) {
  std::uint8_t octet = 0;
  foxibot::protocol::ServoCommandV1 cmd{};
  foxibot::protocol::DecoderFrame decoder;

  foxibot::firmware::Pca9685 pca(&hi2c1);
  while (true) {
    // if (HAL_UART_Receive(&huart2, &octet, 1, 10) == HAL_OK) {
    //   if (decoder.decoder(octet) == foxibot::protocol::DecodeResult::FRAME_READY &&
    //       foxibot::protocol::deserialize(decoder.getFrame(), decoder.getFrameSize(), cmd)) {
    //     HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    //   }
    // }
    if (pca.isReady()) {
      HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
      HAL_Delay(500);
    }
  }
}