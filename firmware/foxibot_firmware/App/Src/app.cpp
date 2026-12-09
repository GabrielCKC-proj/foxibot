#include "app.h"

#include <cstdint>

#include "../../../../foxibot_protocol/include/foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"
#include "main.h"

extern UART_HandleTypeDef huart2;

void app_main(void) {
  std::uint8_t octet = 0;
  foxibot::protocol::ServoCommandV1 cmd{};
  foxibot::protocol::DecoderFrame decoder;
  while (true) {
    if (HAL_UART_Receive(&huart2, &octet, 1, 10) == HAL_OK) {
      if (decoder.decoder(octet) == foxibot::protocol::DecodeResult::FRAME_READY &&
          foxibot::protocol::deserialize(decoder.getFrame(), decoder.getFrameSize(), cmd)) {
        HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
      }
    }
  }
}