#include "app.h"

#include <cstddef>
#include <cstdint>

#include "foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"
#include "main.h"
#include "pca9685.hpp"
#include "safety.hpp"
#include "stm32l4xx_hal.h"
#include "stm32l4xx_hal_def.h"
#include "stm32l4xx_hal_gpio.h"
#include "stm32l4xx_hal_uart.h"

extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef hi2c1;

constexpr std::uint8_t NB_LEG = 4;
constexpr std::uint16_t KNEE_SAFE_ANGLE = 9000;
constexpr std::uint16_t STATUS_PERIOD_MS = 500;

static void safetyPose(foxibot::firmware::Pca9685 & pca) {
  for (int i = 0; i < NB_LEG; i++) {
    pca.setAngle(3 * i + 2, KNEE_SAFE_ANGLE);
    HAL_Delay(1000);
  }
  pca.disableAll();
}

static bool sendStatus(const foxibot::firmware::Safety & safety) {
  std::uint8_t buffer[16]{};
  std::size_t sBuffer = sizeof(buffer);

  sBuffer = foxibot::protocol::encoder(safety.status(), buffer, sBuffer);
  if (sBuffer == 0) {
    return false;
  } else {
    return HAL_UART_Transmit(&huart2, buffer, sBuffer, 10) == HAL_OK;
  }
}

void app_main(void) {
  std::uint8_t octet = 0;
  foxibot::protocol::ServoCommandV1 cmd{};
  foxibot::protocol::ArmStateV1 arm_state{};
  foxibot::protocol::DecoderFrame decoder;

  foxibot::firmware::Pca9685 pca(&hi2c1);

  foxibot::firmware::Safety safety;
  foxibot::protocol::ArmState armState = foxibot::protocol::ArmState::DISARMED;
  foxibot::protocol::DecodeResult decodeResult;
  std::uint32_t lastStatusMs = HAL_GetTick();

  bool ready = pca.isReady();
  std::uint8_t no_connection = 5;
  std::uint8_t i = 0;
  if (!ready) {
    while (i < no_connection && !ready) {
      HAL_Delay(100);
      ready = pca.isReady();
      i++;
    }
    if (!ready) {
      return;
    }
  }
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);

  bool init = pca.init();
  i = 0;
  std::uint8_t connexion_lost = 5;
  if (!init) {
    while (i < connexion_lost && !init) {
      HAL_Delay(100);
      init = pca.init();
      i++;
    }
    if (!init) {
      return;
    }
  }
  HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
  HAL_Delay(1000);

  while (true) {
    // if (HAL_UART_Receive(&huart2, &octet, 1, 10) == HAL_OK) {
    //   if (decoder.decoder(octet) == foxibot::protocol::DecodeResult::FRAME_READY &&
    //       foxibot::protocol::deserialize(decoder.getFrame(), decoder.getFrameSize(), cmd)) {
    //     pca.setAngle(cmd.servo_id, cmd.angle);
    //     HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
    //     HAL_Delay(1000);
    //   }
    // }

    if (HAL_UART_Receive(&huart2, &octet, 1, 10) == HAL_OK) {
      decodeResult = decoder.decoder(octet);

      switch (decodeResult) {
        case foxibot::protocol::DecodeResult::INCOMPLETE:
          break;

        case foxibot::protocol::DecodeResult::FRAME_READY: {
          foxibot::protocol::MessageType type =
              static_cast<foxibot::protocol::MessageType>(decoder.getFrame()[1]);
          switch (type) {
            case foxibot::protocol::MessageType::SERVO_COMMAND:

              if (foxibot::protocol::deserialize(decoder.getFrame(), decoder.getFrameSize(), cmd) &&
                  safety.canMove()) {
                pca.setAngle(cmd.servo_id, cmd.angle);
              }
              break;
            case foxibot::protocol::MessageType::ARM_STATE:
              armState = safety.status().arm_state;
              if (foxibot::protocol::deserialize(decoder.getFrame(), decoder.getFrameSize(),
                                                 arm_state)) {
                safety.onArmState(arm_state.state);
              }
              if (armState != safety.status().arm_state) {
                sendStatus(safety);
              }
              break;
            case foxibot::protocol::MessageType::HEARTBEAT:
              safety.onHeartbeat();
              break;
            case foxibot::protocol::MessageType::STATUS:
              break;
          }
          break;
        }
        case foxibot::protocol::DecodeResult::CRC_ERROR:
          safety.onCrcError();
          break;
        case foxibot::protocol::DecodeResult::LENGTH_ERROR:
          safety.onProtocolError(foxibot::protocol::ProtocolErrorCode::NONE,
                                 0);  // TODO: code LENGTH_ERROR
          break;
        case foxibot::protocol::DecodeResult::UNKNOWN_TYPE:
          safety.onProtocolError(foxibot::protocol::ProtocolErrorCode::UNKNOWN_TYPE, 0);
          break;
        case foxibot::protocol::DecodeResult::UNKNOWN_VERSION:
          safety.onProtocolError(foxibot::protocol::ProtocolErrorCode::UNKNOWN_VERSION, 0);
          break;
      }
    }

    if (HAL_GetTick() - lastStatusMs >= STATUS_PERIOD_MS) {
      sendStatus(safety);
      lastStatusMs = HAL_GetTick();
    }

    if (safety.checkWatchdog()) {
      sendStatus(safety);
      safetyPose(pca);
    }
  }
}
