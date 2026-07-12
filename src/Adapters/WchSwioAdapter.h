#pragma once

#include "Interfaces/IHostSerial.h"
#include "Interfaces/IInput.h"
#include "driver/gpio.h"
#include "esp_cpu.h"
#include "soc/gpio_struct.h"
#include <Arduino.h>
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_rx.h"

#define ALWAYS_INLINE inline __attribute__((always_inline))

struct WchSwioConfig {
  uint8_t swioPin;
  uint8_t powerPin;
};

class WchSwioAdapter {
public:
  static void run(const WchSwioConfig &config, IInput &input,
                  IHostSerial &hostSerial);

private:
  static void swio_init(uint8_t pin);


  static inline rmt_symbol_word_t make_swio_symbol(bool bit);

  static void swio_write_reg(uint8_t pin, uint8_t addr, uint32_t val);
  static uint32_t swio_read_reg(uint8_t pin, uint8_t addr);

  static int readByte(IInput &input);
  static void writeByte(uint8_t value);
  static bool inputRequestedReset(IInput &input);

  static inline rmt_channel_handle_t tx_channel = nullptr;
  static inline rmt_channel_handle_t rx_channel = nullptr;
  static inline rmt_encoder_handle_t copy_encoder = nullptr;

  static inline WchSwioConfig config = {0, 0};
  static inline IHostSerial *hostSerial = nullptr;
};
