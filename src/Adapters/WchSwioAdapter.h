#pragma once

#include "Interfaces/IHostSerial.h"
#include "Interfaces/IInput.h"
#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "esp_cpu.h"
#include "soc/gpio_struct.h"
#include <Arduino.h>
#include <memory>
#include <type_traits>

struct rmt_channel_deleter {
  void operator()(rmt_channel_handle_t chan) const {
    if (chan != nullptr) {
      rmt_del_channel(chan);
    }
  }
};

struct rmt_encoder_deleter {
  void operator()(rmt_encoder_handle_t encoder) const {
    if (encoder != nullptr) {
      rmt_del_encoder(encoder);
    }
  }
};

using rmt_channel_unique_ptr =
    std::unique_ptr<std::remove_pointer_t<rmt_channel_handle_t>,
                    rmt_channel_deleter>;
using rmt_encoder_unique_ptr =
    std::unique_ptr<std::remove_pointer_t<rmt_encoder_handle_t>,
                    rmt_encoder_deleter>;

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

  static inline rmt_channel_unique_ptr tx_channel;
  static inline rmt_channel_unique_ptr rx_channel;
  static inline rmt_encoder_unique_ptr copy_encoder;

  static inline WchSwioConfig config = {0, 0};
  static inline IHostSerial *hostSerial = nullptr;
};
