#pragma once

#include "Interfaces/IHostSerial.h"
#include "Interfaces/IInput.h"
#include "driver/gpio.h"
#include "esp_cpu.h"
#include "soc/gpio_struct.h"
#include <Arduino.h>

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
  IRAM_ATTR ALWAYS_INLINE static void delay_cycles(uint32_t cycles);
  IRAM_ATTR ALWAYS_INLINE static void
  swio_send_one(uint8_t pin, uint32_t low_cycles, uint32_t high_cycles);
  IRAM_ATTR ALWAYS_INLINE static void
  swio_send_zero(uint8_t pin, uint32_t low_cycles, uint32_t high_cycles);
  IRAM_ATTR ALWAYS_INLINE static bool
  swio_recv_bit(uint8_t pin, uint32_t c_250ns, uint32_t c_500ns);

  static void swio_write_reg(uint8_t pin, uint8_t addr, uint32_t val,
                             uint32_t c_250ns, uint32_t c_750ns);
  static uint32_t swio_read_reg(uint8_t pin, uint8_t addr, uint32_t c_250ns,
                                uint32_t c_500ns, uint32_t c_750ns);

  static int readByte(IInput &input);
  static void writeByte(uint8_t value);
  static bool inputRequestedReset(IInput &input);

  static inline WchSwioConfig config = {0, 0};
  static inline IHostSerial *hostSerial = nullptr;

  static inline volatile uint32_t *swioOutW1tsReg = nullptr;
  static inline volatile uint32_t *swioOutW1tcReg = nullptr;
  static inline volatile uint32_t *swioEnableW1tsReg = nullptr;
  static inline volatile uint32_t *swioEnableW1tcReg = nullptr;
  static inline volatile uint32_t *swioInReg = nullptr;
  static inline uint32_t swioPinMask = 0;
};
