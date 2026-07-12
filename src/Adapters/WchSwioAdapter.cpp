#include "WchSwioAdapter.h"
#include "Inputs/InputKeys.h"
#include "esp32-hal.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

namespace {
constexpr uint8_t PROTOCOL_START = '!';
constexpr uint8_t PROTOCOL_ACK = '+';
constexpr uint8_t PROTOCOL_TEST = '?';
constexpr uint8_t PROTOCOL_POWER_ON = 'p';
constexpr uint8_t PROTOCOL_POWER_OFF = 'P';
constexpr uint8_t PROTOCOL_WRITE_REG = 'w';
constexpr uint8_t PROTOCOL_READ_REG = 'r';
constexpr uint8_t PROTOCOL_EXIT = '.';
} // namespace

#define DMDATA0 0x04
#define DMDATA1 0x05
#define DMCONTROL 0x10
#define DMSTATUS 0x11
#define DMHARTINFO 0x12
#define DMABSTRACTCS 0x16
#define DMCOMMAND 0x17
#define DMABSTRACTAUTO 0x18
#define DMPROGBUF0 0x20
#define DMPROGBUF1 0x21
#define DMPROGBUF2 0x22
#define DMPROGBUF3 0x23
#define DMPROGBUF4 0x24
#define DMPROGBUF5 0x25
#define DMPROGBUF6 0x26
#define DMPROGBUF7 0x27

#define DMCPBR 0x7C
#define DMCFGR 0x7D
#define DMSHDWCFGR 0x7E

/* Protocol is done in terms of `T`, where `T` is 1/(24 MHz/3) or 125 ns on the
CH32V003.

Normal mode is `2x`:

- Stop bit: 18T+
- One: 1-4T then 1-16T
- Zero: 6T-64T then 1-16T

10 ~= 2T
34 ~= 6T

On response, with a 250 ns low start bit, the line is low for a total of 800 to
850 ns, or ~6.5 T.

*/

void WchSwioAdapter::run(const WchSwioConfig &adapterConfig, IInput &input,
                         IHostSerial &hostSerialRef) {
  hostSerial = &hostSerialRef;
  config = adapterConfig;

  hostSerial->disableReboot();
  hostSerial->setRxBufferSize(256);
  hostSerial->begin(115200);

  pinMode(config.powerPin, OUTPUT);
  digitalWrite(config.powerPin, LOW); // target power off initially

  // Initialize SWIO pin as input (high-impedance)
  pinMode(config.swioPin, OUTPUT_OPEN_DRAIN);

  writeByte(PROTOCOL_START);

  while (true) {
    int cmd = readByte(input);

    switch (cmd) {
    case PROTOCOL_TEST:
      writeByte(PROTOCOL_ACK);
      break;

    case PROTOCOL_POWER_ON:
      digitalWrite(config.powerPin, HIGH);
      swio_init(config.swioPin);

      swio_write_reg(config.swioPin, DMSHDWCFGR, 0x5aa50000 | (1 << 10));
      swio_write_reg(config.swioPin, DMCFGR, 0x5aa50000 | (1 << 10));
      swio_write_reg(config.swioPin, DMSHDWCFGR, 0x5aa50000 | (1 << 10));
      swio_write_reg(config.swioPin, DMCFGR, 0x5aa50000 | (1 << 10));
      swio_write_reg(config.swioPin, DMCONTROL, 0x00000001);
      swio_write_reg(config.swioPin, DMCONTROL, 0x00000001);
      writeByte(PROTOCOL_ACK);
      break;

    case PROTOCOL_POWER_OFF:
      digitalWrite(config.powerPin, LOW);
      writeByte(PROTOCOL_ACK);
      break;

    case PROTOCOL_EXIT:
      writeByte(PROTOCOL_ACK);
      delay(5);
      return;

    case PROTOCOL_WRITE_REG: {
      uint8_t reg = readByte(input);
      uint32_t val = 0;
      for (int i = 0; i < 4; ++i) {
        val |= (static_cast<uint32_t>(readByte(input)) << (i * 8));
      }
      swio_write_reg(config.swioPin, reg, val);
      writeByte(PROTOCOL_ACK);
      break;
    }

    case PROTOCOL_READ_REG: {
      uint8_t reg = readByte(input);
      uint32_t val = swio_read_reg(config.swioPin, reg);
      for (int i = 0; i < 4; ++i) {
        writeByte(static_cast<uint8_t>((val >> (i * 8)) & 0xFF));
      }
      break;
    }

    default:
      break;
    }
  }
}

rmt_symbol_word_t WchSwioAdapter::make_swio_symbol(bool bit) {
  // T to 2T low for 1, 4T to 32T low for 0, followed by T to 8T high.
  return {.duration0 = (bit ? uint16_t{2} : uint16_t{8}),
          .level0 = 0,
          .duration1 = 2,
          .level1 = 1};
}

void WchSwioAdapter::swio_init(uint8_t pin) {
  if (tx_channel != nullptr) {
    if (copy_encoder != nullptr) {
      rmt_del_encoder(copy_encoder);
      copy_encoder = nullptr;
    }
    rmt_del_channel(tx_channel);
    tx_channel = nullptr;
  }
  if (rx_channel != nullptr) {
    rmt_del_channel(rx_channel);
    rx_channel = nullptr;
  }

  rmt_tx_channel_config_t tx_cfg = {
      .gpio_num = (gpio_num_t)pin,
      .clk_src = RMT_CLK_SRC_DEFAULT,
      .resolution_hz = 8000000,
      .mem_block_symbols = 64,
      .trans_queue_depth = 4,
      .flags = {.io_loop_back = 1, .io_od_mode = 1}};

  if (rmt_new_tx_channel(&tx_cfg, &tx_channel) == ESP_OK) {
    rmt_copy_encoder_config_t copy_encoder_cfg = {};
    if (rmt_new_copy_encoder(&copy_encoder_cfg, &copy_encoder) == ESP_OK) {
      rmt_enable(tx_channel);
    }
  }

  if (tx_channel != nullptr && copy_encoder != nullptr) {
    rmt_symbol_word_t init_symbols[] = {
        {.duration0 = 256, .level0 = 1, .duration1 = 256, .level1 = 1},
        // At least 256 cycles low to reset.
        {.duration0 = 256, .level0 = 0, .duration1 = 256, .level1 = 0},
        {.duration0 = 1, .level0 = 1, .duration1 = 1, .level1 = 1},
    };

    rmt_transmit_config_t transmit_cfg = {.flags = {.eot_level = 1}};
    rmt_transmit(tx_channel, copy_encoder, init_symbols, sizeof(init_symbols),
                 &transmit_cfg);
    rmt_tx_wait_all_done(tx_channel, -1);
  }

  rmt_rx_channel_config_t rx_cfg = {.gpio_num = (gpio_num_t)pin,
                                    .clk_src = RMT_CLK_SRC_DEFAULT,
                                    .resolution_hz = 8000000,
                                    .mem_block_symbols = 64,
                                    .flags = {.io_loop_back = 1}};

  if (rmt_new_rx_channel(&rx_cfg, &rx_channel) == ESP_OK) {
    rmt_enable(rx_channel);
  }
}

constexpr int kStop = 18;

void WchSwioAdapter::swio_write_reg(uint8_t pin, uint8_t addr, uint32_t val) {
  rmt_symbol_word_t symbols[1 + 7 + 1 + 32 + 1 + 1] = {};
  int idx = 0;

  // Start bit: 1
  symbols[idx++] = make_swio_symbol(true);

  // 7-bit Address, MSB first
  uint8_t tempAddr = addr;
  for (int i = 0; i < 7; ++i) {
    symbols[idx++] = make_swio_symbol((tempAddr & 0x40) != 0);
    tempAddr <<= 1;
  }

  // Write command.
  symbols[idx++] = make_swio_symbol(true);

  // 32-bit word, MSB first
  uint32_t tempVal = val;
  for (int i = 0; i < 32; ++i) {
    symbols[idx++] = make_swio_symbol((tempVal & 0x80000000) != 0);
    tempVal <<= 1;
  }

  // Stop bit.
  symbols[idx++] = {
      .duration0 = kStop, .level0 = 1, .duration1 = 1, .level1 = 1};

  if (tx_channel != nullptr && copy_encoder != nullptr) {
    rmt_transmit_config_t transmit_cfg = {.flags = {.eot_level = 1}};
    rmt_transmit(tx_channel, copy_encoder, symbols,
                 idx * sizeof(rmt_symbol_word_t), &transmit_cfg);
    rmt_tx_wait_all_done(tx_channel, -1);
  }
}

uint32_t WchSwioAdapter::swio_read_reg(uint8_t pin, uint8_t addr) {
  rmt_symbol_word_t symbols[9 + 32 + 10] = {};
  int idx = 0;

  // Start bit: 1
  symbols[idx++] = make_swio_symbol(true);

  // 7-bit Address, MSB first
  uint8_t tempAddr = addr;
  for (int i = 0; i < 7; ++i) {
    symbols[idx++] = make_swio_symbol((tempAddr & 0x40) != 0);
    tempAddr <<= 1;
  }

  symbols[idx++] = make_swio_symbol(false);

  // Start bit for read: 0
  for (int i = 0; i < 32; ++i) {
    symbols[idx++] = {
        .duration0 = 2, .level0 = 0, .duration1 = kStop / 2, .level1 = 1};
  }
  symbols[idx++] = {
      .duration0 = kStop, .level0 = 1, .duration1 = 1, .level1 = 1};

  rmt_symbol_word_t rx_buffer[64] = {};
  if (rx_channel != nullptr) {
    rmt_receive_config_t receive_cfg = {
        .signal_range_min_ns = 0,
        .signal_range_max_ns = 20000, // 20 us timeout to detect EOT
    };
    rmt_receive(rx_channel, rx_buffer, sizeof(rx_buffer), &receive_cfg);
  }

  if (tx_channel != nullptr && copy_encoder != nullptr) {
    rmt_transmit_config_t transmit_cfg = {.flags = {
                                              .eot_level = 1,
                                          }};
    rmt_transmit(tx_channel, copy_encoder, symbols,
                 idx * sizeof(rmt_symbol_word_t), &transmit_cfg);
    rmt_tx_wait_all_done(tx_channel, -1);
  }
  // Wait for RMT RX to capture the last bits and detect EOT (20 us timeout)
  delayMicroseconds(25);
  if (rx_channel != nullptr) {
    rmt_disable(rx_channel);
  }

  uint32_t val = 0;
  // Count received symbols
  int num_symbols = 0;
  for (int i = 0; i < 64; ++i) {
    if (rx_buffer[i].duration0 == 0 && rx_buffer[i].duration1 == 0) {
      break;
    }
    num_symbols++;
  }

  if (num_symbols >= 41) {
    for (int i = 0; i < 32; ++i) {
      val <<= 1;
      // Index 9 is the first data bit (MSB)
      if (rx_buffer[9 + i].level0 == 0 && rx_buffer[9 + i].duration0 < 5) {
        val |= 1;
      }
    }
  }
  if (rx_channel != nullptr) {
    rmt_enable(rx_channel);
  }

  return val;
}

int WchSwioAdapter::readByte(IInput &input) {
  while (hostSerial->available() <= 0) {
    if (inputRequestedReset(input)) {
      ESP.restart();
    }
  }
  return hostSerial->read();
}

void WchSwioAdapter::writeByte(uint8_t value) { hostSerial->write(value); }

bool WchSwioAdapter::inputRequestedReset(IInput &input) {
  return input.readChar() != KEY_NONE;
}
