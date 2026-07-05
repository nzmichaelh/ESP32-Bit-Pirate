#include "WchSwioAdapter.h"
#include "Data/InputKeys.h"
#include "esp32-hal.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Protocol is done in terms of `T`, where `T` is 1/(24 MHz/3) or 125 ns on
// the CH32V003.
//
// Normal mode is `2x` with:
//
// - Stop bit: 18T+
// - One: 1-4T then 1-16T
// - Zero: 6T-64T then 1-16T
//
// On response, with a 250 ns low start bit, the line is low for a total of
// 800 to 850 ns, or ~6.5 T.

constexpr int Stop = 18;

void WchSwioAdapter::run(const WchSwioConfig& adapterConfig, IInput& input, IHostSerial& hostSerialRef) {
    hostSerial = &hostSerialRef;
    config = adapterConfig;

    hostSerial->disableReboot();
    hostSerial->setRxBufferSize(256);
    hostSerial->begin(115200);

    pinMode(config.powerPin, OUTPUT);
    digitalWrite(config.powerPin, LOW); // target power off initially

    // Initialize SWIO pin as input (high-impedance)
    pinMode(config.swioPin, OUTPUT_OPEN_DRAIN);
    writeCommand(Command::Start);

    while (true) {
        Command command = static_cast<Command>(readByte(input));

        switch (command) {
            case Command::Test:
                writeCommand(Command::Ack);
                break;

            case Command::PowerOn:
                digitalWrite(config.powerPin, HIGH);
                swioInit(config.swioPin);

                swioWriteReg(config.swioPin, Register::DmShdwCfgr, 0x5aa50000 | (1 << 10));
                swioWriteReg(config.swioPin, Register::DmCfgr, 0x5aa50000 | (1 << 10));
                swioWriteReg(config.swioPin, Register::DmShdwCfgr, 0x5aa50000 | (1 << 10));
                swioWriteReg(config.swioPin, Register::DmCfgr, 0x5aa50000 | (1 << 10));
                swioWriteReg(config.swioPin, Register::DmControl, 0x00000001);
                swioWriteReg(config.swioPin, Register::DmControl, 0x00000001);
                writeCommand(Command::Ack);
                break;

            case Command::PowerOff:
                digitalWrite(config.powerPin, LOW);
                writeCommand(Command::Ack);
                break;

            case Command::Exit:
                writeCommand(Command::Ack);
                delay(5);
                ESP.restart();
                return;

            case Command::WriteReg: {
                Register reg = static_cast<Register>(readByte(input));
                uint32_t value = 0;
                for (int i = 0; i < 4; ++i) {
                    value >>= 8;
                    value |= readByte(input) << 24;
                }
                swioWriteReg(config.swioPin, reg, value);
                writeCommand(Command::Ack);
                break;
            }

            case Command::ReadReg: {
                Register reg = static_cast<Register>(readByte(input));
                uint32_t value = swioReadReg(config.swioPin, reg);
                for (int i = 0; i < 4; ++i) {
                    writeByte(static_cast<uint8_t>(value));
                    value >>= 8;
                }
                break;
            }

            default:
                writeCommand(Command::Nack);
                break;
        }
    }
}

rmt_symbol_word_t WchSwioAdapter::makeSwioSymbol(bool bit) {
    // T to 2T low for 1, 4T to 32T low for 0, followed by T to 8T high.
    return {.duration0 = (bit ? uint16_t{2} : uint16_t{8}), .level0 = 0, .duration1 = 2, .level1 = 1};
}

void WchSwioAdapter::swioInit(uint8_t pin) {
    if (copyEncoder != nullptr) {
        rmt_del_encoder(copyEncoder);
        copyEncoder = nullptr;
    }
    if (txChannel != nullptr) {
        rmt_del_channel(txChannel);
        txChannel = nullptr;
    }
    if (rxChannel != nullptr) {
        rmt_del_channel(rxChannel);
        rxChannel = nullptr;
    }

    rmt_tx_channel_config_t txCfg = {.gpio_num = (gpio_num_t)pin,
                                     .clk_src = RMT_CLK_SRC_DEFAULT,
                                     .resolution_hz = 8000000,
                                     .mem_block_symbols = 64,
                                     .trans_queue_depth = 4,
                                     .flags = {.io_loop_back = 1, .io_od_mode = 1}};

    if (rmt_new_tx_channel(&txCfg, &txChannel) == ESP_OK) {
        rmt_copy_encoder_config_t copyEncoderCfg = {};
        if (rmt_new_copy_encoder(&copyEncoderCfg, &copyEncoder) == ESP_OK) {
            rmt_enable(txChannel);
        }
    }

    if (txChannel && copyEncoder) {
        rmt_symbol_word_t initSymbols[] = {
            {.duration0 = 256, .level0 = 1, .duration1 = 256, .level1 = 1},
            // At least 256 cycles low to reset.
            {.duration0 = 256, .level0 = 0, .duration1 = 256, .level1 = 0},
            {.duration0 = 1, .level0 = 1, .duration1 = 1, .level1 = 1},
        };

        rmt_transmit_config_t transmitCfg = {.flags = {.eot_level = 1}};
        rmt_transmit(txChannel, copyEncoder, initSymbols, sizeof(initSymbols), &transmitCfg);
        rmt_tx_wait_all_done(txChannel, -1);
    }

    rmt_rx_channel_config_t rxCfg = {.gpio_num = (gpio_num_t)pin,
                                     .clk_src = RMT_CLK_SRC_DEFAULT,
                                     .resolution_hz = 8000000,
                                     .mem_block_symbols = 64,
                                     .flags = {.io_loop_back = 1}};

    if (rmt_new_rx_channel(&rxCfg, &rxChannel) == ESP_OK) {
        rmt_enable(rxChannel);
    }
}

void WchSwioAdapter::swioWriteReg(uint8_t pin, Register reg, uint32_t val) {
    rmt_symbol_word_t symbols[1 + 7 + 1 + 32 + 1 + 1] = {};
    int idx = 0;

    // Start bit: 1
    symbols[idx++] = makeSwioSymbol(true);

    // 7-bit Address, MSB first
    uint8_t tempAddr = static_cast<uint8_t>(reg);
    for (int i = 0; i < 7; ++i) {
        symbols[idx++] = makeSwioSymbol((tempAddr & 0x40) != 0);
        tempAddr <<= 1;
    }

    // Write command.
    symbols[idx++] = makeSwioSymbol(true);

    // 32-bit word, MSB first
    uint32_t tempVal = val;
    for (int i = 0; i < 32; ++i) {
        symbols[idx++] = makeSwioSymbol((tempVal & 0x80000000) != 0);
        tempVal <<= 1;
    }

    // Stop bit.
    symbols[idx++] = {.duration0 = Stop, .level0 = 1, .duration1 = 1, .level1 = 1};

    if (txChannel && copyEncoder) {
        rmt_transmit_config_t transmitCfg = {.flags = {.eot_level = 1}};
        rmt_transmit(txChannel, copyEncoder, symbols, idx * sizeof(rmt_symbol_word_t), &transmitCfg);
        rmt_tx_wait_all_done(txChannel, -1);
    }
}

uint32_t WchSwioAdapter::swioReadReg(uint8_t pin, Register reg) {
    rmt_symbol_word_t symbols[9 + 32 + 10] = {};
    int idx = 0;

    // Start bit: 1
    symbols[idx++] = makeSwioSymbol(true);

    // 7-bit Address, MSB first
    uint8_t tempAddr = static_cast<uint8_t>(reg);
    for (int i = 0; i < 7; ++i) {
        symbols[idx++] = makeSwioSymbol((tempAddr & 0x40) != 0);
        tempAddr <<= 1;
    }

    symbols[idx++] = makeSwioSymbol(false);

    // Start bit for read: 0
    for (int i = 0; i < 32; ++i) {
        symbols[idx++] = {.duration0 = 2, .level0 = 0, .duration1 = Stop / 2, .level1 = 1};
    }
    symbols[idx++] = {.duration0 = Stop, .level0 = 1, .duration1 = 1, .level1 = 1};

    rmt_symbol_word_t rxBuffer[64] = {};
    if (rxChannel) {
        rmt_receive_config_t receiveCfg = {
            .signal_range_min_ns = 0,
            .signal_range_max_ns = 20000, // 20 us timeout to detect EOT
        };
        rmt_receive(rxChannel, rxBuffer, sizeof(rxBuffer), &receiveCfg);
    }

    if (txChannel && copyEncoder) {
        rmt_transmit_config_t transmitCfg = {.flags = {
                                                 .eot_level = 1,
                                             }};
        rmt_transmit(txChannel, copyEncoder, symbols, idx * sizeof(rmt_symbol_word_t), &transmitCfg);
        rmt_tx_wait_all_done(txChannel, -1);
    }
    // Wait for RMT RX to capture the last bits and detect EOT (20 us
    // timeout)
    delayMicroseconds(25);
    if (rxChannel) {
        rmt_disable(rxChannel);
    }

    uint32_t val = 0;
    // Count received symbols
    int numSymbols = 0;
    for (int i = 0; i < 64; ++i) {
        if (rxBuffer[i].duration0 == 0 && rxBuffer[i].duration1 == 0) {
            break;
        }
        numSymbols++;
    }

    if (numSymbols >= 41) {
        for (int i = 0; i < 32; ++i) {
            val <<= 1;
            // Index 9 is the first data bit (MSB)
            if (rxBuffer[9 + i].level0 == 0 && rxBuffer[9 + i].duration0 < 5) {
                val |= 1;
            }
        }
    }
    if (rxChannel) {
        rmt_enable(rxChannel);
    }

    return val;
}

int WchSwioAdapter::readByte(IInput& input) {
    while (hostSerial->available() <= 0) {
        if (inputRequestedReset(input)) {
            ESP.restart();
        }
    }
    return hostSerial->read();
}

void WchSwioAdapter::writeByte(uint8_t value) {
    hostSerial->write(value);
}

void WchSwioAdapter::writeCommand(Command value) {
    writeByte(static_cast<uint8_t>(value));
}

bool WchSwioAdapter::inputRequestedReset(IInput& input) {
    return input.readChar() != KEY_NONE;
}
