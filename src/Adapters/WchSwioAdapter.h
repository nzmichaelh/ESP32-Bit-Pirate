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

struct WchSwioConfig {
    uint8_t swioPin;
    uint8_t powerPin;
};

class WchSwioAdapter {
public:
    static void run(const WchSwioConfig& config, IInput& input, IHostSerial& hostSerial);

private:
    enum class Command : uint8_t {
        Start = '!',
        Ack = '+',
        Nack = '-',
        Test = '?',
        PowerOn = 'p',
        PowerOff = 'P',
        WriteReg = 'w',
        ReadReg = 'r',
        Exit = '.',
    };

    enum class Register : uint8_t {
        DmData0 = 0x04,
        DmData1 = 0x05,
        DmControl = 0x10,
        DmStatus = 0x11,
        DmHartInfo = 0x12,
        DmAbstractCs = 0x16,
        DmCommand = 0x17,
        DmAbstractAuto = 0x18,
        DmProgBuf0 = 0x20,
        DmProgBuf1 = 0x21,
        DmProgBuf2 = 0x22,
        DmProgBuf3 = 0x23,
        DmProgBuf4 = 0x24,
        DmProgBuf5 = 0x25,
        DmProgBuf6 = 0x26,
        DmProgBuf7 = 0x27,
        DmCpbr = 0x7C,
        DmCfgr = 0x7D,
        DmShdwCfgr = 0x7E,
    };

    static inline rmt_channel_handle_t txChannel = nullptr;
    static inline rmt_channel_handle_t rxChannel = nullptr;
    static inline rmt_encoder_handle_t copyEncoder = nullptr;

    static inline WchSwioConfig config = {0, 0};
    static inline IHostSerial* hostSerial = nullptr;

    static void swioInit(uint8_t pin);
    static inline rmt_symbol_word_t makeSwioSymbol(bool bit);
    static void swioWriteReg(uint8_t pin, Register reg, uint32_t val);
    static uint32_t swioReadReg(uint8_t pin, Register reg);

    static int readByte(IInput& input);
    static void writeByte(uint8_t value);
    static void writeCommand(Command value);
    static bool inputRequestedReset(IInput& input);
};
