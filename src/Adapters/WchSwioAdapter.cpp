#include "WchSwioAdapter.h"
#include "Inputs/InputKeys.h"

namespace {
constexpr uint8_t PROTOCOL_START = '!';
constexpr uint8_t PROTOCOL_ACK = '+';
constexpr uint8_t PROTOCOL_TEST = '?';
constexpr uint8_t PROTOCOL_POWER_ON = 'p';
constexpr uint8_t PROTOCOL_POWER_OFF = 'P';
constexpr uint8_t PROTOCOL_WRITE_REG = 'w';
constexpr uint8_t PROTOCOL_READ_REG = 'r';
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

#if 0
#define DisableISR()                                                           \
  do {                                                                         \
    XTOS_SET_INTLEVEL(XCHAL_EXCM_LEVEL);                                       \
    portbenchmarkINTERRUPT_DISABLE();                                          \
  } while (0)
#define EnableISR()                                                            \
  do {                                                                         \
    portbenchmarkINTERRUPT_RESTORE(0);                                         \
    XTOS_SET_INTLEVEL(0);                                                      \
  } while (0)
#else
#define DisableISR noInterrupts
#define EnableISR interrupts
#endif

void WchSwioAdapter::run(const WchSwioConfig &adapterConfig, IInput &input,
                         IHostSerial &hostSerialRef) {
  hostSerial = &hostSerialRef;
  config = adapterConfig;

  if (config.swioPin < 32) {
    swioOutW1tsReg = &GPIO.out_w1ts;
    swioOutW1tcReg = &GPIO.out_w1tc;
    swioEnableW1tsReg = &GPIO.enable_w1ts;
    swioEnableW1tcReg = &GPIO.enable_w1tc;
    swioInReg = &GPIO.in;
    swioPinMask = (1UL << config.swioPin);
  } else {
    swioOutW1tsReg = &GPIO.out1_w1ts.val;
    swioOutW1tcReg = &GPIO.out1_w1tc.val;
    swioEnableW1tsReg = &GPIO.enable1_w1ts.val;
    swioEnableW1tcReg = &GPIO.enable1_w1tc.val;
    swioInReg = &GPIO.in1.val;
    swioPinMask = (1UL << (config.swioPin - 32));
  }

  hostSerial->disableReboot();
  hostSerial->setRxBufferSize(256);
  hostSerial->begin(115200);

  uint32_t cpuFreq = getCpuFrequencyMhz();
  // 1 microsecond = cpuFreq cycles.
  // 250 ns = 0.25 us = cpuFreq / 4 cycles.
  // 500 ns = 0.50 us = cpuFreq / 2 cycles.
  // 750 ns = 0.75 us = (cpuFreq * 3) / 4 cycles.
  uint32_t c_250ns = cpuFreq / (4 * 3);
  uint32_t c_500ns = cpuFreq / (2 * 3);
  uint32_t c_750ns = cpuFreq * 3 / (4 * 3);

  pinMode(config.powerPin, OUTPUT);
  digitalWrite(config.powerPin, LOW); // target power off initially

  // Initialize SWIO pin as input (high-impedance)
  pinMode(config.swioPin, INPUT);

  writeByte(PROTOCOL_START);

  while (true) {
    uint8_t cmd = readByte(input);

    switch (cmd) {
    case PROTOCOL_TEST:
      writeByte(PROTOCOL_ACK);
      break;

    case PROTOCOL_POWER_ON:
      digitalWrite(config.powerPin, HIGH);
      swio_init(config.swioPin);
      swio_write_reg(config.swioPin, DMSHDWCFGR, 0x5aa50000 | (1 << 10),
                     c_250ns, c_750ns);
      swio_write_reg(config.swioPin, DMCFGR, 0x5aa50000 | (1 << 10), c_250ns,
                     c_750ns);
      swio_write_reg(config.swioPin, DMSHDWCFGR, 0x5aa50000 | (1 << 10),
                     c_250ns, c_750ns);
      swio_write_reg(config.swioPin, DMCFGR, 0x5aa50000 | (1 << 10), c_250ns,
                     c_750ns);
      swio_write_reg(config.swioPin, DMCONTROL, 0x00000001, c_250ns, c_750ns);
      swio_write_reg(config.swioPin, DMCONTROL, 0x00000001, c_250ns, c_750ns);
      writeByte(PROTOCOL_ACK);
      break;

    case PROTOCOL_POWER_OFF:
      digitalWrite(config.powerPin, LOW);
      writeByte(PROTOCOL_ACK);
      break;

    case PROTOCOL_WRITE_REG: {
      uint8_t reg = readByte(input);
      uint32_t val = 0;
      for (int i = 0; i < 4; ++i) {
        val |= (static_cast<uint32_t>(readByte(input)) << (i * 8));
      }
      swio_write_reg(config.swioPin, reg, val, c_250ns, c_750ns);
      writeByte(PROTOCOL_ACK);
      break;
    }

    case PROTOCOL_READ_REG: {
      uint8_t reg = readByte(input);
      uint32_t val =
          swio_read_reg(config.swioPin, reg, c_250ns, c_500ns, c_750ns);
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

static inline void delayCycles(uint32_t cycles) {
  asm volatile("1:	addi %[cycles], %[cycles], -1\n"
               "	bbci %[cycles], 31, 1b\n"
               : [cycles] "+r"(cycles));
}

/* Protocol is done in terms of `T`, where `T` is 1/(24 MHz/3) or 125 ns on the
CH32V003.

Normal mode is `2x`:

- Stop bit: 18T+
- One: 1-4T then 1-16T
- Zero: 6T-64T then 1-16T

10 ~= 2T
34 ~= 6T
*/

constexpr int kT = 5;

void WchSwioAdapter::swio_init(uint8_t pin) {
  *swioEnableW1tsReg = swioPinMask;
  *swioOutW1tsReg = swioPinMask;
  delay(5);
  *swioOutW1tcReg = swioPinMask;
  delay(20);
  *swioOutW1tsReg = swioPinMask;
  //  *swioEnableW1tcReg = swioPinMask;
  //  *swioEnableW1tsReg = swioPinMask;
}

inline void WchSwioAdapter::swio_send_one(uint8_t pin, uint32_t low_cycles,
                                          uint32_t high_cycles) {
  *swioOutW1tcReg = swioPinMask;
  delayCycles(2 * kT);
  *swioOutW1tsReg = swioPinMask;
  delayCycles(4 * kT);
}

inline void WchSwioAdapter::swio_send_zero(uint8_t pin, uint32_t low_cycles,
                                           uint32_t high_cycles) {
  *swioOutW1tcReg = swioPinMask;
  delayCycles(12 * kT);
  *swioOutW1tsReg = swioPinMask;
  delayCycles(2 * kT);
}

inline bool WchSwioAdapter::swio_recv_bit(uint8_t pin, uint32_t c_250ns,
                                          uint32_t c_500ns) {
  *swioOutW1tcReg = swioPinMask;
  delayCycles(2 * kT);
  *swioEnableW1tcReg = swioPinMask;
  *swioOutW1tsReg = swioPinMask;

  delayCycles(2 * kT);
  bool val = (*swioInReg & swioPinMask) != 0;
  delayCycles(4 * kT);
  while ((*swioInReg & swioPinMask) == 0) {
  }
  *swioEnableW1tsReg = swioPinMask;
  delayCycles(1 * kT);
  return val;
}

void WchSwioAdapter::swio_write_reg(uint8_t pin, uint8_t addr, uint32_t val,
                                    uint32_t c_250ns, uint32_t c_750ns) {
  DisableISR();
  // Start bit: 1 (send_one)
  swio_send_one(pin, c_250ns, c_250ns);

  // 7-bit Address, MSB first
  uint8_t tempAddr = addr;
  for (int i = 0; i < 7; ++i) {
    if (tempAddr & 0x40) {
      swio_send_one(pin, c_250ns, c_250ns);
    } else {
      swio_send_zero(pin, c_750ns, c_250ns);
    }
    tempAddr <<= 1;
  }

  // Start bit: 1 (send_one)
  swio_send_one(pin, c_250ns, c_250ns);

  // 32-bit word, MSB first
  uint32_t tempVal = val;
  for (int i = 0; i < 32; ++i) {
    if (tempVal & 0x80000000) {
      swio_send_one(pin, c_250ns, c_250ns);
    } else {
      swio_send_zero(pin, c_750ns, c_250ns);
    }
    tempVal <<= 1;
  }

  EnableISR();
  // Stop bit / cooldown.
  delayMicroseconds(10);
}

uint32_t WchSwioAdapter::swio_read_reg(uint8_t pin, uint8_t addr,
                                       uint32_t c_250ns, uint32_t c_500ns,
                                       uint32_t c_750ns) {
  DisableISR();
  // Start bit: 1 (send_one)
  swio_send_one(pin, c_250ns, c_250ns);

  // 7-bit Address, MSB first
  uint8_t tempAddr = addr;
  for (int i = 0; i < 7; ++i) {
    if (tempAddr & 0x40) {
      swio_send_one(pin, c_250ns, c_250ns);
    } else {
      swio_send_zero(pin, c_750ns, c_250ns);
    }
    tempAddr <<= 1;
  }

  // Start bit for read: 0 (send_zero)
  swio_send_zero(pin, c_750ns, c_250ns);

  // Receive 32-bit word, MSB first
  uint32_t val = 0;
  for (int i = 0; i < 32; ++i) {
    val <<= 1;
    if (swio_recv_bit(pin, c_250ns, c_500ns)) {
      val |= 1;
    }
  }

  EnableISR();

  // Stop bit / cooldown
  delayMicroseconds(10);

  return val;
}

uint8_t WchSwioAdapter::readByte(IInput &input) {
  while (hostSerial->available() <= 0) {
    if (inputRequestedReset(input)) {
      ESP.restart();
    }
  }
  return static_cast<uint8_t>(hostSerial->read());
}

void WchSwioAdapter::writeByte(uint8_t value) { hostSerial->write(value); }

bool WchSwioAdapter::inputRequestedReset(IInput &input) {
  return input.readChar() != KEY_NONE;
}
