// A driver for the Ebyte E22 UART LoRa modules. Ours is the E22-400T30D, but
// the T22S, T22D and T30S speak the same protocol, so they should just work.
//
// Don't think of it as a LoRa chip. It's a serial modem that happens to have
// LoRa inside: you talk to it over UART, pick a mode with M0/M1, and watch AUX
// to see whether it's busy. This class handles the mode juggling, the
// register protocol (C0/C1/C2, manual section 6) and plain send/receive.
// Framing is deliberately not our problem here; the sketch owns that.
//
// Has to fit on an ATmega328PB with 2 KB of RAM, so every byte counts. Also
// runs on ESP32, which has RAM to spare.

#pragma once

#include <Arduino.h>

// These enums mirror the register bit fields in manual section 6.3, so the
// numbers aren't arbitrary. Don't renumber them.

enum class E22Mode : uint8_t {
  Transmission  = 0,  // M1=0 M0=0  the everyday mode: send and receive
  WOR           = 1,  // M1=0 M0=1  wake-on-radio, which we never use
  Configuration = 2,  // M1=1 M0=0  register access; the UART is stuck at 9600 8N1 here
  Sleep         = 3,  // M1=1 M0=1
};

// REG0 bits 7:5
enum class E22UartBaud : uint8_t {
  B1200 = 0, B2400 = 1, B4800 = 2, B9600 = 3,
  B19200 = 4, B38400 = 5, B57600 = 6, B115200 = 7,
};

// REG0 bits 4:3
enum class E22Parity : uint8_t { N8 = 0, O8 = 1, E8 = 2 };

// REG0 bits 2:0. On the 400 MHz modules, codes 0..2 all mean 2.4 kbps.
// If you came here looking for a spreading factor setting: there isn't one.
// This knob is all the firmware gives you (we tried hard to find another).
enum class E22AirRate : uint8_t {
  Rate2k4  = 0b010,  // factory default, and the slowest
  Rate4k8  = 0b011,
  Rate9k6  = 0b100,
  Rate19k2 = 0b101,
  Rate38k4 = 0b110,
  Rate62k5 = 0b111,
};

// REG1 bits 7:6
enum class E22PacketSize : uint8_t { B240 = 0, B128 = 1, B64 = 2, B32 = 3 };

// REG1 bits 1:0. Every module uses the same four codes, and Level0 is the
// loudest. The dBm names are just friendlier aliases for the same numbers.
enum class E22TxPower : uint8_t {
  Level0 = 0, Level1 = 1, Level2 = 2, Level3 = 3,
  dBm30 = 0, dBm27 = 1, dBm24 = 2, dBm21 = 3,   // T30S / T30D
  dBm22 = 0, dBm17 = 1, dBm14 = 2, dBm10 = 3,   // T22S / T22D
};

// All nine config registers (0x00..0x08), unpacked into something a human
// can read.
struct E22Config {
  uint16_t address = 0x0000;      // 00h,01h. 0xFFFF means broadcast, and hear everyone
  uint8_t netId = 0;              // 02h
  // 03h
  E22UartBaud uartBaud = E22UartBaud::B9600;
  E22Parity parity = E22Parity::N8;
  E22AirRate airRate = E22AirRate::Rate2k4;
  // 04h
  E22PacketSize packetSize = E22PacketSize::B240;
  bool ambientRssi = false;       // unlocks the noise/RSSI register reads in mode 0
  bool softwareModeSwitch = false;
  E22TxPower txPower = E22TxPower::Level0;
  // 05h. Frequency = 410.125 MHz + channel MHz, so the factory 23 is 433.125.
  // Keep away from 25..28: the satellite's main radio lives on 436.4 MHz.
  uint8_t channel = 23;
  // 06h
  bool rssiByte = false;          // module tacks an RSSI byte onto every received packet
  bool fixedPoint = false;        // first 3 bytes you send = destination address + channel
  bool relay = false;
  bool lbt = false;               // listen before talk
  bool worTransmitter = false;
  uint8_t worCycle = 3;           // (n+1) * 500 ms
  uint16_t cryptKey = 0;          // 07h,08h. Write-only; reading it back always gives 0.

  static constexpr size_t kBytes = 9;
  void toBytes(uint8_t out[kBytes]) const;
  static E22Config fromBytes(const uint8_t in[kBytes]);

  uint16_t packetSizeBytes() const;
  uint32_t uartBaudValue() const;
  uint32_t frequencyKHz() const { return 410125UL + 1000UL * channel; }  // 400 MHz band
};

class E22 {
 public:
  // Pass -1 for any pin you didn't wire. M0 and M1 are a must, otherwise we
  // can never get into configuration mode. AUX is nice to have; without it we
  // fall back to fixed delays (and that's the path that flies). The DIP
  // modules don't have a RESET pin at all.
  //
  // uart can be a HardwareSerial or a SoftwareSerial, really any Stream that
  // also has begin(baud) and end(). The flight board put the module on
  // PD2/PD3, which isn't a hardware UART, so it's SoftwareSerial up there.
  // We don't include SoftwareSerial ourselves; the sketch pulls it in if it
  // needs it.
  template <typename SerialT>
  E22(SerialT& uart, int8_t pinM0, int8_t pinM1, int8_t pinAux, int8_t pinReset = -1)
      : uart_(uart), port_(&uart), reopen_(&reopenPort<SerialT>),
        pinM0_(pinM0), pinM1_(pinM1), pinAux_(pinAux), pinReset_(pinReset) {}

  // Sets up the pins, opens the port at uartBaud and drops into transmission
  // mode. uartBaud has to match what the module has stored (9600 from the
  // factory), or you'll be talking to it in gibberish. rxPin/txPin only
  // matter on ESP32. Returns false if AUX never comes back up.
  bool begin(uint32_t uartBaud = 9600, int8_t rxPin = -1, int8_t txPin = -1);

  // Modes
  bool setMode(E22Mode mode);
  E22Mode mode() const { return mode_; }
  bool waitIdle(uint32_t timeoutMs = kDefaultTimeoutMs);  // AUX high, or we give up
  bool isIdle() const;
  bool hardReset();  // pulses RESET, if you gave us a RESET pin

  // Configuration. Each of these hops into configuration mode, does its
  // thing, and hops back to wherever you were. We never trust a write: it
  // gets read back and compared, and you get false if the module disagrees.
  bool readConfig(E22Config& out);
  bool writeConfig(const E22Config& cfg, bool persist = true);

  bool setChannel(uint8_t channel, bool persist = true);
  bool setAirRate(E22AirRate rate, bool persist = false);
  bool setTxPower(E22TxPower power, bool persist = true);
  bool setAddress(uint16_t address, uint8_t netId, bool persist = true);
  bool setRssiByte(bool enable, bool persist = true);
  bool setAmbientRssi(bool enable, bool persist = true);

  // Sends an AT command in configuration mode and hands back the reply minus
  // the CR/LF. atCommand("AT+FWCODE=?"), for instance, gives "FWCODE=7453-0-23".
  bool atCommand(const char* cmd, char* reply, size_t replyLen,
                 uint32_t timeoutMs = kDefaultTimeoutMs);
  bool readFirmwareVersion(char* buf, size_t len);

  // Data. Transmission mode only; anywhere else these send nothing.
  // send() chops the data into packet-sized pieces and waits for AUX before
  // each one. Returns how many bytes actually went out.
  size_t send(const uint8_t* data, size_t len);
  size_t send(const char* text) { return send((const uint8_t*)text, strlen(text)); }
  // Fixed-point mode: puts destination address + channel in front for you.
  // Only makes sense with cfg.fixedPoint on.
  size_t sendTo(uint16_t address, uint8_t channel, const uint8_t* data, size_t len);

  size_t available();
  // Raw bytes, exactly as the module spits them out. With the RSSI byte
  // enabled, it's the last byte of each packet. We leave it in on purpose:
  // only the sketch knows where its packets end.
  size_t read(uint8_t* buf, size_t maxLen);
  int readByte();  // -1 if nothing's waiting
  void flushInput();

  // Noise floor (register 0x00) and RSSI of the last packet (register 0x01),
  // in dBm. Needs cfg.ambientRssi, and only works in transmission mode.
  bool readAmbientRssi(int& dbm);
  bool readLastPacketRssi(int& dbm);

  // Turns the RSSI byte after a packet into dBm. A 0 byte means "no valid
  // reading" and comes out as 0. You'll see it on the bench when the two
  // modules sit so close together that the receiver is simply overwhelmed.
  static int rssiByteToDbm(uint8_t b) { return b == 0 ? 0 : -(256 - (int)b); }

  // The last configuration we read or wrote, i.e. our best guess at what's
  // in the module right now.
  const E22Config& config() const { return cfg_; }
  bool configKnown() const { return cfgKnown_; }

  static constexpr uint32_t kDefaultTimeoutMs = 1000;
  static constexpr uint32_t kConfigBaud = 9600;

 private:
  bool enterConfig(E22Mode& previous);
  bool leaveConfig(E22Mode previous);
  bool readRegisters(uint8_t addr, uint8_t len, uint8_t* out);
  bool writeRegisters(uint8_t cmd, uint8_t addr, uint8_t len, const uint8_t* data);
  bool readBytes(uint8_t* buf, size_t len, uint32_t timeoutMs);
  bool readRssiRegister(uint8_t addr, int& dbm);
  bool updateConfig(bool persist, void (*mutate)(E22Config&, uint32_t), uint32_t arg);
  void openSerial(uint32_t baud);
  void driveModePins(E22Mode mode);

  // A small trick: begin() and end() aren't part of Stream, so the
  // constructor stashes a function that still remembers the real port type.
  // Saves us from making the whole class a template.
  template <typename SerialT>
  static void reopenPort(void* port, uint32_t baud, int8_t rxPin, int8_t txPin) {
    SerialT* s = static_cast<SerialT*>(port);
    s->end();
#if defined(ESP32)
    s->begin(baud, SERIAL_8N1, rxPin, txPin);
#else
    (void)rxPin;
    (void)txPin;
    s->begin(baud);
#endif
  }

  Stream& uart_;
  void* port_;
  void (*reopen_)(void*, uint32_t, int8_t, int8_t);
  int8_t pinM0_, pinM1_, pinAux_, pinReset_;
  int8_t rxPin_ = -1, txPin_ = -1;
  uint32_t uartBaud_ = 9600;
  E22Mode mode_ = E22Mode::Transmission;
  E22Config cfg_;
  bool cfgKnown_ = false;
};
