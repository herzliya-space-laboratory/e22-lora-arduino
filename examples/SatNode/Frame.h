// How satellites talk to each other: the frame format, and a parser that
// fishes frames out of the byte soup the module hands us. No Arduino calls
// in here on purpose, so the host tests in extras/test compile this exact
// file on a laptop.
//
// One frame is one radio packet, 77 bytes at most. The module's packet size
// is 240, so a frame never gets split in two on air:
//
//   offset  size  field
//   0       2     sync, A5 5A
//   2       1     version (high 4 bits, = 1) and type (low 4 bits)
//   3       1     hops left. A station that relays the frame subtracts 1;
//                 at 0 nobody relays it.
//   4       6     origin: callsign of the station that wrote the message
//   10      6     sender: callsign of the station that transmitted this copy
//   16      6     destination callsign, or ALL
//   22      2     origin's boot count, little endian
//   24      2     origin's sequence number, little endian
//   26      1     payload length, 0..48
//   27      n     payload
//   27+n    2     CRC-16/CCITT-FALSE over bytes 2..26+n, little endian
//
// Callsigns are upper-case ASCII, padded with spaces to 6 bytes. Every frame
// says who put it on air (sender); that one is a requirement, not a choice.
//
// (origin, boot, seq) is a message's name. Every copy, relayed or repeated,
// carries the same three values, which is how stations recognise a message
// they've already seen. The boot count lives in EEPROM, so a station that
// gets power-cycled and starts seq from 0 again still comes up with fresh
// names instead of looking like a rerun.

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace sat {

constexpr uint8_t kSync0 = 0xA5;
constexpr uint8_t kSync1 = 0x5A;
constexpr uint8_t kVersion = 1;
constexpr size_t kCallLen = 6;
constexpr size_t kMaxPayload = 48;  // a placeholder until Maayan tells us the real max
constexpr size_t kHeaderLen = 27;
constexpr size_t kCrcLen = 2;
constexpr size_t kMaxFrameLen = kHeaderLen + kMaxPayload + kCrcLen;
constexpr uint8_t kMaxHops = 7;     // anything claiming more is lying, and gets dropped

enum class FrameType : uint8_t {
  Beacon = 1,   // "I'm alive, here's how I'm doing" (payload in Node.h)
  Message = 2,  // text from a station, to one station or to ALL
  Ack = 3,      // "got it": payload is the boot and seq of the message
};

struct Frame {
  FrameType type;
  uint8_t hops;
  char origin[kCallLen];
  char sender[kCallLen];
  char dest[kCallLen];
  uint16_t boot;
  uint16_t seq;
  uint8_t len;
  uint8_t payload[kMaxPayload];
};

uint16_t crc16(const uint8_t* data, size_t len);

// Writes the frame into out. Returns how many bytes that took, or 0 if out
// is too small or the payload too long.
size_t encode(const Frame& f, uint8_t* out, size_t outLen);
// in must hold exactly one frame, no more, no less. Checks sync, version,
// type, length and CRC, and only then believes it.
bool decode(const uint8_t* in, size_t len, Frame& f);

// Callsigns. "text" means a normal C string; the 6-byte form is space-padded.
extern const char kBroadcast[kCallLen];  // "ALL"
bool setCall(char out[kCallLen], const char* text);  // false unless 1..6 letters/digits
void callToString(const char call[kCallLen], char out[kCallLen + 1]);
bool callEquals(const char a[kCallLen], const char b[kCallLen]);
bool isBroadcast(const char call[kCallLen]);
bool isStation(const char call[kCallLen]);  // 3..6 letters and digits, with at least one digit
bool isIsraeli(const char call[kCallLen]);  // starts with 4X or 4Z

// Digs frames out of the bytes coming from the module. Two things make this
// harder than it sounds: the module doesn't keep packet boundaries on the
// serial side, and with the RSSI byte on it sneaks one extra byte in after
// every packet. So the parser hunts for the sync bytes, collects one frame,
// checks the CRC, and then grabs the RSSI byte.
class Parser {
 public:
  void setExpectRssi(bool on) { expectRssi_ = on; }

  // Returns true when a frame is complete. Grab it with frame() and
  // rssiByte() before you feed the next byte, or it's gone.
  bool feed(uint8_t b, uint32_t nowMs);
  // Call this from the main loop. After kGapMs of silence it gives up on a
  // half-finished frame, and it stops waiting for an RSSI byte that's never
  // coming and hands the good frame over anyway (returns true).
  bool expire(uint32_t nowMs);
  void reset();

  bool busy() const { return state_ != State::Sync0; }  // somewhere in the middle of a frame
  const Frame& frame() const { return frame_; }
  uint8_t rssiByte() const { return rssi_; }  // 0 = no reading
  uint16_t dropped() const { return dropped_; }  // bad CRC, bad header, or cut short

  static constexpr uint32_t kGapMs = 100;

 private:
  enum class State : uint8_t { Sync0, Sync1, Body, Rssi };
  bool check();
  void resync();

  uint8_t buf_[kMaxFrameLen];
  uint8_t n_ = 0;
  State state_ = State::Sync0;
  bool expectRssi_ = false;
  uint8_t rssi_ = 0;
  uint16_t dropped_ = 0;
  uint32_t lastMs_ = 0;
  Frame frame_;
};

}  // namespace sat
