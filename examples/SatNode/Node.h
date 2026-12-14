// The brains of one station, satellite or ground: beaconing, sending,
// passing other stations' messages along, and ACKing. Again no Arduino
// calls. The sketch tells us the time and shovels the bytes; the host tests
// in extras/test spin up a whole fleet of Nodes in a simulated sky.
//
// How relaying works (flooding, with a hop limit to keep it sane):
//   - The first time a station hears a frame with hops > 0, it passes it on
//     with hops - 1. It waits a random moment first, so neighbours who heard
//     the same frame don't all talk over each other. Then it hangs on to the
//     copy and sends it `repeats` more times, `repeatIntervalMs` apart, for
//     anyone who drifts into range later.
//   - It remembers the names (origin, boot, seq) of the last kSeenSize
//     messages and shrugs them off when they come around again. Same for its
//     own messages bouncing back.
//   - If a copy turns up with more hops left while ours is still waiting to
//     be repeated, our repeats get the bigger number minus one.
//   - The hop limit kills every message eventually, even if a station's
//     memory fails it: everyone passes a message on with fewer hops than
//     they got it with, so the chain of stations carrying it is at most
//     hops + 1 long, and each of them sends it at most 1 + repeats times.
//   - A message to one station gets an ACK back, which floods home the same
//     way. Every station that hears that ACK stops repeating the message.

#pragma once

#include "Frame.h"

namespace sat {

struct NodeConfig {
  bool beacon = true;
  uint32_t beaconIntervalMs = 30000;
  uint8_t beaconHops = 0;            // 0: beacons stay local, nobody relays them
  bool relay = true;
  uint8_t hops = 3;                  // hops left on the messages and ACKs we write
  uint8_t repeats = 2;               // extra copies after the first one
  uint32_t repeatIntervalMs = 20000;
  uint16_t backoffMinMs = 50;        // random wait before a relay or an ACK
  uint16_t backoffMaxMs = 600;
  uint16_t minGapMs = 300;           // breathing room between two of our transmissions
  bool israeliOnly = true;           // origin and sender must both be 4X / 4Z
};

// What onReceive() decided to do with a frame.
enum class Rx : uint8_t {
  Invalid,       // bad callsign or too many hops
  NotIsraeli,    // origin or sender isn't 4X / 4Z, and israeliOnly is on
  Own,           // our own message, echoed back to us by someone
  Duplicate,     // heard it before
  Beacon,        // somebody else's beacon
  ForUs,         // a message to us (ACK queued) or to ALL
  ForOthers,     // a message for someone else
  AckForUs,      // one of our messages made it, see ackedSeq()
  AckForOthers,
};

// Beacon payload: 18 bytes, little endian.
struct BeaconInfo {
  uint32_t number;   // beacons sent since boot
  uint32_t uptimeS;
  uint16_t boot;
  uint16_t txCount;  // frames sent since boot, any type
  uint16_t rxCount;  // frames received since boot, any type
  uint16_t relayed;  // copies queued for relay since boot
  uint8_t stored;    // messages sitting in the store
  int8_t lastRssi;   // dBm of the last frame we heard, 0 = none yet
};
constexpr uint8_t kBeaconLen = 18;
bool decodeBeacon(const Frame& f, BeaconInfo& out);

class Node {
 public:
  static constexpr uint8_t kSeenSize = 32;
  static constexpr uint8_t kStoreSize = 4;

  NodeConfig& config() { return cfg_; }
  void begin(const char call[kCallLen], uint16_t boot, uint32_t seed, uint32_t nowMs);
  void setCall(const char call[kCallLen]);
  const char* call() const { return call_; }

  // Hand us a frame fresh from the parser. rssiDbm 0 = no reading.
  Rx onReceive(const Frame& f, int8_t rssiDbm, uint32_t nowMs);
  bool queued() const { return queued_; }    // did that last onReceive() queue a relay?
  uint16_t ackedSeq() const { return ackedSeq_; }  // valid right after Rx::AckForUs

  // Queues a message; it goes out on the next poll(). dest is a station or
  // kBroadcast. seqOut, if you want it, gets the message's sequence number.
  bool send(const char dest[kCallLen], const uint8_t* data, uint8_t len, uint32_t nowMs,
            uint16_t* seqOut = nullptr);

  // Returns true and fills out when something should go on air right now.
  // It's the caller's job to check first that the channel is free (no bytes
  // arriving); we can't see the radio from in here.
  bool poll(uint32_t nowMs, Frame& out);

  uint8_t stored() const;
  uint16_t boot() const { return boot_; }
  uint16_t txCount() const { return txCount_; }
  uint16_t rxCount() const { return rxCount_; }
  uint16_t relayed() const { return relayed_; }
  uint16_t duplicates() const { return duplicates_; }
  void forgetSeen();  // tests only: simulate a seen list that has overflowed

 private:
  struct Slot {
    Frame frame;
    uint32_t dueMs;
    uint8_t left;  // transmissions still to go; 0 means the slot is free
  };

  static uint32_t messageId(const char origin[kCallLen], uint16_t boot, uint16_t seq);
  bool seen(uint32_t id) const;
  void remember(uint32_t id);
  void queue(const Frame& f, uint32_t dueMs);
  void cancel(const char origin[kCallLen], uint16_t boot, uint16_t seq);
  void upgrade(const Frame& f);
  void makeFrame(Frame& f, FrameType type, const char dest[kCallLen], uint8_t hops);
  uint32_t random(uint32_t range);
  uint32_t backoff();

  NodeConfig cfg_;
  char call_[kCallLen];
  uint16_t boot_ = 0;
  uint16_t seq_ = 0;
  uint32_t rng_ = 1;
  uint32_t startMs_ = 0;
  uint32_t lastTxMs_ = 0;
  bool sentAny_ = false;
  uint32_t nextBeaconMs_ = 0;
  uint32_t beaconNumber_ = 0;
  uint16_t txCount_ = 0, rxCount_ = 0, relayed_ = 0, duplicates_ = 0;
  int8_t lastRssi_ = 0;
  bool queued_ = false;
  uint16_t ackedSeq_ = 0;
  uint32_t seen_[kSeenSize] = {};
  uint8_t seenNext_ = 0;
  Slot store_[kStoreSize] = {};
};

}  // namespace sat
