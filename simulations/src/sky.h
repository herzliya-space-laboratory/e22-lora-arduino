// The network in orbit: one ground station and N satellites, each running
// the real sat::Node and sat::Parser from examples/SatNode, the same code
// that goes on the 328PB. The sky around them comes from orbit.h and radio.h:
// who is above the horizon, how strong each packet arrives, how long it is on
// air, Doppler, half duplex, and packets that land on top of each other.
//
// Time runs in 1 ms steps (the firmware's millis()); the geometry is
// refreshed every second, which at 7.6 km/s moves a satellite 7.6 km, far
// below anything the link budget cares about.

#pragma once

#include <cstdint>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "Frame.h"
#include "Node.h"
#include "orbit.h"
#include "radio.h"

struct Scenario {
  std::string name = "custom";
  std::string about;
  // Constellation: `planes` planes, sats spread over them in order.
  int sats = 1;
  int planes = 1;
  double altKm = 500;
  double incDeg = -1;          // < 0: sun-synchronous for altKm
  double spacingDeg = 0;       // in-plane gap between neighbours; 0: even around the orbit
  double raanSpacingDeg = 15;  // gap between planes
  double hours = 24;
  // Radio
  std::string rate = "2.4k";
  double powerDbm = 21;
  double freqMHz = 433.125;    // channel 23, as in SatNode.ino
  double satGainDbi = 0;       // dipole / monopole, no pointing
  double gndGainDbi = 12;      // a small yagi that tracks
  double lossDb = 4;           // polarisation mismatch, cables, connectors
  double satNoiseRiseDb = 0;   // man-made UHF noise seen from orbit, on top of the module's floor
  double fadeSigmaDb = 2;
  double captureDb = 6;        // a packet survives an overlap if it is this much stronger
  double grazeKm = 100;        // sat-sat line of sight must clear the Earth by this much
  double minElDeg = 10;
  double gndLat = 32.166, gndLon = 34.844;  // Herzliya
  // Traffic
  double uplinkMin = 10;       // ground sends to the next satellite every this many minutes (0: off)
  bool uplinkInPass = false;   // ...but only while some satellite is in view (an operator watching passes)
  double downlinkMin = 10;     // every satellite sends to the ground every this many minutes (0: off)
  int msgLen = 20;
  // Node settings (defaults as in the firmware)
  int hops = 3, repeats = 2;
  double repeatS = 20;
  uint32_t seed = 1;
};

struct Link {
  bool geom = false;   // line of sight (and above min elevation for the ground)
  double distM = 0;
  double rxDbm = -999; // what the other end receives
  double dopplerHz = 0, dopplerRateHzS = 0;
  double elDeg = 0;    // ground links only
};

struct Contact {
  int a, b;
  double startS, endS;
  double minRangeKm = 1e9, maxElDeg = -90, maxDopplerHz = 0, maxDopplerRate = 0, maxMarginDb = -999;
  int heard[2] = {0, 0};  // frames that arrived a->b, b->a
};

struct MsgRec {
  int from, to;
  double sentS;
  double deliveredS = -1, ackedS = -1;
  int hopsUsed = -1;
  int copies = 0;          // transmissions of this message by anyone
  bool directAtSend = false;
  bool refused = false;    // store full, Node::send said no
};

struct MsgKey {
  std::string origin;
  uint16_t boot, seq;
  bool operator<(const MsgKey& o) const {
    if (origin != o.origin) return origin < o.origin;
    if (boot != o.boot) return boot < o.boot;
    return seq < o.seq;
  }
};

struct TrackPoint {
  double t, lat, lon;
};

class Sky {
 public:
  explicit Sky(const Scenario& sc);
  void run();

  // Results
  const Scenario& sc() const { return sc_; }
  const radio::AirRate& rate() const { return rate_; }
  int size() const { return (int)st_.size(); }
  const std::string& call(int i) const { return st_[i].call; }
  const orb::Orbit& orbit(int sat) const { return orbits_[sat]; }
  double incDeg() const { return inc_; }
  const std::vector<Contact>& contacts() const { return contacts_; }
  const std::map<MsgKey, MsgRec>& messages() const { return msgs_; }
  const std::vector<std::vector<TrackPoint>>& tracks() const { return tracks_; }
  double txSeconds(int i) const { return st_[i].txS; }
  int txFrames(int i) const { return st_[i].txFrames; }
  int beaconsAtGround(int i) const { return st_[0].beaconsFrom.count(i) ? st_[0].beaconsFrom.at(i) : 0; }
  uint64_t lostCollision = 0, lostHalfDuplex = 0, lostWeak = 0, delivered = 0;
  double maxRangeKm(bool ground) const;  // range where the mean margin hits 0

 private:
  struct Station {
    std::string call;
    sat::Node node;
    sat::Parser parser;
    std::vector<std::pair<uint32_t, uint8_t>> uart;  // byte, when it becomes readable
    size_t uartPos = 0;
    uint32_t lastRxByte = 0;
    uint32_t txEnd = 0;
    double txS = 0;
    int txFrames = 0;
    std::map<int, int> beaconsFrom;
    std::vector<std::pair<uint32_t, uint32_t>> onAir;  // our recent transmissions
  };
  // One packet on its way to one receiver: the start and end are when it
  // reaches that receiver (propagation delay included).
  struct Reception {
    int from, to;
    uint32_t start, end;
    double rxDbm;
    std::vector<uint8_t> bytes;
    bool done = false;
  };

  double sensAt(int i) const { return rate_.sensDbm + (i == 0 ? 0 : sc_.satNoiseRiseDb); }
  double gain(int i) const { return i == 0 ? sc_.gndGainDbi : sc_.satGainDbi; }
  void geometry(double t);
  void traffic();
  void step();
  void resolve(Reception& rc);
  void deliver(int r, const std::vector<uint8_t>& bytes, uint32_t t, double rxDbm);
  void transmit(int i, const sat::Frame& f);
  void handle(int i);
  void send(int from, int to);
  MsgKey keyOf(const sat::Frame& f) const;
  bool usable(int a, int b) const;

  Scenario sc_;
  radio::AirRate rate_;
  double inc_ = 0;
  std::vector<orb::Orbit> orbits_;
  orb::Site site_;
  std::vector<Station> st_;
  std::vector<std::vector<Link>> link_;
  std::vector<std::vector<int>> open_;  // index into contacts_ of the open window, or -1
  std::vector<Contact> contacts_;
  std::vector<Reception> rx_;
  std::map<MsgKey, MsgRec> msgs_;
  std::vector<std::vector<TrackPoint>> tracks_;
  std::mt19937 rng_;
  uint32_t now_ = 0;
  uint32_t nextUplink_ = 0;
  std::vector<uint32_t> nextDownlink_;
  int uplinkTarget_ = 0;
  int msgCounter_ = 0;
};
