#include "sky.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace sat;

static std::string str(const char call[kCallLen]) {
  char s[kCallLen + 1];
  callToString(call, s);
  return s;
}

Sky::Sky(const Scenario& sc) : sc_(sc), rate_(radio::airRate(sc.rate.c_str())), rng_(sc.seed) {
  double altM = sc_.altKm * 1000;
  inc_ = sc_.incDeg < 0 ? orb::sunSyncIncDeg(altM) : sc_.incDeg;
  site_ = {sc_.gndLat, sc_.gndLon, 0};

  // Satellites go into planes in turn; inside a plane they sit spacingDeg
  // apart (a "train" after a shared deployment) or evenly spread.
  int perPlane = (sc_.sats + sc_.planes - 1) / sc_.planes;
  for (int k = 0; k < sc_.sats; k++) {
    int p = k % sc_.planes, j = k / sc_.planes;
    double gap = sc_.spacingDeg > 0 ? sc_.spacingDeg : 360.0 / perPlane;
    orbits_.emplace_back(altM, inc_, p * sc_.raanSpacingDeg, 40.0 + j * gap + p * gap / 2);
  }

  int n = sc_.sats + 1;
  st_.resize(n);
  link_.assign(n, std::vector<Link>(n));
  open_.assign(n, std::vector<int>(n, -1));
  tracks_.resize(sc_.sats);
  nextDownlink_.resize(n);
  for (int i = 0; i < n; i++) {
    Station& s = st_[i];
    char name[8];
    if (i == 0) std::snprintf(name, sizeof name, "4X0GND");
    else std::snprintf(name, sizeof name, "4X0S%02d", i);
    s.call = name;
    char c[kCallLen];
    setCall(c, name);
    NodeConfig& cfg = s.node.config();
    cfg.beacon = i != 0;
    cfg.relay = i != 0;
    cfg.hops = (uint8_t)sc_.hops;
    cfg.repeats = (uint8_t)sc_.repeats;
    cfg.repeatIntervalMs = (uint32_t)(sc_.repeatS * 1000);
    s.node.begin(c, 1, (uint32_t)rng_() | 1, 0);
    s.parser.setExpectRssi(true);
    if (sc_.downlinkMin > 0 && i > 0) {
      nextDownlink_[i] = (uint32_t)(sc_.downlinkMin * 60000 * i / n);
    }
  }
  nextUplink_ = 5000;
}

double Sky::maxRangeKm(bool ground) const {
  double g = ground ? sc_.gndGainDbi + sc_.satGainDbi : 2 * sc_.satGainDbi;
  double sens = rate_.sensDbm + sc_.satNoiseRiseDb;  // the satellite end is the weak one
  double fspl = sc_.powerDbm + g - sc_.lossDb - sens;
  return std::pow(10.0, (fspl + 147.55 - 20 * std::log10(sc_.freqMHz * 1e6)) / 20) / 1000;
}

bool Sky::usable(int a, int b) const {
  const Link& l = link_[a][b];
  return l.geom && l.rxDbm >= sensAt(b) && link_[b][a].rxDbm >= sensAt(a);
}

void Sky::geometry(double t) {
  int n = size();
  std::vector<orb::State> s(n);
  s[0] = site_.at(t);
  for (int k = 0; k < sc_.sats; k++) s[k + 1] = orbits_[k].at(t);
  if (((uint32_t)t) % 30 == 0) {
    for (int k = 0; k < sc_.sats; k++) {
      TrackPoint p{t, 0, 0};
      orb::latLon(s[k + 1].r, t, p.lat, p.lon);
      tracks_[k].push_back(p);
    }
  }
  double f = sc_.freqMHz * 1e6;
  for (int a = 0; a < n; a++) {
    for (int b = a + 1; b < n; b++) {
      Link l;
      l.distM = orb::norm(s[b].r - s[a].r);
      if (a == 0) {
        l.elDeg = orb::elevationDeg(s[0].r, s[b].r);
        l.geom = l.elDeg >= sc_.minElDeg;
      } else {
        l.geom = orb::clears(s[a].r, s[b].r, sc_.grazeKm * 1000);
      }
      l.rxDbm = sc_.powerDbm + gain(a) + gain(b) - sc_.lossDb - radio::fsplDb(l.distM, f);
      l.dopplerHz = -f * orb::rangeRate(s[a], s[b]) / orb::kC;
      Link& old = link_[a][b];
      l.dopplerRateHzS = old.geom && l.geom ? l.dopplerHz - old.dopplerHz : 0;
      link_[a][b] = link_[b][a] = l;

      // Contact windows: open while the link closes both ways.
      bool up = usable(a, b);
      int& w = open_[a][b];
      if (up && w < 0) {
        contacts_.push_back({a, b, t, t});
        w = (int)contacts_.size() - 1;
      }
      if (w >= 0) {
        Contact& c = contacts_[w];
        c.endS = t;
        c.minRangeKm = std::min(c.minRangeKm, l.distM / 1000);
        c.maxElDeg = std::max(c.maxElDeg, l.elDeg);
        c.maxDopplerHz = std::max(c.maxDopplerHz, std::fabs(l.dopplerHz));
        c.maxDopplerRate = std::max(c.maxDopplerRate, std::fabs(l.dopplerRateHzS));
        c.maxMarginDb = std::max(c.maxMarginDb, l.rxDbm - std::max(sensAt(a), sensAt(b)));
        if (!up) w = -1;
      }
    }
  }
}

void Sky::send(int from, int to) {
  Station& s = st_[from];
  char d[kCallLen];
  setCall(d, st_[to].call.c_str());
  char text[kMaxPayload + 1];
  int len = std::min<int>(sc_.msgLen, (int)kMaxPayload);
  std::memset(text, '.', sizeof text);
  int n = std::snprintf(text, sizeof text, "%s #%d ", from == 0 ? "CMD" : "TLM", ++msgCounter_);
  if (n >= 0 && n < (int)sizeof text) text[n] = '.';
  uint16_t seq = 0;
  bool ok = s.node.send(d, (const uint8_t*)text, (uint8_t)len, now_, &seq);
  MsgRec m{from, to, now_ / 1000.0};
  m.directAtSend = usable(from, to);
  m.refused = !ok;
  MsgKey k{s.call, s.node.boot(), ok ? seq : (uint16_t)(60000 + msgCounter_)};
  msgs_[k] = m;
}

void Sky::traffic() {
  if (sc_.uplinkMin > 0 && sc_.sats > 0 && now_ >= nextUplink_) {
    bool inPass = false;
    for (int k = 1; k < size(); k++) inPass = inPass || usable(0, k);
    if (inPass || !sc_.uplinkInPass) {
      send(0, 1 + uplinkTarget_);
      uplinkTarget_ = (uplinkTarget_ + 1) % sc_.sats;
    }
    nextUplink_ += (uint32_t)(sc_.uplinkMin * 60000);
  }
  if (sc_.downlinkMin > 0) {
    for (int i = 1; i < size(); i++) {
      if (now_ >= nextDownlink_[i] && now_ > 0) {
        send(i, 0);
        nextDownlink_[i] += (uint32_t)(sc_.downlinkMin * 60000);
      }
    }
  }
}

void Sky::run() {
  uint32_t end = (uint32_t)(sc_.hours * 3600000.0);
  for (now_ = 0; now_ < end; now_++) {
    if (now_ % 1000 == 0) geometry(now_ / 1000.0);
    traffic();
    step();
  }
  for (auto& row : open_)
    for (int& w : row) w = -1;
}

MsgKey Sky::keyOf(const Frame& f) const {
  if (f.type == FrameType::Ack && f.len >= 4) {
    uint16_t boot = (uint16_t)(f.payload[0] | f.payload[1] << 8);
    uint16_t seq = (uint16_t)(f.payload[2] | f.payload[3] << 8);
    return {str(f.dest), boot, seq};
  }
  return {str(f.origin), f.boot, f.seq};
}

void Sky::step() {
  // Packets that finished arriving: decide whether each one made it.
  for (Reception& rc : rx_) {
    if (!rc.done && rc.end <= now_) resolve(rc);
  }
  rx_.erase(std::remove_if(rx_.begin(), rx_.end(),
                           [&](const Reception& r) { return r.done && r.end + 3000 < now_; }),
            rx_.end());

  for (int i = 0; i < size(); i++) {
    Station& s = st_[i];
    // Same order as loop() in SatNode.ino.
    while (s.uartPos < s.uart.size() && s.uart[s.uartPos].first <= now_) {
      s.lastRxByte = now_;
      if (s.parser.feed(s.uart[s.uartPos].second, now_)) handle(i);
      s.uartPos++;
    }
    if (s.uartPos == s.uart.size()) {
      s.uart.clear();
      s.uartPos = 0;
    }
    if (s.parser.expire(now_)) handle(i);
    if (now_ < s.txEnd) continue;
    bool quiet = !s.parser.busy() && now_ - s.lastRxByte >= 30 && s.uartPos == s.uart.size();
    Frame f;
    if (quiet && s.node.poll(now_, f)) transmit(i, f);
  }
}

void Sky::resolve(Reception& rc) {
  rc.done = true;
  // Half duplex: the receiver was talking itself at some point of the packet.
  for (auto& t : st_[rc.to].onAir) {
    if (t.second >= rc.start && t.first <= rc.end) {
      lostHalfDuplex++;
      return;
    }
  }
  // Another packet at the same receiver, overlapping, not much weaker.
  for (const Reception& o : rx_) {
    if (&o == &rc || o.to != rc.to || o.end < rc.start || o.start > rc.end) continue;
    if (o.rxDbm > rc.rxDbm - sc_.captureDb) {
      lostCollision++;
      return;
    }
  }
  double margin = rc.rxDbm - sensAt(rc.to);
  std::uniform_real_distribution<double> u(0, 1);
  if (u(rng_) >= radio::packetOk(margin, sc_.fadeSigmaDb)) {
    lostWeak++;
    return;
  }
  delivered++;
  int a = std::min(rc.from, rc.to), b = std::max(rc.from, rc.to);
  if (open_[a][b] >= 0) contacts_[open_[a][b]].heard[rc.from == a ? 0 : 1]++;
  deliver(rc.to, rc.bytes, rc.end, rc.rxDbm);
}

// The module's output at 9600 baud: about a byte per ms, then the RSSI byte.
void Sky::deliver(int r, const std::vector<uint8_t>& bytes, uint32_t t, double rxDbm) {
  Station& s = st_[r];
  uint32_t start = t;
  if (!s.uart.empty()) start = std::max(start, s.uart.back().first + 1);
  for (size_t k = 0; k < bytes.size(); k++) s.uart.push_back({start + (uint32_t)k, bytes[k]});
  s.uart.push_back({start + (uint32_t)bytes.size(), radio::rssiByte(rxDbm)});
}

void Sky::transmit(int i, const Frame& f) {
  Station& s = st_[i];
  uint8_t buf[kMaxFrameLen];
  size_t n = encode(f, buf, sizeof buf);
  // Into the module over the UART at 9600 (~1 ms a byte), then on air.
  uint32_t start = now_ + (uint32_t)n;
  uint32_t air = (uint32_t)std::ceil(radio::airtimeS(rate_, (int)n) * 1000);
  uint32_t end = start + air;
  s.txEnd = end;
  s.txS += air / 1000.0;
  s.txFrames++;
  s.onAir.push_back({start, end});
  while (!s.onAir.empty() && s.onAir.front().second + 5000 < now_) s.onAir.erase(s.onAir.begin());

  if (f.type != FrameType::Beacon) {
    auto it = msgs_.find(keyOf(f));
    if (it != msgs_.end() && f.type == FrameType::Message) it->second.copies++;
  }
  std::vector<uint8_t> bytes(buf, buf + n);
  for (int r = 0; r < size(); r++) {
    if (r == i) continue;
    const Link& l = link_[i][r];
    if (!l.geom) continue;
    if (l.rxDbm < sensAt(r) - 20) continue;  // far below the floor, can't even interfere
    uint32_t delay = (uint32_t)std::lround(l.distM / orb::kC * 1000);
    rx_.push_back({i, r, start + delay, end + delay, l.rxDbm, bytes});
  }
}

void Sky::handle(int i) {
  Station& s = st_[i];
  const Frame& f = s.parser.frame();
  int8_t rssi = s.parser.rssiByte() == 0 ? 0 : (int8_t)-(256 - (int)s.parser.rssiByte());
  Rx rx = s.node.onReceive(f, rssi, now_);
  if (rx == Rx::Beacon) {
    for (int k = 0; k < size(); k++)
      if (st_[k].call == str(f.origin)) s.beaconsFrom[k]++;
  }
  if (rx == Rx::ForUs) {
    auto it = msgs_.find(keyOf(f));
    if (it != msgs_.end() && it->second.deliveredS < 0) {
      it->second.deliveredS = now_ / 1000.0;
      it->second.hopsUsed = sc_.hops - f.hops;
    }
  }
  if (rx == Rx::AckForUs) {
    auto it = msgs_.find({s.call, s.node.boot(), s.node.ackedSeq()});
    if (it != msgs_.end() && it->second.ackedS < 0) it->second.ackedS = now_ / 1000.0;
  }
}
