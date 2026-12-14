// The E22-400T30D as seen from space: link budget, LoRa airtime, and how
// likely one packet is to get through at a given margin.
//
// What is from the manual (docs/E22-T_UserManual_EN_v1.8.pdf): 30 dBm module,
// sensitivity -134 dBm at the 2.4 kbps air rate "@SF11", power steps 30 / 27 /
// 24 / 21 dBm, frequency 410.125 + channel MHz.
//
// What is an ASSUMPTION (Ebyte does not publish it, and firmware 7453-0-21
// gives no way to read it): the SF / bandwidth behind each air rate. The
// table below picks SF and 500 kHz bandwidth so the LoRa bit rate lands near
// the rate's name, keeping SF11 for 2.4k as the manual says. Sensitivity of
// the other rates is the 2.4k figure moved by the SX126x SNR limit of their
// SF. Airtime follows from the same guess. Measure airtime with the
// spectrum analyzer before trusting the absolute numbers; the comparisons
// between scenarios hold either way.

#pragma once

#include <cmath>
#include <cstring>

namespace radio {

struct AirRate {
  const char* name;
  int sf;
  double bwHz;
  double sensDbm;  // 30 dBm module
};

inline double snrLimitDb(int sf) { return -2.5 * (sf - 4); }  // SF5 -2.5 ... SF12 -20

inline AirRate airRate(const char* name) {
  struct Row { const char* n; int sf; };
  static const Row rows[] = {{"2.4k", 11}, {"4.8k", 10}, {"9.6k", 9},
                             {"19.2k", 8}, {"38.4k", 6}, {"62.5k", 5}};
  for (const Row& r : rows) {
    if (std::strcmp(r.n, name) == 0) {
      return {r.n, r.sf, 500e3, -134.0 + (snrLimitDb(r.sf) - snrLimitDb(11))};
    }
  }
  return {nullptr, 0, 0, 0};
}

// LoRa time on air, seconds (Semtech formula, explicit header, CRC on,
// coding rate 4/5, 8 preamble symbols; low data rate optimisation when a
// symbol is longer than 16 ms).
inline double airtimeS(const AirRate& r, int payloadBytes) {
  double tsym = std::pow(2.0, r.sf) / r.bwHz;
  int de = tsym > 0.016 ? 1 : 0;
  double pre = 8 + (r.sf <= 6 ? 6.25 : 4.25);
  double num = 8.0 * payloadBytes - 4.0 * r.sf + 28 + 16;
  double n = 8 + std::fmax(std::ceil(num / (4.0 * (r.sf - 2 * de))) * 5, 0.0);
  return (pre + n) * tsym;
}

inline double fsplDb(double distM, double freqHz) {
  return 20 * std::log10(distM) + 20 * std::log10(freqHz) - 147.55;
}

// Chance a packet arrives at this margin: log-normal fading / pointing /
// polarisation wobble of sigma dB around the mean, i.e. Phi(margin / sigma).
inline double packetOk(double marginDb, double sigmaDb) {
  if (sigmaDb <= 0) return marginDb >= 0 ? 1.0 : 0.0;
  return 0.5 * std::erfc(-marginDb / (sigmaDb * std::sqrt(2.0)));
}

// The RSSI byte the module puts after a packet: dBm = -(256 - byte), and 0
// means "no reading". Strong signals saturate near 0 dBm on the bench.
inline unsigned char rssiByte(double dbm) {
  int v = (int)std::lround(256 + dbm);
  if (v < 1) v = 1;
  if (v > 255) v = 255;
  return (unsigned char)v;
}

}  // namespace radio
