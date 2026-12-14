// Sanity checks for orbit.h and radio.h against numbers known from outside
// this code (textbook orbits, the Semtech LoRa calculator). Run: bin/check

#include <cmath>
#include <cstdio>

#include "orbit.h"
#include "radio.h"

static int fails = 0, checks = 0;

static void near(const char* what, double got, double want, double tol) {
  checks++;
  bool ok = std::fabs(got - want) <= tol;
  if (!ok) fails++;
  std::printf("%s %-50s got %12.4f want %12.4f +- %g\n", ok ? "ok  " : "FAIL", what, got, want, tol);
}

int main() {
  using namespace orb;
  double h = 500e3;
  Orbit o(h, sunSyncIncDeg(h), 0, 0);
  near("500 km node-to-node period, s (two-body 5677; J2 adds ~7 s near polar)", o.periodS(), 5684, 3);
  near("500 km sun-synchronous inclination, deg", sunSyncIncDeg(h), 97.40, 0.05);
  near("SSO node drift, deg/day", o.raanDotDegPerDay(), 0.9856, 0.001);
  near("ISS-like 51.6 deg node drift at 420 km, deg/day", Orbit(420e3, 51.6, 0, 0).raanDotDegPerDay(), -5.0, 0.1);
  near("orbit speed at 500 km, m/s (two-body 7612.6, within 0.2%)", norm(o.at(123).v), 7612.6, 15);
  near("radius stays constant, m", norm(o.at(4000).r), kRe + h, 1e-3);

  // Geometry
  Site s{0, 0, 0};
  State g = s.at(0);
  Vec3 above = (kRe + h) / kRe * g.r;
  near("elevation straight up, deg", elevationDeg(g.r, above), 90, 1e-9);
  near("horizon range at 500 km (0 deg), km", std::sqrt((kRe + h) * (kRe + h) - kRe * kRe) / 1000, 2573.8, 1);
  Orbit a(h, 97.4, 0, 0), b3(h, 97.4, 0, 3), b120(h, 97.4, 0, 120), b40(h, 97.4, 0, 40);
  checks += 3;
  bool c3 = clears(a.at(0).r, b3.at(0).r, 100e3), c120 = clears(a.at(0).r, b120.at(0).r, 100e3);
  // 40 deg apart at 500 km: the chord dips to (Re+h)cos(20 deg) = 6463 km from the centre, 85 km up.
  bool c40 = clears(a.at(0).r, b40.at(0).r, 100e3);
  if (!c3) fails++;
  if (c120) fails++;
  if (c40) fails++;
  std::printf("%s 3 deg apart in plane: line of sight\n", c3 ? "ok  " : "FAIL");
  std::printf("%s 120 deg apart: blocked by the Earth\n", !c120 ? "ok  " : "FAIL");
  std::printf("%s 40 deg apart: chord grazes 85 km, blocked at a 100 km limit\n", !c40 ? "ok  " : "FAIL");
  near("in-plane neighbours, no relative motion: Doppler Hz", -433e6 * rangeRate(a.at(50), b3.at(50)) / kC, 0, 1e-3);

  // Radio
  near("FSPL 1000 km at 433.125 MHz, dB", radio::fsplDb(1e6, 433.125e6), 145.18, 0.02);
  radio::AirRate sf7{"t", 7, 125e3, 0}, sf12{"t", 12, 125e3, 0};
  near("airtime SF7/125k 10 B (Semtech calc 41.22 ms)", radio::airtimeS(sf7, 10) * 1000, 41.22, 0.05);
  near("airtime SF12/125k 10 B LDRO (Semtech calc 991.23 ms)", radio::airtimeS(sf12, 10) * 1000, 991.23, 0.1);
  near("2.4k sensitivity from the manual, dBm", radio::airRate("2.4k").sensDbm, -134, 0);
  near("packet odds at 0 dB margin", radio::packetOk(0, 2), 0.5, 1e-9);
  near("RSSI byte for -60 dBm (manual: 0xC4)", radio::rssiByte(-60), 0xC4, 0);

  std::printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
