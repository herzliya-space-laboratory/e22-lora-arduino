// satsim: the SatNode network in orbit. See simulations/README.md.

#include <sys/stat.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "sky.h"
#include "svg.h"

static std::vector<Scenario> presets() {
  std::vector<Scenario> v;
  Scenario s;
  s.name = "single";
  s.about = "one satellite and the ground station: passes, uplink and downlink";
  v.push_back(s);

  s = Scenario();
  s.name = "train";
  s.about = "3 satellites in one orbit, 3 deg (about 360 km) apart, as right after a shared deployment";
  s.sats = 3;
  s.spacingDeg = 3;
  v.push_back(s);

  s = Scenario();
  s.name = "drifted";
  s.about = "the same 3 satellites months later, 25 deg (about 3000 km) apart";
  s.sats = 3;
  s.spacingDeg = 25;
  v.push_back(s);

  s = Scenario();
  s.name = "spread";
  s.about = "3 satellites evenly around one orbit (120 deg): never see each other";
  s.sats = 3;
  v.push_back(s);

  s = Scenario();
  s.name = "planes";
  s.about = "4 satellites in 2 planes 15 deg of RAAN apart, 10 deg apart inside each plane";
  s.sats = 4;
  s.planes = 2;
  s.spacingDeg = 10;
  v.push_back(s);

  s = v.back();
  s.name = "ops";
  s.about = "the planes constellation, ground sends once a minute but only while a satellite is in view";
  s.uplinkMin = 1;
  s.uplinkInPass = true;
  v.push_back(s);
  return v;
}

static void usage() {
  std::printf(
      "usage: satsim [preset|all|list] [--option value ...]\n"
      "presets: single (default), train, drifted, spread, planes, ops; all runs every preset\n"
      "        budget prints the link budget for every air rate and power, no simulation\n"
      "options (defaults in brackets):\n"
      "  --sats N [1]  --planes N [1]  --alt-km X [500]  --inc-deg X [sun-synchronous]\n"
      "  --spacing-deg X [even]  --raan-spacing-deg X [15]  --hours X [24]\n"
      "  --power-dbm 21|24|27|30 [21]  --rate 2.4k|4.8k|9.6k|19.2k|38.4k|62.5k [2.4k]\n"
      "  --freq-mhz X [433.125]  --sat-gain-dbi X [0]  --gnd-gain-dbi X [12]  --loss-db X [4]\n"
      "  --sat-noise-rise-db X [0]  --fade-sigma-db X [2]  --capture-db X [6]  --min-el-deg X [10]\n"
      "  --gnd-lat X --gnd-lon X [Herzliya]  --uplink-min X [10]  --uplink-in-pass 0|1 [0]\n"
      "  --downlink-min X [10]\n"
      "  --msg-len N [20]  --hops N [3]  --repeats N [2]  --repeat-s X [20]  --seed N [1]\n"
      "  --out DIR [simulations/out/<preset>]\n");
}

static bool apply(Scenario& s, const char* k, const char* v) {
  double x = std::atof(v);
  std::string key = k;
  if (key == "--sats") s.sats = (int)x;
  else if (key == "--planes") s.planes = (int)x;
  else if (key == "--alt-km") s.altKm = x;
  else if (key == "--inc-deg") s.incDeg = x;
  else if (key == "--spacing-deg") s.spacingDeg = x;
  else if (key == "--raan-spacing-deg") s.raanSpacingDeg = x;
  else if (key == "--hours") s.hours = x;
  else if (key == "--power-dbm") s.powerDbm = x;
  else if (key == "--rate") s.rate = v;
  else if (key == "--freq-mhz") s.freqMHz = x;
  else if (key == "--sat-gain-dbi") s.satGainDbi = x;
  else if (key == "--gnd-gain-dbi") s.gndGainDbi = x;
  else if (key == "--loss-db") s.lossDb = x;
  else if (key == "--sat-noise-rise-db") s.satNoiseRiseDb = x;
  else if (key == "--fade-sigma-db") s.fadeSigmaDb = x;
  else if (key == "--capture-db") s.captureDb = x;
  else if (key == "--min-el-deg") s.minElDeg = x;
  else if (key == "--gnd-lat") s.gndLat = x;
  else if (key == "--gnd-lon") s.gndLon = x;
  else if (key == "--uplink-min") s.uplinkMin = x;
  else if (key == "--uplink-in-pass") s.uplinkInPass = x != 0;
  else if (key == "--downlink-min") s.downlinkMin = x;
  else if (key == "--msg-len") s.msgLen = (int)x;
  else if (key == "--hops") s.hops = (int)x;
  else if (key == "--repeats") s.repeats = (int)x;
  else if (key == "--repeat-s") s.repeatS = x;
  else if (key == "--seed") s.seed = (uint32_t)x;
  else return false;
  return true;
}

static bool valid(const Scenario& s, std::string& why) {
  if (!radio::airRate(s.rate.c_str()).name) why = "unknown --rate " + s.rate;
  else if (s.sats < 1 || s.sats > 20) why = "--sats must be 1..20";
  else if (s.planes < 1 || s.planes > s.sats) why = "--planes must be 1..sats";
  else if (s.hours <= 0 || s.hours > 24 * 40) why = "--hours must be 0..960 (millis() wraps at 49 days)";
  else if (s.altKm < 150 || s.altKm > 2000) why = "--alt-km must be 150..2000 (LEO)";
  else if (s.msgLen < 1 || s.msgLen > (int)sat::kMaxPayload) why = "--msg-len must be 1..48";
  else if (s.hops < 0 || s.hops > sat::kMaxHops) why = "--hops must be 0..7";
  else return true;
  return false;
}

struct Stats {
  int sent = 0, refused = 0, delivered = 0, acked = 0;
  int directSent = 0, directDelivered = 0, relayedDelivered = 0;
  std::vector<double> latency;
  int copies = 0;
};

static double median(std::vector<double> v) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

static Stats stats(const Sky& sky, bool uplink) {
  Stats st;
  for (const auto& kv : sky.messages()) {
    const MsgRec& m = kv.second;
    if ((m.from == 0) != uplink) continue;
    st.sent++;
    if (m.refused) {
      st.refused++;
      continue;
    }
    st.copies += m.copies;
    if (m.directAtSend) st.directSent++;
    if (m.deliveredS >= 0) {
      st.delivered++;
      st.latency.push_back(m.deliveredS - m.sentS);
      if (m.directAtSend) st.directDelivered++;
      if (m.hopsUsed > 0) st.relayedDelivered++;
    }
    if (m.ackedS >= 0) st.acked++;
  }
  return st;
}

static std::string pct(int a, int b) {
  char s[32];
  if (b == 0) return "-";
  std::snprintf(s, sizeof s, "%d/%d (%.0f%%)", a, b, 100.0 * a / b);
  return s;
}

static void report(const Sky& sky, FILE* out) {
  const Scenario& sc = sky.sc();
  const radio::AirRate& r = sky.rate();
  std::fprintf(out, "== %s: %s\n", sc.name.c_str(), sc.about.c_str());
  std::fprintf(out, "Orbit: %d sat(s), %d plane(s), %.0f km, inclination %.2f deg, period %.1f min, "
                    "node drift %.2f deg/day\n",
               sc.sats, sc.planes, sc.altKm, sky.incDeg(), sky.orbit(0).periodS() / 60,
               sky.orbit(0).raanDotDegPerDay());
  std::fprintf(out, "Radio: %.0f dBm, %.3f MHz, air rate %s (assumed SF%d / %.0f kHz), sens %.1f dBm, "
                    "77-byte frame %.0f ms on air\n",
               sc.powerDbm, sc.freqMHz, r.name, r.sf, r.bwHz / 1000, r.sensDbm,
               radio::airtimeS(r, (int)sat::kMaxFrameLen) * 1000);
  std::fprintf(out, "Antennas: sat %.0f dBi, ground %.0f dBi, losses %.0f dB, sat noise rise %.0f dB, "
                    "fading sigma %.0f dB\n",
               sc.satGainDbi, sc.gndGainDbi, sc.lossDb, sc.satNoiseRiseDb, sc.fadeSigmaDb);
  std::fprintf(out, "Link closes (mean margin >= 0) up to: ground-sat %.0f km, sat-sat %.0f km\n",
               sky.maxRangeKm(true), sky.maxRangeKm(false));
  std::fprintf(out, "Ground station %s at %.3f, %.3f, min elevation %.0f deg. Simulated %.1f h.\n\n",
               sky.call(0).c_str(), sc.gndLat, sc.gndLon, sc.minElDeg, sc.hours);

  std::fprintf(out, "Contacts (link closes both ways)\n");
  std::fprintf(out, "  %-15s %7s %9s %9s %9s %10s %11s %8s\n", "pair", "windows", "total min",
               "longest", "min km", "max |dopp|", "max dopp/s", "frames");
  for (int a = 0; a < sky.size(); a++) {
    for (int b = a + 1; b < sky.size(); b++) {
      int n = 0, frames = 0;
      double total = 0, longest = 0, minKm = 1e9, dop = 0, rate = 0;
      for (const Contact& c : sky.contacts()) {
        if (c.a != a || c.b != b) continue;
        n++;
        double d = c.endS - c.startS;
        total += d;
        longest = std::max(longest, d);
        minKm = std::min(minKm, c.minRangeKm);
        dop = std::max(dop, c.maxDopplerHz);
        rate = std::max(rate, c.maxDopplerRate);
        frames += c.heard[0] + c.heard[1];
      }
      std::string pair = sky.call(a) + "-" + sky.call(b);
      if (n == 0) {
        std::fprintf(out, "  %-15s %7s\n", pair.c_str(), "never");
        continue;
      }
      bool always = n == 1 && total >= sc.hours * 3600 - 2;
      std::fprintf(out, "  %-15s %7s %9.1f %7.1f m %9.0f %7.1f kHz %7.0f Hz %8d\n", pair.c_str(),
                   always ? "always" : std::to_string(n).c_str(), total / 60, longest / 60, minKm,
                   dop / 1000, rate, frames);
    }
  }

  for (int up = 1; up >= 0; up--) {
    Stats st = stats(sky, up);
    if (st.sent == 0) continue;
    std::fprintf(out, "\n%s (%s)\n", up ? "Uplink" : "Downlink",
                 up ? "ground -> one satellite, round robin" : "each satellite -> ground");
    std::fprintf(out, "  delivered              %s\n", pct(st.delivered, st.sent).c_str());
    std::fprintf(out, "  ACK back at sender     %s\n", pct(st.acked, st.sent).c_str());
    std::fprintf(out, "  refused (store full)   %d\n", st.refused);
    std::fprintf(out, "  direct link at send    %s of those delivered\n",
                 pct(st.directDelivered, st.directSent).c_str());
    std::fprintf(out, "  arrived via relay      %d\n", st.relayedDelivered);
    if (!st.latency.empty()) {
      std::fprintf(out, "  latency median / max   %.1f s / %.1f s\n", median(st.latency),
                   *std::max_element(st.latency.begin(), st.latency.end()));
    }
    std::fprintf(out, "  copies on air / msg    %.1f\n",
                 st.sent > st.refused ? (double)st.copies / (st.sent - st.refused) : 0.0);
  }

  std::fprintf(out, "\nStations\n  %-8s %9s %9s %12s %14s\n", "call", "frames", "on air", "duty",
               "beacons@gnd");
  for (int i = 0; i < sky.size(); i++) {
    std::fprintf(out, "  %-8s %9d %7.0f s %10.2f %% %14s\n", sky.call(i).c_str(), sky.txFrames(i),
                 sky.txSeconds(i), 100 * sky.txSeconds(i) / (sc.hours * 3600),
                 i == 0 ? "-" : std::to_string(sky.beaconsAtGround(i)).c_str());
  }
  std::fprintf(out, "\nPackets: %llu received, lost %llu to collisions, %llu to half duplex, %llu "
                    "to weak signal\n\n",
               (unsigned long long)sky.delivered, (unsigned long long)sky.lostCollision,
               (unsigned long long)sky.lostHalfDuplex, (unsigned long long)sky.lostWeak);
}

// Every air rate at every power step: how long a full frame is on air, and
// how far each kind of link reaches, with the antennas and losses given.
static void budget(Scenario sc) {
  const char* rates[] = {"2.4k", "4.8k", "9.6k", "19.2k", "38.4k", "62.5k"};
  std::printf("Link budget at %.3f MHz: sat %.0f dBi, ground %.0f dBi, losses %.0f dB, sat noise rise "
              "%.0f dB\n(SF/BW per air rate assumed, see radio.h; mean margin 0, add margin for fading)\n\n",
              sc.freqMHz, sc.satGainDbi, sc.gndGainDbi, sc.lossDb, sc.satNoiseRiseDb);
  std::printf("%-6s %-10s %8s %10s", "rate", "assumed", "sens", "77 B air");
  for (int p : {21, 24, 27, 30}) std::printf("   %2d dBm gnd/sat-sat km", p);
  std::printf("\n");
  for (const char* n : rates) {
    sc.rate = n;
    radio::AirRate r = radio::airRate(n);
    char a[16];
    std::snprintf(a, sizeof a, "SF%d/%.0fk", r.sf, r.bwHz / 1000);
    std::printf("%-6s %-10s %8.1f %7.0f ms", n, a, r.sensDbm, radio::airtimeS(r, (int)sat::kMaxFrameLen) * 1000);
    for (int p : {21, 24, 27, 30}) {
      sc.powerDbm = p;
      Sky sky(sc);
      std::printf("   %10.0f / %-10.0f", sky.maxRangeKm(true), sky.maxRangeKm(false));
    }
    std::printf("\n");
  }
  double h = sc.altKm * 1000, r = orb::kRe + h, el = sc.minElDeg * orb::kDeg;
  double slant = -orb::kRe * std::sin(el) + std::sqrt(r * r - std::pow(orb::kRe * std::cos(el), 2));
  std::printf("\nAt %.0f km: ground slant range at %.0f deg elevation %.0f km; sat-sat line of sight "
              "(clearing %.0f km) up to %.0f km\n",
              sc.altKm, sc.minElDeg, slant / 1000, sc.grazeKm,
              2 * std::sqrt(r * r - std::pow(orb::kRe + sc.grazeKm * 1000, 2)) / 1000);
}

static void writeCsv(const Sky& sky, const std::string& dir) {
  FILE* f = std::fopen((dir + "/contacts.csv").c_str(), "w");
  if (f) {
    std::fprintf(f, "a,b,start_s,end_s,duration_s,min_range_km,max_elevation_deg,max_doppler_hz,"
                    "max_doppler_rate_hz_s,max_margin_db,frames_a_to_b,frames_b_to_a\n");
    for (const Contact& c : sky.contacts()) {
      std::fprintf(f, "%s,%s,%.0f,%.0f,%.0f,%.1f,%s,%.0f,%.1f,%.1f,%d,%d\n", sky.call(c.a).c_str(),
                   sky.call(c.b).c_str(), c.startS, c.endS, c.endS - c.startS, c.minRangeKm,
                   c.a == 0 ? std::to_string((int)std::lround(c.maxElDeg)).c_str() : "",
                   c.maxDopplerHz, c.maxDopplerRate, c.maxMarginDb, c.heard[0], c.heard[1]);
    }
    std::fclose(f);
  }
  f = std::fopen((dir + "/messages.csv").c_str(), "w");
  if (f) {
    std::fprintf(f, "origin,boot,seq,from,to,sent_s,delivered_s,acked_s,hops_used,copies,"
                    "direct_at_send,refused\n");
    for (const auto& kv : sky.messages()) {
      const MsgRec& m = kv.second;
      std::fprintf(f, "%s,%u,%u,%s,%s,%.3f,%.3f,%.3f,%d,%d,%d,%d\n", kv.first.origin.c_str(),
                   kv.first.boot, kv.first.seq, sky.call(m.from).c_str(), sky.call(m.to).c_str(),
                   m.sentS, m.deliveredS, m.ackedS, m.hopsUsed, m.copies, m.directAtSend,
                   m.refused);
    }
    std::fclose(f);
  }
  f = std::fopen((dir + "/track.csv").c_str(), "w");
  if (f) {
    std::fprintf(f, "sat,t_s,lat_deg,lon_deg\n");
    for (size_t k = 0; k < sky.tracks().size(); k++)
      for (const TrackPoint& p : sky.tracks()[k])
        std::fprintf(f, "%s,%.0f,%.3f,%.3f\n", sky.call((int)k + 1).c_str(), p.t, p.lat, p.lon);
    std::fclose(f);
  }
}

static void mkdirs(const std::string& path) {
  for (size_t i = 1; i <= path.size(); i++) {
    if (i == path.size() || path[i] == '/') mkdir(path.substr(0, i).c_str(), 0755);
  }
}

int main(int argc, char** argv) {
  std::vector<Scenario> all = presets();
  std::vector<Scenario> run;
  int i = 1;
  std::string outDir;
  if (i < argc && argv[i][0] != '-') {
    std::string p = argv[i++];
    if (p == "list") {
      for (const Scenario& s : all) std::printf("%-8s %s\n", s.name.c_str(), s.about.c_str());
      return 0;
    }
    if (p == "budget") {
      Scenario b;
      for (i = 2; i + 1 < argc; i += 2) {
        if (!apply(b, argv[i], argv[i + 1])) {
          std::fprintf(stderr, "unknown option %s\n", argv[i]);
          return 2;
        }
      }
      budget(b);
      return 0;
    }
    if (p == "all") run = all;
    for (const Scenario& s : all)
      if (s.name == p) run.push_back(s);
    if (run.empty()) {
      std::fprintf(stderr, "unknown preset %s\n", p.c_str());
      usage();
      return 2;
    }
  } else {
    run.push_back(all[0]);
  }
  // Next to bin/: simulations/out, wherever we're run from.
  std::string self = argv[0], defaultOut = "out";
  size_t slash = self.rfind('/');
  if (slash != std::string::npos) defaultOut = self.substr(0, slash) + "/../out";
  bool custom = false;
  for (; i < argc; i++) {
    if (!std::strcmp(argv[i], "-h") || !std::strcmp(argv[i], "--help")) {
      usage();
      return 0;
    }
    if (i + 1 >= argc) {
      std::fprintf(stderr, "%s needs a value\n", argv[i]);
      return 2;
    }
    if (!std::strcmp(argv[i], "--out")) {
      outDir = argv[++i];
      continue;
    }
    for (Scenario& s : run) {
      if (!apply(s, argv[i], argv[i + 1])) {
        std::fprintf(stderr, "unknown option %s\n", argv[i]);
        usage();
        return 2;
      }
    }
    custom = true;
    i++;
  }

  for (Scenario& s : run) {
    std::string why;
    if (!valid(s, why)) {
      std::fprintf(stderr, "%s: %s\n", s.name.c_str(), why.c_str());
      return 2;
    }
    if (custom) s.about += " (with changes from the command line)";
    std::string dir = outDir.empty() ? defaultOut + "/" + s.name
                                     : (run.size() > 1 ? outDir + "/" + s.name : outDir);
    mkdirs(dir);
    Sky sky(s);
    sky.run();
    report(sky, stdout);
    FILE* f = std::fopen((dir + "/summary.txt").c_str(), "w");
    if (f) {
      report(sky, f);
      std::fclose(f);
    }
    writeCsv(sky, dir);
    writeSvg(sky, dir);
    std::printf("Wrote %s/{summary.txt,contacts.csv,messages.csv,track.csv,map.svg,timeline.svg}\n\n",
                dir.c_str());
  }
  return 0;
}
