// Two pictures per run: ground tracks on a lat/lon grid (map.svg), and when
// each pair of stations can talk (timeline.svg). Hover a mark for details.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "sky.h"

namespace svgout {

static const char* kSeries[] = {"#257de0", "#f47230", "#00b894", "#f2a600",
                                "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"};
static const char* kText = "#191919";
static const char* kText2 = "#666666";
static const char* kGrid = "#e6e6e6";

inline void head(FILE* f, int w, int h, const char* title) {
  std::fprintf(f,
               "<svg xmlns='http://www.w3.org/2000/svg' width='%d' height='%d' viewBox='0 0 %d %d' "
               "font-family='system-ui, -apple-system, Helvetica, Arial, sans-serif' font-size='12'>\n"
               "<rect width='100%%' height='100%%' fill='#ffffff'/>\n"
               "<text x='16' y='24' font-size='15' font-weight='600' fill='%s'>%s</text>\n",
               w, h, w, h, kText, title);
}

}  // namespace svgout

inline void writeMap(const Sky& sky, const std::string& dir) {
  using namespace svgout;
  FILE* f = std::fopen((dir + "/map.svg").c_str(), "w");
  if (!f) return;
  const int W = 1000, H = 560, X0 = 50, Y0 = 50, PW = 900, PH = 450;
  auto px = [&](double lon) { return X0 + (lon + 180) / 360 * PW; };
  auto py = [&](double lat) { return Y0 + (90 - lat) / 180 * PH; };
  const Scenario& sc = sky.sc();
  double showS = std::min(sc.hours * 3600, 3 * sky.orbit(0).periodS());
  char title[160];
  std::snprintf(title, sizeof title, "%s: ground tracks, first %.0f min (no coastlines; grid every 30 deg)",
                sc.name.c_str(), showS / 60);
  head(f, W, H, title);
  for (int lon = -180; lon <= 180; lon += 30) {
    std::fprintf(f, "<line x1='%.1f' y1='%d' x2='%.1f' y2='%d' stroke='%s'/>\n", px(lon), Y0, px(lon),
                 Y0 + PH, kGrid);
    std::fprintf(f, "<text x='%.1f' y='%d' fill='%s' text-anchor='middle'>%d</text>\n", px(lon),
                 Y0 + PH + 16, kText2, lon);
  }
  for (int lat = -90; lat <= 90; lat += 30) {
    std::fprintf(f, "<line x1='%d' y1='%.1f' x2='%d' y2='%.1f' stroke='%s'/>\n", X0, py(lat), X0 + PW,
                 py(lat), kGrid);
    std::fprintf(f, "<text x='%d' y='%.1f' fill='%s' text-anchor='end'>%d</text>\n", X0 - 6, py(lat) + 4,
                 kText2, lat);
  }

  // Where the ground station can see a satellite at this altitude (above min elevation).
  double r = orb::kRe + sc.altKm * 1000, el = sc.minElDeg * orb::kDeg;
  double lam = std::acos(orb::kRe * std::cos(el) / r) - el;
  double la1 = sc.gndLat * orb::kDeg, lo1 = sc.gndLon * orb::kDeg;
  std::fprintf(f, "<path fill='none' stroke='%s' stroke-width='1.5' stroke-dasharray='4 3' d='", kText2);
  double lastX = -1;
  for (int k = 0; k <= 180; k++) {
    double b = k * 2 * orb::kPi / 180;
    double la2 = std::asin(std::sin(la1) * std::cos(lam) + std::cos(la1) * std::sin(lam) * std::cos(b));
    double lo2 = lo1 + std::atan2(std::sin(b) * std::sin(lam) * std::cos(la1),
                                  std::cos(lam) - std::sin(la1) * std::sin(la2));
    double x = px(std::remainder(lo2 / orb::kDeg, 360.0)), y = py(la2 / orb::kDeg);
    std::fprintf(f, "%s%.1f %.1f ", (k == 0 || std::fabs(x - lastX) > PW / 2) ? "M" : "L", x, y);
    lastX = x;
  }
  std::fprintf(f, "'><title>Ground station coverage at %.0f km, elevation >= %.0f deg</title></path>\n",
               sc.altKm, sc.minElDeg);

  for (size_t k = 0; k < sky.tracks().size(); k++) {
    const char* col = kSeries[k % 8];
    std::fprintf(f, "<path fill='none' stroke='%s' stroke-width='2' stroke-linejoin='round' d='", col);
    double prevLon = 1e9;
    for (const TrackPoint& p : sky.tracks()[k]) {
      if (p.t > showS) break;
      bool jump = std::fabs(p.lon - prevLon) > 180;
      std::fprintf(f, "%s%.1f %.1f ", (prevLon > 1e8 || jump) ? "M" : "L", px(p.lon), py(p.lat));
      prevLon = p.lon;
    }
    std::fprintf(f, "'><title>%s</title></path>\n", sky.call((int)k + 1).c_str());
    const TrackPoint& s0 = sky.tracks()[k].front();
    std::fprintf(f, "<circle cx='%.1f' cy='%.1f' r='5' fill='%s' stroke='#ffffff' stroke-width='2'>"
                    "<title>%s at t = 0</title></circle>\n",
                 px(s0.lon), py(s0.lat), col, sky.call((int)k + 1).c_str());
  }
  std::fprintf(f, "<rect x='%.1f' y='%.1f' width='9' height='9' fill='%s' stroke='#ffffff' stroke-width='2'>"
                  "<title>%s %.3f, %.3f</title></rect>\n",
               px(sc.gndLon) - 4.5, py(sc.gndLat) - 4.5, kText, sky.call(0).c_str(), sc.gndLat, sc.gndLon);
  std::fprintf(f, "<text x='%.1f' y='%.1f' fill='%s'>%s</text>\n", px(sc.gndLon) + 8, py(sc.gndLat) - 6,
               kText, sky.call(0).c_str());

  // Legend
  double lx = X0;
  for (size_t k = 0; k < sky.tracks().size(); k++) {
    std::fprintf(f, "<rect x='%.0f' y='%d' width='14' height='3' rx='1.5' fill='%s'/>"
                    "<text x='%.0f' y='%d' fill='%s'>%s</text>\n",
                 lx, H - 16, kSeries[k % 8], lx + 20, H - 11, kText, sky.call((int)k + 1).c_str());
    lx += 90;
  }
  std::fprintf(f, "<line x1='%.0f' y1='%d' x2='%.0f' y2='%d' stroke='%s' stroke-width='1.5' "
                  "stroke-dasharray='4 3'/><text x='%.0f' y='%d' fill='%s'>ground station coverage</text>\n",
               lx, H - 15, lx + 14, H - 15, kText2, lx + 20, H - 11, kText);
  std::fprintf(f, "</svg>\n");
  std::fclose(f);
}

inline void writeTimeline(const Sky& sky, const std::string& dir) {
  using namespace svgout;
  FILE* f = std::fopen((dir + "/timeline.svg").c_str(), "w");
  if (!f) return;
  const Scenario& sc = sky.sc();
  int pairs = sky.size() * (sky.size() - 1) / 2;
  const int X0 = 130, PW = 840, ROW = 26, Y0 = 50;
  int H = Y0 + pairs * ROW + 70, W = X0 + PW + 30;
  char title[160];
  std::snprintf(title, sizeof title, "%s: when each pair can talk (link closes both ways), %.0f h",
                sc.name.c_str(), sc.hours);
  head(f, W, H, title);
  double T = sc.hours * 3600;
  auto px = [&](double t) { return X0 + t / T * PW; };
  double step = sc.hours <= 6 ? 1 : sc.hours <= 24 ? 3 : sc.hours <= 72 ? 12 : 24;
  for (double h = 0; h <= sc.hours + 1e-9; h += step) {
    std::fprintf(f, "<line x1='%.1f' y1='%d' x2='%.1f' y2='%d' stroke='%s'/>"
                    "<text x='%.1f' y='%d' fill='%s' text-anchor='middle'>%.0f h</text>\n",
                 px(h * 3600), Y0, px(h * 3600), Y0 + pairs * ROW, kGrid, px(h * 3600),
                 Y0 + pairs * ROW + 16, kText2, h);
  }
  int row = 0;
  for (int a = 0; a < sky.size(); a++) {
    for (int b = a + 1; b < sky.size(); b++, row++) {
      double y = Y0 + row * ROW;
      std::string name = sky.call(a) + "-" + sky.call(b);
      std::fprintf(f, "<text x='%d' y='%.0f' fill='%s' text-anchor='end'>%s</text>\n", X0 - 8,
                   y + ROW / 2 + 4, kText, name.c_str());
      const char* col = a == 0 ? kSeries[0] : kSeries[1];
      int n = 0;
      for (const Contact& c : sky.contacts()) {
        if (c.a != a || c.b != b) continue;
        n++;
        double x1 = px(c.startS), x2 = std::max(px(c.endS), x1 + 1.5);
        std::fprintf(f, "<rect x='%.1f' y='%.0f' width='%.1f' height='%d' rx='2' fill='%s'>"
                        "<title>%s: %.1f h, %.1f min, closest %.0f km, max margin %.0f dB, %d frames heard"
                        "</title></rect>\n",
                     x1, y + 5, x2 - x1, ROW - 10, col, name.c_str(), c.startS / 3600,
                     (c.endS - c.startS) / 60, c.minRangeKm, c.maxMarginDb, c.heard[0] + c.heard[1]);
      }
      if (n == 0) {
        std::fprintf(f, "<text x='%d' y='%.0f' fill='%s'>never</text>\n", X0 + 6, y + ROW / 2 + 4, kText2);
      }
    }
  }
  int ly = H - 22;
  std::fprintf(f, "<rect x='%d' y='%d' width='14' height='10' rx='2' fill='%s'/><text x='%d' y='%d' "
                  "fill='%s'>ground - satellite</text>\n",
               X0, ly - 9, kSeries[0], X0 + 20, ly, kText);
  std::fprintf(f, "<rect x='%d' y='%d' width='14' height='10' rx='2' fill='%s'/><text x='%d' y='%d' "
                  "fill='%s'>satellite - satellite</text>\n",
               X0 + 160, ly - 9, kSeries[1], X0 + 180, ly, kText);
  std::fprintf(f, "</svg>\n");
  std::fclose(f);
}

inline void writeSvg(const Sky& sky, const std::string& dir) {
  writeMap(sky, dir);
  writeTimeline(sky, dir);
}
