// Orbits and geometry. Circular orbits with the J2 secular drift (nodal
// precession and the matching change in orbital rate), a spherical Earth
// spinning at sidereal rate, and ground stations fixed on it. That is enough
// for "who sees whom, how far, and with how much Doppler" over a few days;
// it is not a replacement for SGP4 with real TLEs once the satellites fly.
//
// Frames: ECI with x towards the Greenwich meridian at t = 0 (GMST = 0 at
// the start of the run, so absolute dates mean nothing here).

#pragma once

#include <cmath>

namespace orb {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kMu = 3.986004418e14;     // m^3/s^2
constexpr double kRe = 6378137.0;          // m, equatorial radius
constexpr double kJ2 = 1.08262668e-3;
constexpr double kOmegaE = 7.2921159e-5;   // rad/s, sidereal
constexpr double kC = 299792458.0;         // m/s

struct Vec3 {
  double x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(double k, Vec3 a) { return {k * a.x, k * a.y, k * a.z}; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double norm(Vec3 a) { return std::sqrt(dot(a, a)); }

struct State {
  Vec3 r, v;  // ECI, m and m/s
};

// A circular orbit. u is the argument of latitude (angle from the ascending
// node along the orbit).
class Orbit {
 public:
  Orbit() = default;
  Orbit(double altM, double incDeg, double raanDeg, double u0Deg) { set(altM, incDeg, raanDeg, u0Deg); }

  void set(double altM, double incDeg, double raanDeg, double u0Deg) {
    a_ = kRe + altM;
    i_ = incDeg * kDeg;
    raan0_ = raanDeg * kDeg;
    u0_ = u0Deg * kDeg;
    double n = std::sqrt(kMu / (a_ * a_ * a_));
    double k = 1.5 * kJ2 * (kRe / a_) * (kRe / a_);
    double c = std::cos(i_);
    raanDot_ = -k * n * c;
    // dω/dt + dM/dt for e = 0
    uDot_ = n * (1.0 + 0.5 * k * (5 * c * c - 1) + 0.5 * k * (3 * c * c - 1));
  }

  State at(double t) const {
    double O = raan0_ + raanDot_ * t, u = u0_ + uDot_ * t;
    double cO = std::cos(O), sO = std::sin(O), cu = std::cos(u), su = std::sin(u);
    double ci = std::cos(i_), si = std::sin(i_);
    State s;
    s.r = {a_ * (cO * cu - sO * su * ci), a_ * (sO * cu + cO * su * ci), a_ * su * si};
    double w = a_ * uDot_;
    s.v = {w * (-cO * su - sO * cu * ci), w * (-sO * su + cO * cu * ci), w * cu * si};
    // The node moves too; tiny, but free.
    s.v = s.v + Vec3{-raanDot_ * s.r.y, raanDot_ * s.r.x, 0};
    return s;
  }

  double periodS() const { return 2 * kPi / uDot_; }
  double raanDotDegPerDay() const { return raanDot_ / kDeg * 86400.0; }
  double radius() const { return a_; }

 private:
  double a_ = kRe, i_ = 0, raan0_ = 0, u0_ = 0, raanDot_ = 0, uDot_ = 0;
};

// Sun-synchronous inclination for a circular orbit at this altitude.
inline double sunSyncIncDeg(double altM) {
  double a = kRe + altM;
  double n = std::sqrt(kMu / (a * a * a));
  double want = 2 * kPi / (365.2422 * 86400.0);  // rad/s eastward
  double c = -want / (1.5 * kJ2 * (kRe / a) * (kRe / a) * n);
  return std::acos(c) / kDeg;
}

// A point on the (spherical) Earth.
struct Site {
  double latDeg = 0, lonDeg = 0, altM = 0;

  State at(double t) const {
    double lat = latDeg * kDeg, lon = lonDeg * kDeg + kOmegaE * t, r = kRe + altM;
    State s;
    s.r = {r * std::cos(lat) * std::cos(lon), r * std::cos(lat) * std::sin(lon), r * std::sin(lat)};
    s.v = {-kOmegaE * s.r.y, kOmegaE * s.r.x, 0};
    return s;
  }
};

// Elevation of `to` seen from a site at `from`, in degrees.
inline double elevationDeg(Vec3 from, Vec3 to) {
  Vec3 d = to - from;
  return std::asin(dot(d, from) / (norm(d) * norm(from))) / kDeg;
}

// Does the straight line between two points clear the Earth plus a grazing
// height (the atmosphere and terrain eat anything lower)?
inline bool clears(Vec3 a, Vec3 b, double grazeM) {
  Vec3 d = b - a;
  double len2 = dot(d, d);
  double t = len2 > 0 ? -dot(a, d) / len2 : 0;
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return norm(a + t * d) >= kRe + grazeM;
}

// Range rate (m/s, positive = moving apart) between two states.
inline double rangeRate(const State& a, const State& b) {
  Vec3 d = b.r - a.r;
  return dot(d, b.v - a.v) / norm(d);
}

// Sub-satellite point, degrees.
inline void latLon(Vec3 rEci, double t, double& latDeg, double& lonDeg) {
  double th = kOmegaE * t;
  double x = std::cos(th) * rEci.x + std::sin(th) * rEci.y;
  double y = -std::sin(th) * rEci.x + std::cos(th) * rEci.y;
  latDeg = std::asin(rEci.z / norm(rEci)) / kDeg;
  lonDeg = std::atan2(y, x) / kDeg;
}

}  // namespace orb
