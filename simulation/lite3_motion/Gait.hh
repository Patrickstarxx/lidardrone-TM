#pragma once
// Lite3 r3. Adapted from simulation/lite3_park_walk/ParkWalk.cc @ 35c365a
// and the 12-joint delivery trial. This layer never sees body pose or odometry.
#include <algorithm>
#include <array>
#include <cmath>

namespace lite3 {
using Vec = std::array<double, 3>;
constexpr double dt = 0.001;
constexpr double pi = 3.14159265358979323846;

struct Gait {
  Vec limits{}, target{}, current{};  // body vx, vy, wz
  double rampTime = .55;
  double phase = 0;

  double budget(const Vec& v) const {
    return std::abs(v[0])/limits[0] + std::abs(v[1])/limits[1] + std::abs(v[2])/limits[2];
  }

  // One common factor preserves direction for combined requests.
  bool request(const Vec& v) {
    const double peak = std::max({std::abs(v[0]), std::abs(v[1]), std::abs(v[2])});
    target = v;
    if (!peak) return false;
    const Vec unit{v[0]/peak, v[1]/peak, v[2]/peak};
    const double allowed = 1. / budget(unit);
    if (peak <= allowed) return false;
    for (int k=0; k<3; ++k) target[k] = unit[k] * allowed;
    return true;
  }

  static constexpr double period = .44;
  static double ease(double t) {
    t = std::clamp(t, 0., 1.);
    return t*t*(3.-2.*t);
  }

  void step() {
    Vec delta{};
    for (int k=0; k<3; ++k) delta[k] = target[k] - current[k];
    const double interval = rampTime * budget(delta);
    if (interval <= dt) current = target;
    else for (int k=0; k<3; ++k) current[k] += delta[k] * dt / interval;
    if (current == Vec{} && target == Vec{}) phase = 0;
    else phase = std::fmod(phase + dt/period, 1.);
  }

  // FL, FR, HL, HR. HipX is along -X. Remove the fixed signed hip offset
  // before solving the original two-link sagittal IK in its rotated plane.
  Vec angles(int leg) const {
    constexpr double a=.20, b=.21012, duty=.62;
    const double side = (leg == 0 || leg == 2) ? 1. : -1.;
    const double hipOffset = side*.09735;
    const double neutralX = (b-a)*std::sin(.65);
    const double rx = (leg < 2 ? .1745 : -.1745) + neutralX;
    const double ry = side*.062 + hipOffset;
    // At each nominal foot: v + omega cross r. A pure strafe needs no yaw.
    const double vx = current[0] - current[2]*ry;
    const double vy = current[1] + current[2]*rx;
    const double p = std::fmod(phase + ((leg==1 || leg==2) ? .5 : 0.), 1.);
    const double u = std::max(0., (p-duty)/(1.-duty));
    const double offset = period*(.5*duty - p + ease(u));
    const double lift = .025 * std::pow(std::sin(pi*u), 2) * ease(budget(current)/.75);
    const double x = neutralX + vx*offset;
    const double y = hipOffset + vy*offset;
    const double down = (a+b)*std::cos(.65) - lift;
    const double d = std::sqrt(down*down + y*y - hipOffset*hipOffset);
    const double qx = std::atan2(hipOffset,d) - std::atan2(y,down);
    const double knee = std::acos(std::clamp((x*x+d*d-a*a-b*b)/(2*a*b), -1., 1.));
    const double hip = std::atan2(x,d) - std::atan2(b*std::sin(knee), a+b*std::cos(knee));
    return Vec{qx, hip+.65, knee-1.30};
  }
};
}  // namespace lite3
