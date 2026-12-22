#include "aero.hh"
#include <cassert>
#include <iostream>
#include <limits>

int main() {
  using namespace mh;
  Vector x{16, 0, 0};
  auto neutral = airLoads(x, {}, 0, 0);
  assert(airLoads({}, {1,2,3}, .1, -.1).force.Length() == 0);
  assert(neutral.force.X() < 0 && neutral.force.Z() > 0);
  assert(std::abs(neutral.lift - 2.935296) < 1e-6);
  assert(std::abs(airLoads(x*2, {}, 0, 0).lift - 4*neutral.lift) < 1e-9);
  auto up = airLoads(x, {}, .1, .1);
  assert(up.lift < neutral.lift && up.moment.Y() < neutral.moment.Y());
  assert(airLoads(x, {}, -.1, .1).moment.X() > 0);
  assert(airLoads(x, {}, .1, -.1).moment.X() < 0);
  auto damp = airLoads(x, {1,1,1}, 0, 0).moment - neutral.moment;
  assert(damp.X() < 0 && damp.Y() < 0 && damp.Z() < 0);
  assert(airLoads({16, -2, 0}, {}, 0, 0).force.Y() > 0);
  assert(airLoads({16, 0, -2}, {}, 0, 0).lift > neutral.lift);
  assert(airLoads({16, 0, -5}, {}, 0, 0).stalled);
  assert(airLoads({16, 0, -14}, {}, 0, 0).lift == 0);
  for (int i = -180; i <= 180; ++i) {
    const double a = i * M_PI/180;
    Vector v{16*std::cos(a), 2, 16*std::sin(a)};
    assert(airLoads(v, {}, 0, 0).force.Dot(v) < 0);
  }
  try {
    airLoads(x, {}, std::numeric_limits<double>::quiet_NaN(), 0);
    return 1;
  } catch (const std::invalid_argument &) {}
  std::cout << "PASS aerodynamic forces, controls, damping, stall, 361 drag checks and NaN rejection\n";
}
