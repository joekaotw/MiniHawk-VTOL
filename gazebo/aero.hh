#pragma once
#include <gz/math/Vector3.hh>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mh {
using Vector = gz::math::Vector3d;
struct AirLoads {
  Vector force, moment;
  double alpha{}, beta{}, lift{}, drag{};
  bool stalled{};
};

// Body axes forward, left, up. Angles in radians. Positive elevon is trailing edge up.
// Whole-aircraft coefficient estimates for the MH5 geometry, not measured MH45 polars.
inline AirLoads airLoads(Vector v, Vector rates, double left, double right) {
  if (!v.IsFinite() || !rates.IsFinite() || !std::isfinite(left) || !std::isfinite(right))
    throw std::invalid_argument("Invalid aerodynamic input");
  constexpr double area = .156, span = .8, chord = area / span;
  constexpr double stall = 14 * M_PI / 180;
  const double speed = v.Length();
  if (speed < .1) return {};
  const double load = .5 * 1.225 * speed * speed * area;
  const double alpha = std::atan2(-v.Z(), v.X());
  const double beta = std::asin(std::clamp(-v.Y()/speed, -1., 1.));
  const double up = (left + right)/2;
  const double differential = (right - left)/2;
  const double fade = std::clamp(1 - (std::abs(alpha)-stall)/.35, 0., 1.);
  const double a = std::clamp(alpha, -stall, stall);
  const double cl = (.12 + 4*a - .65*up) * fade;
  const double cd = .045 + .10*cl*cl + .9*(1-fade) + .15*(left*left+right*right);
  const double p = rates.X()*span/(2*speed);
  const double q = -rates.Y()*chord/(2*speed);
  const double r = -rates.Z()*span/(2*speed);
  const double roll = .22*differential - .055*beta - .48*p + .07*r;
  const double pitch = .4*(.08-a) + .65*up - 6*q;
  const double yaw = .09*beta - .14*r;
  // Both lift and side force are perpendicular to relative velocity.
  const Vector unit = v / speed;
  const Vector normal(std::sin(alpha), 0, std::cos(alpha));
  const Vector side = normal.Cross(unit);
  return {load*(cl*normal - cd*unit + .38*beta*side),
          load*Vector(span*roll, -chord*pitch, -span*yaw),
          alpha, beta, load*cl, load*cd, std::abs(alpha) >= stall};
}
}
