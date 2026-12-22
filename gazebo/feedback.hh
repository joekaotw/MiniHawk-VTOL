#pragma once
#include <cmath>
#include <deque>
#include <fstream>
#include <random>
#include <stdexcept>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace mh {
using Vec3 = gz::math::Vector3d;
struct Observation {
  double time;
  Vec3 gyro, accel, position, velocity;
  gz::math::Quaterniond orientation;
};

class Feedback {
  std::deque<Observation> history;
  std::mt19937 generator;
  std::normal_distribution<double> gaussian{0,1};
  double lag = 0;
  bool noisy = false;
  std::ofstream stream;

  Vec3 noise(double sigma) {
    if (!noisy) return Vec3::Zero;
    return Vec3{sigma*gaussian(generator),sigma*gaussian(generator),sigma*gaussian(generator)};
  }
 public:
  void configure(const std::string &path, double delay, bool enabled, unsigned seed) {
    if (!std::isfinite(delay) || delay < 0 || delay > .05)
      throw std::invalid_argument("feedback delay");
    lag = delay;
    noisy = enabled;
    generator.seed(seed);
    stream.open(path);
    if (!stream) throw std::runtime_error("feedback log");
    stream << "t,source,gyro_x,accel_x,roll_error,true_roll,sent_roll\n";
  }

  Observation sample(const Observation &raw, unsigned frame) {
    if (!stream.is_open()) return raw;
    history.push_back(raw);
    while (history.size()>1 && history[1].time <= raw.time-lag+1e-8)
      history.pop_front();
    auto sent = history.front();
    auto g = noise(.002), a = noise(.03), r = noise(.015*M_PI/180);
    sent.gyro += g;
    sent.accel += a;
    sent.orientation *= gz::math::Quaterniond(r.X(),r.Y(),r.Z());
    if (frame%5==0)
      stream << raw.time << ',' << sent.time << ',' << g.X() << ',' << a.X()
             << ',' << r.X() << ',' << raw.orientation.Roll() << ',' << sent.orientation.Roll() << '\n';
    return sent;
  }
};

// North and east are physical wind velocities, positive toward each direction.
inline Vec3 localWind(Vec3 settings, double seconds) {
  const double gust = settings.Z()*std::sin(2*M_PI*seconds/8);
  return {settings.X(), -(settings.Y()+gust), 0};
}
}
