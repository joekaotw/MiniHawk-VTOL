#include "feedback.hh"
#include <cassert>
#include <iostream>
#include <limits>

int main() {
  using namespace mh;
  for (double lag : {-0.002, .051, std::numeric_limits<double>::quiet_NaN()}) {
    Feedback bad;
    try {
      bad.configure("/dev/null", lag, false, 0);
      return 1;
    } catch (const std::invalid_argument &) {}
  }
  assert(localWind({-2,0,0},0).X()==-2);
  assert(localWind({0,1,.5},2).Y()==-1.5);
  assert(localWind({0,1,.5},6).Y()==-.5);
  Feedback original, lagged, a, b, c;
  lagged.configure("/dev/null",.05,false,0);
  a.configure("/dev/null",.0,true,1701);
  b.configure("/dev/null",.0,true,1701);
  c.configure("/dev/null",.0,true,1702);
  double squared = 0;
  for (int i=0;i<10000;++i) {
    const double t = i*.002;
    Observation raw{t,{0,t,0},{0,0,t},{t,0,0},{0,t,0},{1,0,0,0}};
    auto plain = original.sample(raw,i), delayed = lagged.sample(raw,i);
    assert(plain.time==t && plain.position.X()==t);
    assert(std::abs(delayed.time-std::max(0.,t-.05))<1e-8);
    assert(delayed.gyro.Y()==delayed.time && delayed.accel.Z()==delayed.time);
    assert(delayed.position.X()==delayed.time && delayed.velocity.Y()==delayed.time);
    auto x=a.sample(raw,i), y=b.sample(raw,i), z=c.sample(raw,i);
    assert(x.gyro.X()==y.gyro.X() && x.accel.Y()==y.accel.Y());
    assert(x.orientation.Roll()==y.orientation.Roll());
    assert(x.gyro.X()!=z.gyro.X());
    assert(std::abs(x.orientation.Dot(x.orientation)-1)<1e-8);
    squared += x.gyro.X()*x.gyro.X();
  }
  assert(std::abs(std::sqrt(squared/10000)-.002)<.0001);
  std::cout << "PASS wind, startup, bypass, 50 ms limit, invalid delays, seeds, quaternion and noise\n";
}
