// ArduPilot JSON protocol, little-endian 16-channel SITL on loopback only.
#pragma once
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <sstream>
#include "feedback.hh"
#include <stdexcept>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>

namespace mh {
class Bridge {
  using V = gz::math::Vector3d;
  struct Frame {
    uint16_t magic, rate;
    uint32_t count;
    uint16_t pwm[16];
  };
  static_assert(sizeof(Frame) == 40);
  int fd = -1;
  uint32_t previous{};
  bool first = true;
  V lastVelocity;
  std::array<gz::sim::Joint, 4> servos;
  std::ofstream truth;
  bool fixedWing = false;
  static void vector(std::ostream &out, const V &v) {
    out << '[' << v.X() << ',' << -v.Y() << ',' << -v.Z() << ']';
  }

 public:
  Feedback feedback;
  ~Bridge() { if (fd >= 0) close(fd); }

  void start(gz::sim::Model &model, gz::sim::EntityComponentManager &ecm,
             const std::string &path, bool wingEnabled) {
    fixedWing = wingEnabled;
    truth.open(path);
    truth << "t,frame,n,e,h,vz,roll,pitch,yaw,m1,m2,m4,m5,m6,m7,m8\n";
    for (int i = 0; i < 4; ++i) {
      servos[i] = gz::sim::Joint(model.JointByName(ecm, "m" + std::to_string(i+5)));
      servos[i].EnablePositionCheck(ecm);
      servos[i].EnableVelocityCheck(ecm);
    }
    fd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons(19042);
    timeval timeout{15, 0};
    if (!truth || fd < 0 || bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local))
        || setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)))
      throw std::runtime_error("MH04 cannot open bridge");
  }

  template<typename Motors>
  void step(gz::sim::EntityComponentManager &ecm, const gz::sim::Link &body,
            Motors &motors, double time, double dt) {
    if (fd < 0) return;
    Frame f{};
    sockaddr_in peer{};
    socklen_t len = sizeof(peer);
    auto n = recvfrom(fd, &f, sizeof(f), MSG_TRUNC, reinterpret_cast<sockaddr*>(&peer), &len);
    if (n != sizeof(f) || f.magic != 18458 || (!first && f.count != previous + 1))
      throw std::runtime_error("Invalid, missing or out-of-order SITL frame");
    first = false;
    previous = f.count;
    auto pose = worldPose(body.Entity(), ecm);
    const auto &q = pose.Rot();
    auto pos = pose.Pos() - V(0, 0, .08);
    auto vel = body.WorldLinearVelocity(ecm).value_or(V::Zero);
    auto gyro = q.RotateVectorReverse(body.WorldAngularVelocity(ecm).value_or(V::Zero));
    auto accel = q.RotateVectorReverse((vel - lastVelocity)/dt + V(0,0,9.80665));
    lastVelocity = vel;
    const auto sensor = feedback.sample({time, gyro, accel, pos, vel, q}, f.count);
    const auto &att = sensor.orientation;
    std::ostringstream out;
    out << std::setprecision(12) << "\n{\"timestamp\":" << time << ",\"imu\":{\"gyro\":";
    vector(out, sensor.gyro);
    out << ",\"accel_body\":";
    vector(out, sensor.accel);
    out << "},\"position\":";
    vector(out, sensor.position);
    out << ",\"velocity\":";
    vector(out, sensor.velocity);
    out << ",\"quaternion\":[" << att.W() << ',' << att.X() << ',' << -att.Y() << ','
        << -att.Z() << "]}\n";
    auto message = out.str();
    if (sendto(fd, message.data(), message.size(), 0, reinterpret_cast<sockaddr*>(&peer),
               len) < 0) throw std::runtime_error("SITL send failed");
    for (int i = 0; i < 3; ++i) {
      double fraction = std::clamp((f.pwm[i == 2 ? 3 : i]-1000)/1000., 0., 1.);
      motors[i].target = fraction * (i == 0 ? 2600 : i == 1 ? -2600 : 1700);
    }
    for (int i = 0; i < 4; ++i) {
      const auto p = servos[i].Position(ecm);
      if (!p || p->empty()) continue;
      double u = std::clamp((f.pwm[i+4]-1000)/1000., 0., 1.);
      double goal = (i < 2 ? 104*(1-u) : 30*u-15)*M_PI/180;
      auto rates = servos[i].Velocity(ecm);
      if (!rates || rates->empty()) continue;
      double torque = i < 2 ? 2*(goal-p->front())-.012*rates->front()
                            : (fixedWing ? .30 : .04)*(goal-p->front())
                              - (fixedWing ? .002 : .0013)*rates->front();
      servos[i].SetForce(ecm, {std::clamp(torque, -.4, .4)});
    }
    if (f.count % 10 == 0) {
      truth << time << ',' << f.count << ',' << pos.X() << ',' << -pos.Y() << ','
            << pos.Z() << ',' << vel.Z() << ',' << q.Roll() << ',' << -q.Pitch()
            << ',' << -q.Yaw();
      for (int i : {0,1,3,4,5,6,7}) truth << ',' << f.pwm[i];
      truth << std::endl;
    }
  }
};
}
