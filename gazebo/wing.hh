#pragma once
#include "aero.hh"
#include "feedback.hh"
#include <fstream>
#include <vector>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>

namespace mh {
class Wing {
  gz::sim::Joint left{gz::sim::kNullEntity}, right{gz::sim::kNullEntity};
  std::ofstream log;
  bool released = false;
  bool platform = false;
  unsigned step = 0;
  std::vector<gz::sim::Link> parts;
 public:
  Vec3 wind = Vec3::Zero;
  void start(gz::sim::Model &model, gz::sim::EntityComponentManager &ecm,
             const std::string &path, bool enableLaunch) {
    platform = enableLaunch;
    for (auto id : model.Links(ecm)) parts.emplace_back(id);
    left = gz::sim::Joint(model.JointByName(ecm, "m7"));
    right = gz::sim::Joint(model.JointByName(ecm, "m8"));
    left.EnablePositionCheck(ecm);
    right.EnablePositionCheck(ecm);
    log.open(path);
    if (!log) throw std::runtime_error("Cannot open wing log");
    log << "t,launch,x,y,z,speed,vx,vz,roll,pitch,yaw,alpha,beta,left,right,lift,drag,stall,front,rear,watts,soc,m1,m2,right_deg,left_deg,wind_n,wind_e,airspeed,vy\n";
  }

  template<typename Motors>
  void update(gz::sim::EntityComponentManager &ecm, gz::sim::Link &body, Motors &motors,
              double t, double dt, double watts, double soc) {
    if (!log.is_open()) return;
    const auto pose = gz::sim::worldPose(body.Entity(), ecm);
    const auto &rot = pose.Rot();
    const auto v = body.WorldLinearVelocity(ecm).value_or(Vector::Zero);
    const auto w = body.WorldAngularVelocity(ecm).value_or(Vector::Zero);
    auto angle = [&](auto &joint) {
      auto a = joint.Position(ecm);
      return a && !a->empty() ? a->front() : 0.;
    };
    const double l = angle(left), r = angle(right);
    const auto flow = localWind(wind, t);
    const auto air = airLoads(rot.RotateVectorReverse(v-flow), rot.RotateVectorReverse(w), l, r);
    if (platform && !released && t > 15 && motors[0].target > 300 && motors[1].target < -300) {
      // One launch impulse. No positional or velocity constraints during flight.
      for (auto &part : parts) {
        const auto &inertia = ecm.Component<gz::sim::components::Inertial>(part.Entity())->Data();
        part.AddWorldWrench(ecm, Vector(16, 0, 0) * (inertia.MassMatrix().Mass()/dt),
                            Vector::Zero);
      }
      released = true;
    }
    body.AddWorldWrench(ecm, rot.RotateVector(air.force), rot.RotateVector(air.moment));
    if (step++ % 10 == 0) {
      log << t << ',' << released << ',' << pose.Pos().X() << ',' << pose.Pos().Y()
          << ',' << pose.Pos().Z() << ',' << v.Length() << ',' << v.X() << ',' << v.Z()
          << ',' << rot.Roll() << ',' << -rot.Pitch() << ',' << -rot.Yaw()
          << ',' << air.alpha << ',' << air.beta << ',' << l << ',' << r
          << ',' << air.lift << ',' << air.drag << ',' << air.stalled << ','
          << motors[0].thrust + motors[1].thrust << ',' << motors[2].thrust << ','
          << watts << ',' << soc << ',' << motors[0].thrust << ',' << motors[1].thrust
          << ',' << std::atan2(motors[0].direction.Z(), motors[0].direction.X())*180/M_PI
          << ',' << std::atan2(motors[1].direction.Z(), motors[1].direction.X())*180/M_PI
          << ',' << flow.X() << ',' << -flow.Y() << ',' << (v-flow).Length() << ',' << v.Y()
          << std::endl;
    }
  }
};
}
