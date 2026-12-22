// Open-loop motor test. All lengths, rates and forces use SI units.
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

#include "sitl.hh"
#include "wing.hh"

namespace mh {
using namespace gz::sim;
using Vec = gz::math::Vector3d;

struct Motor {
  const char *id;
  const char *link;
  Joint shaft{kNullEntity};
  Link rotor{kNullEntity};
  double target{}, k{}, arm{}, speed{}, thrust{}, torque{};
  Vec direction;
};

class Power : public System, public ISystemConfigure, public ISystemPreUpdate {
  std::array<Motor, 3> motors{{{"m1","RotorRight"}, {"m2","RotorLeft"}, {"m4","RotorRear"}}};
  Bridge bridge;
  Wing wing;
  Link body;
  std::vector<Link> links;
  double charge{}, capacity{}, resistance{}, efficiency{};
  bool cutoff = false;
  std::ofstream log;

 public:
  void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &cfg,
                 EntityComponentManager &ecm, EventManager &) override {
    Model model(entity);
    body = Link(model.LinkByName(ecm, "body"));
    for (auto id : model.Links(ecm)) {
      links.emplace_back(id);
      links.back().EnableVelocityChecks(ecm);
    }
    for (auto &m : motors) {
      m.shaft = Joint(model.JointByName(ecm, m.id));
      m.shaft.EnableVelocityCheck(ecm);
      m.rotor = Link(model.LinkByName(ecm, m.link));
      const auto p = cfg->Get<Vec>(m.id);
      m.target = p.X();
      m.k = p.Y();
      m.arm = p.Z();
    }
    if (cfg->HasElement("truth"))
      bridge.start(model, ecm, cfg->Get<std::string>("truth"), cfg->HasElement("wing_log"));
    if (cfg->HasElement("wing_log"))
      wing.start(model, ecm, cfg->Get<std::string>("wing_log"), cfg->HasElement("platform_launch")
                 && cfg->Get<bool>("platform_launch"));
    if (cfg->HasElement("feedback_log")) {
      bridge.feedback.configure(cfg->Get<std::string>("feedback_log"),
          cfg->Get<double>("lag"), cfg->Get<bool>("noisy"), cfg->Get<unsigned>("seed"));
      wing.wind = cfg->Get<Vec>("wind_ne_gust");
    }
    capacity = cfg->Get<double>("capacity_ah") * 3600;
    charge = capacity * cfg->Get<double>("soc");
    resistance = cfg->Get<double>("resistance");
    efficiency = cfg->Get<double>("efficiency");
    log.open(cfg->Get<std::string>("log"));
    log << std::setprecision(13)
        << "t,dt,vz,volts,amps,soc,cutoff,power,fx,fy,fz,mx,my,mz,px,py,pz,wfx,wfy,wfz";
    for (auto &m : motors)
      for (auto suffix : {"_omega","_N","_Nm","_x","_y","_z"})
        log << ',' << m.id << suffix;
    log << '\n';
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (info.paused || dt <= 0) return;
    bridge.step(ecm, body, motors, std::chrono::duration<double>(info.simTime).count(), dt);
    const auto pose = worldPose(body.Entity(), ecm);
    double power = 4;  // electronics
    for (auto &m : motors) {
      auto v = m.shaft.Velocity(ecm);
      m.speed = v && !v->empty() ? v->front() : 0;
      auto rotor = worldPose(m.rotor.Entity(), ecm);
      auto axis = m.id[1] == '4' ? Vec::UnitZ : Vec::UnitX;
      m.direction = pose.Rot().RotateVectorReverse(rotor.Rot().RotateVector(axis));
      m.thrust = m.k * m.speed * m.speed;
      m.torque = -std::copysign(m.arm * m.thrust, m.speed);
      power += std::abs(m.torque * m.speed) / efficiency;
    }
    const double open = 13.2 + 3.6 * charge / capacity;
    const double disc = open * open - 4 * resistance * power;
    double amps = 2 * power / (open + std::sqrt(std::max(0., disc)));
    if (disc < 0 || open - resistance * amps < 12.8 || amps * dt > charge)
      cutoff = true;
    if (cutoff) amps = power = 0;
    charge -= amps * dt;
    Vec force, moment;
    for (auto &m : motors) {
      if (cutoff) m.thrust = m.torque = 0;
      const double goal = cutoff ? 0 : m.target;
      const double next = goal + (m.speed - goal) * std::exp(-dt / 0.04);
      m.shaft.SetVelocity(ecm, {cutoff ? 0 : next});
      const auto f = m.direction * m.thrust;
      const auto q = m.direction * m.torque;
      const auto r = pose.Rot().RotateVectorReverse(
          worldPose(m.rotor.Entity(), ecm).Pos() - pose.Pos());
      force += f;
      moment += r.Cross(f) + q;  // about the mesh origin
      m.rotor.AddWorldWrench(ecm, pose.Rot().RotateVector(f), pose.Rot().RotateVector(q));
    }
    wing.update(ecm, body, motors, std::chrono::duration<double>(info.simTime).count(),
                dt, power, charge / capacity);
    log << std::chrono::duration<double>(info.simTime).count() << ',' << dt << ','
        << body.WorldLinearVelocity(ecm).value_or(Vec::Zero).Z() << ','
        << open - resistance * amps << ',' << amps << ',' << charge / capacity
        << ',' << cutoff << ',' << power;
    Vec momentum;
    for (const auto &link : links) {
      const auto &inertia = ecm.Component<components::Inertial>(link.Entity())->Data();
      const auto velocity = link.WorldLinearVelocity(ecm, inertia.Pose().Pos());
      momentum += velocity.value_or(Vec::Zero) * inertia.MassMatrix().Mass();
    }
    for (auto v : {force, moment, momentum, pose.Rot().RotateVector(force)}) log << ',' << v.X() << ',' << v.Y() << ',' << v.Z();
    for (auto &m : motors)
      log << ',' << m.speed << ',' << m.thrust << ',' << m.torque << ','
          << m.direction.X() << ',' << m.direction.Y() << ',' << m.direction.Z();
    log << '\n';
  }
};
}
GZ_ADD_PLUGIN(mh::Power, gz::sim::System, mh::Power::ISystemConfigure, mh::Power::ISystemPreUpdate)
