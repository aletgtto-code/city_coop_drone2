// A10 独立接触夹具：初态发射一次，DART 自由积分；在末端停留以便观察。
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>

#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/plugin/Register.hh>

namespace subject2
{
namespace sim = ignition::gazebo;
using Vec = ignition::math::Vector3d;

class ContactProbe final : public sim::System,
                           public sim::ISystemConfigure,
                           public sim::ISystemPreUpdate,
                           public sim::ISystemPostUpdate
{
public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override
  {
    sim::Model model(entity);
    body = sim::Link(model.LinkByName(ecm, "body"));
    body.EnableVelocityChecks(ecm);
    velocity = sdf->Get<Vec>("velocity_enu");
    stop = sdf->Get<double>("stop_s");
    glide = sdf->Get<Vec>("glide_enu");
    mass = sdf->Get<double>("mass");
    center = sdf->Get<Vec>("center_flu");
    // 直接订阅每个独立实体碰撞件的接触组件，间距预警无权写接触状态。
    colliders = ecm.ChildrenByComponents(body.Entity(), sim::components::Collision());
    for (const auto id : colliders)
      if (!ecm.Component<sim::components::ContactSensorData>(id))
        ecm.CreateComponent(id, sim::components::ContactSensorData());
    const auto path = sdf->Get<std::string>("trace");
    trace.open(path);
    if (!trace)
      throw std::runtime_error("unable to open A10 solver trace " + path);
    trace << "t,x,y,z,qx,qy,qz,qw,vx,vy,vz,contacts,depth_m,body_collision,other_collision\n";
    trace << std::fixed << std::setprecision(9);
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    if (info.paused || info.dt.count() <= 0)
      return;
    if (!started)
    {
      // 一个物理步的标定冲量给出初速，不改位置或持续钳制速度。
      Force(ecm, velocity * mass / Seconds(info.dt));
      started = true;
    }
    const double seconds = Time(info);
    if (!stopped && seconds - Seconds(info.dt) >= stop - 1e-9)
    {
      const auto measured = body.WorldLinearVelocity(ecm).value_or(Vec::Zero);
      Force(ecm, (glide-measured) * mass / Seconds(info.dt));
      stopped = true;
    }
    if (!finished && seconds - Seconds(info.dt) >= stop + .32 - 1e-9)
    {
      const auto measured = body.WorldLinearVelocity(ecm).value_or(Vec::Zero);
      Force(ecm, -measured * mass / Seconds(info.dt));
      finished = true;
    }
  }

  void PostUpdate(const sim::UpdateInfo &info, const sim::EntityComponentManager &ecm) override
  {
    if (info.paused || info.dt.count() <= 0)
      return;
    // 每步保留解算后的姿态速度和接触深度，并标出首个实体碰撞对。
    const auto pose = sim::worldPose(body.Entity(), ecm);
    const auto p = pose.Pos();
    const auto q = pose.Rot();
    const auto v = body.WorldLinearVelocity(ecm).value_or(Vec::Zero);
    int count = 0;
    double deepest = 0;
    std::string own, other;
    for (const auto id : colliders)
    {
      const auto component = ecm.Component<sim::components::ContactSensorData>(id);
      if (!component)
        continue;
      for (const auto &pair : component->Data().contact())
      {
        ++count;
        if (own.empty())
        {
          own = pair.collision1().name();
          other = pair.collision2().name();
        }
        for (const auto value : pair.depth())
          deepest = std::max(deepest, value);
      }
    }
    trace << Time(info) << ',' << p.X() << ',' << p.Y() << ',' << p.Z() << ','
          << q.X() << ',' << q.Y() << ',' << q.Z() << ',' << q.W() << ','
          << v.X() << ',' << v.Y() << ',' << v.Z() << ',' << count << ',' << deepest
          << ',' << own << ',' << other << '\n';
    if (info.iterations % 10 == 0)
      trace.flush();
  }

private:
  void Force(sim::EntityComponentManager &ecm, const Vec &force)
  {
    const auto rot = sim::worldPose(body.Entity(), ecm).Rot();
    body.AddWorldWrench(ecm, force, rot.RotateVector(center).Cross(force));
  }

  template <typename Duration>
  static double Seconds(Duration value)
  {
    return std::chrono::duration<double>(value).count();
  }
  static double Time(const sim::UpdateInfo &info)
  {
    return Seconds(info.simTime);
  }
  sim::Link body{sim::kNullEntity};
  Vec velocity, glide, center;
  double mass{0};
  double stop{0};
  bool started{false};
  bool stopped{false};
  bool finished{false};
  std::vector<sim::Entity> colliders;
  std::ofstream trace;
};
}

IGNITION_ADD_PLUGIN(subject2::ContactProbe, ignition::gazebo::System,
                    subject2::ContactProbe::ISystemConfigure,
                    subject2::ContactProbe::ISystemPreUpdate,
                    subject2::ContactProbe::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(subject2::ContactProbe, "subject2::ContactProbe")
