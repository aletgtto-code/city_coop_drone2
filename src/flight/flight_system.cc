// Fortress 物理步内控制双机的等效刚体动力学。每个模型只读取自己的 FLU 指令。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/JointVelocityCmd.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace subject2
{
namespace sim = ignition::gazebo;
using Vec = ignition::math::Vector3d;
using Quat = ignition::math::Quaterniond;
using Odometry = ignition::msgs::Odometry;

// 操作在 ENU 物理步积分。轨迹文件为有序 FLU 速度指令，时间为仿真秒。
struct Command
{
  double time{-1};
  Vec velocity{};
  double yawRate{0};
};

// A11 验收轨迹的时间、ENU 位置和速度前馈；与 A08 基线指令接口独立。
struct ReferencePoint
{
  double time;
  Vec position, velocity;
  double yaw;
};

class FlightSystem final : public sim::System,
                           public sim::ISystemConfigure,
                           public sim::ISystemPreUpdate,
                           public sim::ISystemPostUpdate
{
public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override
  {
    // 每个实体独立持有传输主题、指令队列、执行器历史与记录文件。
    model = sim::Model(entity);
    body = sim::Link(model.LinkByName(ecm, "body"));
    body.EnableVelocityChecks(ecm);
    initialPose = sim::worldPose(body.Entity(), ecm);
    for (std::size_t i = 0; i < rotors.size(); ++i)
    {
      rotors[i] = model.JointByName(ecm, "spin_" + std::to_string(i));
      ecm.CreateComponent(rotors[i], sim::components::JointVelocityCmd({0.0}));
    }

    role = sdf->Get<std::string>("role");
    mass = sdf->Get<double>("mass");
    gravity = sdf->Get<double>("gravity");
    vehicleCenter = sdf->Get<Vec>("vehicle_center_of_mass");
    drag = sdf->Get<double>("linear_drag");
    limitXY = sdf->Get<double>("speed_xy");
    limitZ = sdf->Get<double>("speed_z");
    slewXY = sdf->Get<double>("target_accel_xy");
    slewZ = sdf->Get<double>("target_accel_z");
    maxTilt = sdf->Get<double>("tilt_rad");
    maxYaw = sdf->Get<double>("yaw_rate_rad_s");
    maxThrust = sdf->Get<double>("thrust_n");
    maxTorque = sdf->Get<Vec>("torque_nm");
    latency = sdf->Get<double>("actuator_tau_s");
    ttl = sdf->Get<double>("command_ttl_s");
    decisionPeriod = 1.0 / sdf->Get<double>("decision_hz");
    rotorSpinScale = sdf->Get<double>("rotor_spin_scale", 1.0).first;
    thrust = mass * gravity;
    targetYaw = initialPose.Rot().Yaw();

    const auto commandsFile = sdf->Get<std::string>("commands", "").first;
    if (!commandsFile.empty())
      LoadCommands(commandsFile);
    const auto pathFile = sdf->Get<std::string>("reference_path", "").first;
    if (!pathFile.empty())
    {
      if (!commandsFile.empty())
        throw std::runtime_error("choose either commands or reference_path");
      LoadPath(pathFile, path);
      // 只有 A11/A12 的 H 连接同一物理步的 L 实际机位。
      const auto leaderFile = sdf->Get<std::string>("leader_reference_path", "").first;
      if (!leaderFile.empty())
      {
        leaderName = sdf->Get<std::string>("coordination_leader");
        LoadPath(leaderFile, leaderPath);
      }
    }
    const auto contactFile = sdf->Get<std::string>("contact_log", "").first;
    if (!contactFile.empty())
    {
      // 独立验收记录真实接触对，不改变控制或状态话题。
      contactLog.open(contactFile);
      if (!contactLog)
        throw std::runtime_error("cannot open contact log: " + contactFile);
      contactLog << "t,body_collision,other_collision\n";
      contactLog << std::fixed << std::setprecision(8);
      collisionIds = ecm.ChildrenByComponents(body.Entity(), sim::components::Collision());
      for (const auto id : collisionIds)
        if (!ecm.Component<sim::components::ContactSensorData>(id))
          ecm.CreateComponent(id, sim::components::ContactSensorData());
    }
    const auto traceFile = sdf->Get<std::string>("trace", "").first;
    if (!traceFile.empty())
    {
      trace.open(traceFile, std::ios::app);
      if (!trace)
        throw std::runtime_error("cannot open trace: " + traceFile);
      if (trace.tellp() == 0)
        trace << "epoch,t,source,cmd_t,cmd_x,cmd_y,cmd_z,cmd_yaw,ref_x,ref_y,ref_z,x,y,z,"
                 "qw,qx,qy,qz,roll,pitch,yaw,vx,vy,vz,wx,wy,wz,ax,ay,az,"
                 "thrust,tx,ty,tz,rotor_rad_s\n";
      trace << std::fixed << std::setprecision(8);
    }
    statePub = transport.Advertise<Odometry>("/" + role + "/odom");
    epochPub = transport.Advertise<ignition::msgs::StringMsg>("/" + role + "/command_epoch");
    NewCommandEpoch();
    transport.Subscribe("/" + role + "/command", &FlightSystem::Receive, this);
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    const double t = Seconds(info.simTime);
    if (t + 1e-8 < previousTime || info.dt.count() < 0 || info.iterations < previousIteration)
      Reset(t);
    previousTime = t;
    previousIteration = info.iterations;
    if (info.paused || info.dt.count() <= 0)
      return;

    if (resetPending)
    {
      // Fortress 的 all 重置会回卷时钟，DART 模型状态需在回合边界一次性清除。
      model.SetWorldPoseCmd(ecm, initialPose);
      body.SetLinearVelocity(ecm, Vec::Zero);
      body.SetAngularVelocity(ecm, Vec::Zero);
      resetPending = false;
      return;
    }
    const double dt = Seconds(info.dt);
    const double start = t - dt;
    const auto transform = sim::worldPose(body.Entity(), ecm);
    const Quat attitude = transform.Rot();
    const Vec velocity = body.WorldLinearVelocity(ecm).value_or(Vec::Zero);
    const Vec omega = attitude.RotateVectorReverse(body.WorldAngularVelocity(ecm).value_or(Vec::Zero));

    // 100 Hz 内环与 10/5 Hz 决策解耦。FLU 速度绕偏航转至 ENU，升降仍沿世界 z。
    if (start + 1e-8 >= nextDecision)
    {
      if (path.empty())
        SelectCommand(start);
      else
        FollowPath(start, transform.Pos(), attitude.Yaw(), ecm);
      nextDecision = start + decisionPeriod;
    }
    targetYaw = std::remainder(targetYaw + std::clamp(command.yawRate, -maxYaw, maxYaw) * dt,
                               2 * std::acos(-1));
    const Quat heading(0, 0, attitude.Yaw());
    const Vec goal = heading.RotateVector(Limit(command.velocity, .997 * limitXY, .997 * limitZ));
    reference += Limit(goal - reference, slewXY * dt, slewZ * dt);

    // 速度误差决定期望合加速度。通过姿态和机体 z 推力实现水平移动。
    // 阻尼来自速度反馈与代理阻力；状态由 DART 刚体积分及实体接触决定。
    const Vec demand = Limit((reference - velocity) * 2.4, slewXY * 1.16, slewZ * 1.08);
    const Vec dragForce = -drag * velocity;
    const double support = gravity + demand.Z();
    const Vec desiredAccel = Limit({demand.X(), demand.Y(), 0}, support * std::tan(maxTilt), 0);
    const Vec desiredForce = mass * (desiredAccel + Vec(0, 0, support)) - dragForce;
    Vec up = desiredForce.Normalized();
    const Quat desiredHeading(0, 0, targetYaw);
    up = desiredHeading.RotateVectorReverse(up);
    const Quat desired(-std::asin(std::clamp(up.Y(), -1.0, 1.0)),
                       std::atan2(up.X(), up.Z()), targetYaw);
    const Quat error = attitude.Inverse() * desired;
    const double shortest = error.W() >= 0 ? 1.0 : -1.0;
    const Vec skew(error.X(), error.Y(), error.Z());
    Vec effort = Vec(skew.X() * 2.6, skew.Y() * 2.6, skew.Z() * 1.25) * shortest;
    effort -= Vec(omega.X() * .188, omega.Y() * .171, omega.Z() * .165);
    for (std::size_t i = 0; i < 3; ++i)
      effort[i] = std::clamp(effort[i], -maxTorque[i], maxTorque[i]);

    const Vec upBody = attitude.RotateVector(Vec::UnitZ);
    const double commandedThrust = desiredForce.Dot(upBody);
    thrust += (1.0 - std::exp(-dt / latency)) *
              (std::clamp(commandedThrust, 0.0, maxThrust) - thrust);
    const Vec force = thrust * upBody + dragForce;
    // Gazebo wrench 施于机体原点；补偿力臂，将合力等效移到两层旋翼的全机质心。
    torque = attitude.RotateVector(effort) + attitude.RotateVector(vehicleCenter).Cross(force);
    body.AddWorldWrench(ecm, force, torque);

    // 桨显式反转；物理推进用刚体合力模型。展示慢放倍率不会改变推力。
    spinRate = std::sqrt(std::max(thrust, 0.0) / (mass * gravity)) * 340.0;
    for (std::size_t i = 0; i < rotors.size(); ++i)
      ecm.SetComponentData<sim::components::JointVelocityCmd>(
          rotors[i], {(i % 2 == 0 ? 1.0 : -1.0) * spinRate * rotorSpinScale});
  }

  void PostUpdate(const sim::UpdateInfo &info, const sim::EntityComponentManager &ecm) override
  {
    // 同一仿真时间戳记录动力学实测、状态与实际被接收的指令。
    if (info.paused || info.dt.count() <= 0)
      return;
    const auto pose = sim::worldPose(body.Entity(), ecm);
    const Vec velocity = body.WorldLinearVelocity(ecm).value_or(Vec::Zero);
    const Vec omega = body.WorldAngularVelocity(ecm).value_or(Vec::Zero);
    const Vec acceleration = (velocity - previousVelocity) / Seconds(info.dt);
    previousVelocity = velocity;
    const auto q = pose.Rot();
    const double t = Seconds(info.simTime);
    if (trace)
    {
      trace << epoch << ',' << t << ',' << source << ',' << command.time << ',';
      WriteVec(command.velocity);
      trace << command.yawRate << ',';
      WriteVec(reference);
      WriteVec(pose.Pos());
      trace << q.W() << ',' << q.X() << ',' << q.Y() << ',' << q.Z() << ',';
      WriteVec(q.Euler());
      WriteVec(velocity);
      WriteVec(omega);
      WriteVec(acceleration);
      trace << thrust << ',';
      WriteVec(torque);
      trace << spinRate << '\n';
      if (info.iterations % 20 == 0)
        trace.flush();
    }
    for (const auto id : collisionIds)
    {
      const auto component = ecm.Component<sim::components::ContactSensorData>(id);
      if (!component)
        continue;
      for (const auto &pair : component->Data().contact())
        contactLog << t << ',' << pair.collision1().name() << ',' << pair.collision2().name() << std::endl;
    }
    if (info.iterations % 5 != 0)
      return;
    Odometry state;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    state.mutable_header()->mutable_stamp()->set_sec(ns / 1000000000);
    state.mutable_header()->mutable_stamp()->set_nsec(ns % 1000000000);
    AddFrame(state, "frame_id", "world");
    AddFrame(state, "child_frame_id", role + "/body");
    Encode(pose.Pos(), state.mutable_pose()->mutable_position());
    auto *orientation = state.mutable_pose()->mutable_orientation();
    orientation->set_w(q.W());
    orientation->set_x(q.X());
    orientation->set_y(q.Y());
    orientation->set_z(q.Z());
    Encode(q.RotateVectorReverse(velocity), state.mutable_twist()->mutable_linear());
    Encode(q.RotateVectorReverse(omega), state.mutable_twist()->mutable_angular());
    statePub.Publish(state);
    if (info.iterations % 20 == 0)
    {
      ignition::msgs::StringMsg token;
      token.set_data(commandEpoch);
      epochPub.Publish(token);
    }
  }

private:
  template<class Duration>
  static double Seconds(Duration d)
  {
    return std::chrono::duration<double>(d).count();
  }

  static Vec Limit(Vec v, double xy, double z)
  {
    const double n = std::hypot(v.X(), v.Y());
    if (n > xy)
    {
      v.X() *= xy / n;
      v.Y() *= xy / n;
    }
    v.Z() = std::clamp(v.Z(), -z, z);
    return v;
  }

  static void Encode(const Vec &v, ignition::msgs::Vector3d *message)
  {
    message->set_x(v.X());
    message->set_y(v.Y());
    message->set_z(v.Z());
  }

  static void AddFrame(Odometry &message, const std::string &key, const std::string &frame)
  {
    auto *field = message.mutable_header()->add_data();
    field->set_key(key);
    field->add_value(frame);
  }

  void WriteVec(const Vec &v)
  {
    trace << v.X() << ',' << v.Y() << ',' << v.Z() << ',';
  }

  void LoadCommands(const std::string &path)
  {
    // CSV 使用五个实数列；拒绝无序、非有限或破损输入，避免带错轨迹运行。
    std::ifstream input(path);
    std::string row;
    if (!std::getline(input, row))
      throw std::runtime_error("missing commands: " + path);
    for (double previous = -1; std::getline(input, row);)
    {
      std::replace(row.begin(), row.end(), ',', ' ');
      std::istringstream fields(row);
      double t, x, y, z, yaw;
      if (!(fields >> t >> x >> y >> z >> yaw) || !std::isfinite(t) ||
          !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
          !std::isfinite(yaw) || t <= previous || t < 0)
        throw std::runtime_error("invalid command row: " + row);
      script.push_back({t, {x, y, z}, yaw});
      previous = t;
    }
  }

  void LoadPath(const std::string &filename, std::vector<ReferencePoint> &points)
  {
    // 以真实仿真秒为索引，所有位置、速度、航向均在 ENU 中定义。
    std::ifstream input(filename);
    std::string line;
    std::getline(input, line);
    for (double previous = -1; std::getline(input, line);)
    {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream values(line);
      std::array<double, 8> item;
      for (auto &number : item)
        if (!(values >> number) || !std::isfinite(number))
          throw std::runtime_error("bad reference sample " + filename);
      if (item[0] <= previous || item[0] < 0)
        throw std::runtime_error("unsorted reference " + filename);
      points.push_back({item[0], {item[1],item[2],item[3]}, {item[4],item[5],item[6]}, item[7]});
      previous = item[0];
    }
    if (points.size() < 2 || points.front().time != 0.0)
      throw std::runtime_error("missing reference samples " + filename);
  }

  ReferencePoint PathAt(const std::vector<ReferencePoint> &points, double time) const
  {
    // 共享有序秒表插值，航向按最短弧跨过 ±π。
    const auto next = std::upper_bound(points.begin(), points.end(), time,
        [](double t, const ReferencePoint &p) { return t < p.time; });
    const auto &b = next == points.end() ? points.back() : *next;
    const auto &a = next == points.end() ? points[points.size()-2] : *(next-1);
    const auto u = std::clamp((time-a.time)/(b.time-a.time), 0.0, 1.0);
    return {time, a.position+(b.position-a.position)*u, a.velocity+(b.velocity-a.velocity)*u,
            a.yaw+std::remainder(b.yaw-a.yaw, 2*std::acos(-1))*u};
  }

  void FollowPath(double time, const Vec &position, double yaw,
                  const sim::EntityComponentManager &ecm)
  {
    // 超出跟踪误差带即缩回前探距离，持续从同一步的 L 真值重新定位 H。
    auto target = PathAt(path, time);
    source = "reference";
    if (!leaderPath.empty())
    {
      if (leaderBody == sim::kNullEntity)
      {
        const auto entity = ecm.EntityByComponents(sim::components::Model(),
                                                    sim::components::Name(leaderName));
        if (entity == sim::kNullEntity)
          throw std::runtime_error("cooperation leader model is missing: " + leaderName);
        leaderBody = sim::Model(entity).LinkByName(ecm, "body");
      }
      auto actual = sim::worldPose(leaderBody, ecm).Pos();
      auto planned = PathAt(leaderPath, time).position;
      actual.Z(0);
      planned.Z(0);
      const auto error = (actual-planned).Length();
      const auto recall = std::clamp((error-.85)/3.0, 0.0, 1.0);
      if (recall > 0)
      {
        auto offset = Vec(target.position.X(), target.position.Y(), 0) - planned;
        auto adjusted = actual + Limit(offset*(1.0-recall), 28.0, 0.0);
        target.position.X(target.position.X()*(1.0-recall)+adjusted.X()*recall);
        target.position.Y(target.position.Y()*(1.0-recall)+adjusted.Y()*recall);
        target.velocity.X(target.velocity.X()*(1.0-recall));
        target.velocity.Y(target.velocity.Y()*(1.0-recall));
        source = "leader_recall";
      }
    }

    // 仍由 A08 限幅器对调位与回防加速度做连续约束。
    const auto wrap = [](double angle) { return std::remainder(angle, 2*std::acos(-1)); };
    const Quat heading(0, 0, yaw);
    const Vec corrected = target.velocity + (target.position-position)*1.25;
    command = {time, heading.RotateVectorReverse(corrected), wrap(target.yaw-targetYaw)/decisionPeriod};
  }

  void Receive(const ignition::msgs::Twist &message)
  {
    // 接口只接带仿真时间戳的实时包，过期或乱序包由下一次决策丢弃。
    if (!message.has_header() || !message.header().has_stamp())
      return;
    const auto &stamp = message.header().stamp();
    const auto &v = message.linear();
    const Command sample{stamp.sec() + stamp.nsec() * 1e-9, {v.x(), v.y(), v.z()}, message.angular().z()};
    if (sample.time < 0 || !std::isfinite(sample.velocity.X()) ||
        !std::isfinite(sample.velocity.Y()) || !std::isfinite(sample.velocity.Z()) ||
        !std::isfinite(sample.yawRate))
      return;
    std::lock_guard<std::mutex> lock(inboxMutex);
    const auto &fields = message.header().data();
    const auto key = std::find_if(fields.begin(), fields.end(), [](const auto &field) {
      return field.key() == "command_epoch";
    });
    if (key == fields.end() || key->value_size() != 1 || key->value(0) != commandEpoch)
      return;
    inbox.push_back(sample);
    if (inbox.size() > 32)
      inbox.erase(inbox.begin());
  }

  void SelectCommand(double t)
  {
    if (!script.empty())
    {
      // 开发标定脚本为冻结的外生输入，实时包不会覆盖独立验收样本。
      while (cursor < script.size() && script[cursor].time <= t + 1e-8)
        command = script[cursor++];
      source = "script";
      return;
    }
    std::lock_guard<std::mutex> lock(inboxMutex);
    for (const auto &sample : inbox)
    {
      if (sample.time <= t + 1e-8 && t - sample.time <= ttl && sample.time > lastAccepted)
      {
        command = sample;
        lastAccepted = sample.time;
      }
    }
    inbox.clear();
    if (command.time >= 0 && t - command.time <= ttl)
      source = "live";
    else
    {
      command = {};
      source = "hold";
    }
  }

  void NewCommandEpoch()
  {
    commandEpoch = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  }

  void Reset(double t)
  {
    // Fortress 回卷由 WorldControl 处理。这里只清本地控制、时钟和遥测历史。
    std::lock_guard<std::mutex> lock(inboxMutex);
    inbox.clear();
    NewCommandEpoch();
    command = {};
    lastAccepted = -1;
    source = "hold";
    targetYaw = initialPose.Rot().Yaw();
    thrust = mass * gravity;
    reference = previousVelocity = torque = Vec::Zero;
    cursor = 0;
    nextDecision = t;
    resetPending = true;
    ++epoch;
  }

  sim::Model model{sim::kNullEntity};
  sim::Link body{sim::kNullEntity};
  ignition::math::Pose3d initialPose;
  std::array<sim::Entity, 4> rotors{};
  ignition::transport::Node transport;
  ignition::transport::Node::Publisher statePub, epochPub;
  std::mutex inboxMutex;
  std::vector<Command> inbox, script;
  std::vector<ReferencePoint> path, leaderPath;
  std::string leaderName;
  sim::Entity leaderBody{sim::kNullEntity};
  std::ofstream trace, contactLog;
  std::vector<sim::Entity> collisionIds;
  std::string role, source{"hold"}, commandEpoch;
  Command command;
  Vec reference, previousVelocity, torque, maxTorque, vehicleCenter;
  double mass{}, gravity{}, drag{}, limitXY{}, limitZ{}, slewXY{}, slewZ{};
  double maxTilt{}, maxYaw{}, maxThrust{}, latency{}, ttl{}, decisionPeriod{};
  double thrust{}, targetYaw{}, spinRate{}, previousTime{}, nextDecision{}, rotorSpinScale{};
  double lastAccepted{-1};
  std::size_t cursor{}, epoch{};
  std::uint64_t previousIteration{};
  bool resetPending{false};
};
}

IGNITION_ADD_PLUGIN(subject2::FlightSystem, ignition::gazebo::System,
                    subject2::FlightSystem::ISystemConfigure,
                    subject2::FlightSystem::ISystemPreUpdate,
                    subject2::FlightSystem::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(subject2::FlightSystem, "subject2::FlightSystem")
