// A09 标定夹具。只将 A06 行人与车辆曲线采样绑定到仿真物理时钟。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/Register.hh>

namespace subject2
{
namespace sim = ignition::gazebo;
class TrafficFixture final : public sim::System,
                             public sim::ISystemConfigure,
                             public sim::ISystemPreUpdate
{
  struct Sample
  {
    double time;
    ignition::math::Vector3d xyz;
    double yaw;
  };

public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &, sim::EventManager &) override
  {
    // 同一 CSV 曲线可在有界面和无头环境中重放，时间是仿真秒。
    model = sim::Model(entity);
    const auto source = sdf->Get<std::string>("trajectory");
    auto path = std::filesystem::path(source);
    // A12 的冻结世界以 Gazebo 资源根引用 CSV，可脱离原打包机器加载。
    constexpr auto modelPrefix = "model://";
    if (source.rfind(modelPrefix, 0) == 0)
    {
      const auto local = source.substr(std::char_traits<char>::length(modelPrefix));
      for (const auto &root : sim::resourcePaths())
      {
        const auto candidate = std::filesystem::path(root) / local;
        if (std::filesystem::is_regular_file(candidate))
        {
          path = candidate;
          break;
        }
      }
    }
    std::ifstream stream(path);
    if (!stream)
      throw std::runtime_error("unable to open traffic trajectory " + source);
    std::string row;
    std::getline(stream, row);
    while (std::getline(stream, row))
    {
      std::replace(row.begin(), row.end(), ',', ' ');
      std::istringstream values(row);
      Sample sample;
      double x, y, z;
      if (!(values >> sample.time >> x >> y >> z >> sample.yaw) ||
          (!samples.empty() && sample.time <= samples.back().time))
        throw std::runtime_error("invalid traffic trajectory " + source);
      sample.xyz.Set(x, y, z);
      samples.push_back(sample);
    }
    if (samples.size() < 2)
      throw std::runtime_error("empty traffic trajectory " + source);
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    if (info.paused || info.dt.count() <= 0)
      return;
    // 对两相邻样本插值，偏航走最短角距离。双机一直使用 A08 刚体推进。
    const auto t = std::chrono::duration<double>(info.simTime).count();
    const auto next = std::upper_bound(samples.begin(), samples.end(), t,
        [](double time, const Sample &sample) { return time < sample.time; });
    const auto b = next == samples.end() ? samples.size()-1 :
        std::max<std::size_t>(1, std::distance(samples.begin(), next));
    const auto &first = samples[b-1];
    const auto &second = samples[b];
    const auto alpha = std::clamp((t-first.time)/(second.time-first.time),0.0,1.0);
    const auto point = first.xyz + (second.xyz-first.xyz)*alpha;
    const auto yaw = first.yaw + std::remainder(second.yaw-first.yaw,2.0*std::acos(-1))*alpha;
    model.SetWorldPoseCmd(ecm, {point.X(),point.Y(),point.Z(),0,0,yaw});
  }

private:
  sim::Model model{sim::kNullEntity};
  std::vector<Sample> samples;
};
}

IGNITION_ADD_PLUGIN(subject2::TrafficFixture, ignition::gazebo::System,
                    subject2::TrafficFixture::ISystemConfigure,
                    subject2::TrafficFixture::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(subject2::TrafficFixture, "subject2::TrafficFixture")
