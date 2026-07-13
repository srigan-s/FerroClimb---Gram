#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace ferroclimb_gz_plugins {

namespace {
constexpr std::array<const char *, 6> kFootNames{
    "front_left", "middle_left", "rear_left",
    "front_right", "middle_right", "rear_right"};
}

class MagneticAdhesionSystem final : public gz::sim::System,
                                     public gz::sim::ISystemConfigure,
                                     public gz::sim::ISystemPreUpdate {
 public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm,
                 gz::sim::EventManager &) override {
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm)) {
      gzerr << "MagneticAdhesionSystem must be attached to a model.\n";
      return;
    }

    model_name_ = model_.Name(ecm);
    if (model_name_.empty()) {
      model_name_ = "ferroclimb";
    }
    floor_height_ = sdf->Get<double>("floor_height", 0.05).first;
    wall_x_ = sdf->Get<double>("wall_x", 2.45).first;
    foot_radius_ = sdf->Get<double>("foot_radius", 0.028).first;
    capture_distance_ = sdf->Get<double>("capture_distance", 0.065).first;
    floor_force_ = sdf->Get<double>("floor_force", 45.0).first;
    wall_force_ = sdf->Get<double>("wall_force", 210.0).first;

    for (std::size_t i = 0; i < feet_.size(); ++i) {
      auto &foot = feet_[i];
      foot.name = kFootNames[i];
      foot.requested.store(true);
      const std::string root = "/model/" + model_name_ + "/adhesion/" + foot.name;
      node_.Subscribe<gz::msgs::Boolean>(root + "/cmd",
        std::function<void(const gz::msgs::Boolean &)>([this, i](const gz::msgs::Boolean &message) {
        feet_[i].requested.store(message.data());
      }));
      foot.active_publisher = node_.Advertise<gz::msgs::Boolean>(root + "/active");
    }

    gzmsg << "FerroClimb magnetic adhesion active on model [" << model_name_
          << "]; only foot-normal forces are applied.\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || !model_.Valid(ecm)) {
      return;
    }

    const double floor_center_z = floor_height_ + foot_radius_;
    const double wall_center_x = wall_x_ - foot_radius_;
    for (auto &foot : feet_) {
      if (!foot.link.has_value()) {
        const auto entity = model_.LinkByName(ecm, foot.name + "_foot");
        if (entity == gz::sim::kNullEntity) {
          continue;
        }
        foot.link.emplace(entity);
      }

      const auto pose = gz::sim::worldPose(foot.link->Entity(), ecm);
      const double floor_gap = std::abs(pose.Pos().Z() - floor_center_z);
      const double wall_gap = std::abs(pose.Pos().X() - wall_center_x);
      const bool requested = foot.requested.load();
      bool active = false;

      if (requested && wall_gap <= capture_distance_ &&
          (wall_gap < floor_gap || pose.Pos().Z() > floor_height_ + 0.08)) {
        foot.link->AddWorldForce(ecm, gz::math::Vector3d(wall_force_, 0.0, 0.0));
        active = wall_gap <= capture_distance_ * 0.75;
      } else if (requested && floor_gap <= capture_distance_) {
        foot.link->AddWorldForce(ecm, gz::math::Vector3d(0.0, 0.0, -floor_force_));
        active = floor_gap <= capture_distance_ * 0.75;
      }
      foot.active.store(active);
    }

    if (info.simTime - last_publish_time_ >= std::chrono::milliseconds(50)) {
      for (auto &foot : feet_) {
        gz::msgs::Boolean state;
        state.set_data(foot.active.load());
        foot.active_publisher.Publish(state);
      }
      last_publish_time_ = info.simTime;
    }
  }

 private:
  struct Foot {
    std::string name;
    std::atomic<bool> requested{true};
    std::atomic<bool> active{false};
    std::optional<gz::sim::Link> link;
    gz::transport::Node::Publisher active_publisher;
  };

  gz::sim::Model model_{gz::sim::kNullEntity};
  std::string model_name_{"ferroclimb"};
  std::array<Foot, 6> feet_;
  gz::transport::Node node_;
  std::chrono::steady_clock::duration last_publish_time_{0};
  double floor_height_{0.05};
  double wall_x_{2.45};
  double foot_radius_{0.028};
  double capture_distance_{0.065};
  double floor_force_{45.0};
  double wall_force_{210.0};
};

}  // namespace ferroclimb_gz_plugins

GZ_ADD_PLUGIN(ferroclimb_gz_plugins::MagneticAdhesionSystem,
              gz::sim::System,
              ferroclimb_gz_plugins::MagneticAdhesionSystem::ISystemConfigure,
              ferroclimb_gz_plugins::MagneticAdhesionSystem::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(ferroclimb_gz_plugins::MagneticAdhesionSystem,
                    "ferroclimb::MagneticAdhesionSystem")
