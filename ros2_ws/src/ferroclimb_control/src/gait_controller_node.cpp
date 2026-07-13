#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "ferroclimb_interfaces/msg/foot_adhesion_state_array.hpp"
#include "ferroclimb_interfaces/msg/mission_state.hpp"
#include "ferroclimb_interfaces/msg/safety_state.hpp"
#include "ferroclimb_control/gait_fsm.hpp"
#include "ferroclimb_control/kinematics.hpp"

namespace ferroclimb_control {

constexpr double kPi = 3.14159265358979323846;

using namespace std::chrono_literals;

struct LegSpec {
  const char *name;
  double mount_x;
  double mount_y;
  double mount_yaw;
  int tripod;
};

constexpr std::array<LegSpec, 6> kLegs{{
    {"front_left", 0.19, 0.14, 0.55, 0},
    {"middle_left", 0.00, 0.14, 1.57, 1},
    {"rear_left", -0.19, 0.14, 2.59, 0},
    {"front_right", 0.19, -0.14, -0.55, 1},
    {"middle_right", 0.00, -0.14, -1.57, 0},
    {"rear_right", -0.19, -0.14, -2.59, 1},
}};

double lerp(double a, double b, double p) { return a + (b - a) * p; }

double pitchFromQuaternion(const geometry_msgs::msg::Quaternion &q) {
  const double value = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
  return std::asin(value);
}

class GaitController final : public rclcpp::Node {
 public:
  GaitController() : Node("gait_controller") {
    update_rate_ = declare_parameter("update_rate", 50.0);
    body_height_ = declare_parameter("body_height", 0.185);
    nominal_reach_ = declare_parameter("nominal_reach", 0.34);
    stride_length_ = declare_parameter("stride_length", 0.10);
    swing_height_ = declare_parameter("swing_height", 0.055);
    step_period_ = declare_parameter("step_period", 0.85);
    wall_x_ = declare_parameter("wall_x", 2.45);

    gait_pub_ = create_publisher<std_msgs::msg::String>("gait/state", 10);
    transition_pub_ = create_publisher<std_msgs::msg::String>("gait/transition_state", 10);
    command_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "joint_trajectory_controller/joint_trajectory", 10);
    for (std::size_t i = 0; i < kLegs.size(); ++i) {
      adhesion_pubs_[i] = create_publisher<std_msgs::msg::Bool>(
          std::string("/model/ferroclimb/adhesion/") + kLegs[i].name + "/cmd", 10);
    }

    stability_sub_ = create_subscription<ferroclimb_interfaces::msg::StabilityState>(
        "stability/state", 10, [this](const auto msg) {
          reliable_ = msg->attached_feet.size();
          stable_ = msg->stable;
        });
    adhesion_sub_ = create_subscription<ferroclimb_interfaces::msg::FootAdhesionStateArray>(
        "adhesion/states", 10, [this](const auto msg) {
          active_.clear();
          for (const auto &foot : msg->feet) {
            if (foot.reliable) active_.insert(foot.foot_name);
          }
        });
    mission_sub_ = create_subscription<ferroclimb_interfaces::msg::MissionState>(
        "mission/state", 10, [this](const auto msg) {
          if (msg->current_phase != phase_) {
            phase_ = msg->current_phase;
            phase_started_ = now();
          }
          progress_ = std::clamp(static_cast<double>(msg->progress), 0.0, 1.0);
        });
    safety_sub_ = create_subscription<ferroclimb_interfaces::msg::SafetyState>(
        "safety/state", 10, [this](const auto msg) {
          speed_scale_ = std::clamp(static_cast<double>(msg->speed_scale), 0.0, 1.0);
          hold_ = msg->level >= ferroclimb_interfaces::msg::SafetyState::HOLD;
        });
    fault_sub_ = create_subscription<std_msgs::msg::String>(
        "faults/active", 10, [this](const auto msg) {
          disabled_.clear();
          for (const auto &part : split(msg->data, ',')) {
            const auto pos = part.find(':');
            const std::string name = part.substr(0, pos);
            if (!name.empty()) {
              constexpr const char *suffix = "_magnet";
              if (name.size() >= 7 && name.compare(name.size() - 7, 7, suffix) == 0)
                disabled_.insert(name.substr(0, name.size() - 7));
              else
                disabled_.insert(name);
            }
          }
        });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "ground_truth/odometry", 10, [this](const auto msg) {
          body_x_ = msg->pose.pose.position.x;
          body_pitch_ = pitchFromQuaternion(msg->pose.pose.orientation);
          have_odom_ = true;
        });

    started_ = phase_started_ = now();
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / update_rate_)),
        [this] { update(); });
  }

 private:
  static std::vector<std::string> split(const std::string &value, char delimiter) {
    std::vector<std::string> result;
    std::size_t start = 0;
    while (start <= value.size()) {
      const auto end = value.find(delimiter, start);
      result.push_back(value.substr(start, end == std::string::npos ? end : end - start));
      if (end == std::string::npos) break;
      start = end + 1;
    }
    return result;
  }

  double elapsed() const { return (now() - phase_started_).seconds(); }

  Eigen::Vector3d bodyTarget(const LegSpec &leg, double x_offset, double lift) const {
    return {nominal_reach_ * std::cos(leg.mount_yaw) + x_offset,
            nominal_reach_ * std::sin(leg.mount_yaw), -body_height_ + lift};
  }

  std::optional<JointTargets> targetToJoints(const LegSpec &leg, const Eigen::Vector3d &body_target) {
    const double c = std::cos(leg.mount_yaw);
    const double s = std::sin(leg.mount_yaw);
    const Eigen::Vector3d local{
        c * body_target.x() + s * body_target.y(),
        -s * body_target.x() + c * body_target.y(), body_target.z()};
    return solveLegIK(local);
  }

  void floorTripod(std::array<Eigen::Vector3d, 6> &targets, std::array<bool, 6> &attach) const {
    const double phase = std::fmod(elapsed() * speed_scale_ / step_period_, 1.0);
    for (std::size_t i = 0; i < kLegs.size(); ++i) {
      const double leg_phase = std::fmod(phase + (kLegs[i].tripod ? 0.5 : 0.0), 1.0);
      if (leg_phase < 0.5) {
        const double p = quinticBlend(leg_phase * 2.0);
        targets[i] = bodyTarget(kLegs[i], lerp(-stride_length_ / 2.0, stride_length_ / 2.0, p),
                                swing_height_ * std::sin(kPi * leg_phase * 2.0));
        attach[i] = false;
      } else {
        const double p = quinticBlend((leg_phase - 0.5) * 2.0);
        targets[i] = bodyTarget(kLegs[i], lerp(stride_length_ / 2.0, -stride_length_ / 2.0, p), 0.0);
        attach[i] = true;
      }
    }
  }

  void wallRipple(std::array<Eigen::Vector3d, 6> &targets, std::array<bool, 6> &attach) const {
    const double cycle = 6.0 * step_period_;
    const double phase = std::fmod(elapsed() * speed_scale_ / cycle, 1.0);
    for (std::size_t i = 0; i < kLegs.size(); ++i) {
      const double leg_phase = std::fmod(phase + (6.0 - static_cast<double>(i)) / 6.0, 1.0);
      if (leg_phase < 1.0 / 6.0) {
        const double p = quinticBlend(leg_phase * 6.0);
        targets[i] = bodyTarget(kLegs[i], lerp(-stride_length_ / 2.0, stride_length_ / 2.0, p),
                                swing_height_ * std::sin(kPi * leg_phase * 6.0));
        attach[i] = false;
      } else {
        const double p = quinticBlend((leg_phase - 1.0 / 6.0) * 6.0 / 5.0);
        targets[i] = bodyTarget(kLegs[i], lerp(stride_length_ / 2.0, -stride_length_ / 2.0, p), 0.0);
        attach[i] = true;
      }
    }
  }

  void transition(std::array<Eigen::Vector3d, 6> &targets, std::array<bool, 6> &attach) const {
    const double p = progress_;
    for (std::size_t i = 0; i < kLegs.size(); ++i) {
      targets[i] = bodyTarget(kLegs[i], 0.0, 0.0);
      attach[i] = true;
    }
    const double front_p = std::clamp((p - 0.05) / 0.25, 0.0, 1.0);
    const double rotate_p = quinticBlend(std::clamp((p - 0.25) / 0.55, 0.0, 1.0));
    for (std::size_t i : {std::size_t(0), std::size_t(3)}) {
      const double gap = std::clamp(wall_x_ - (body_x_ + kLegs[i].mount_x) - 0.028, 0.28, 0.40);
      const Eigen::Vector3d wall_target{gap, nominal_reach_ * std::sin(kLegs[i].mount_yaw), 0.0};
      const Eigen::Vector3d final_target = bodyTarget(kLegs[i], 0.0, 0.0);
      if (p < 0.30) {
        targets[i] = bodyTarget(kLegs[i], 0.0, 0.0) * (1.0 - quinticBlend(front_p)) + wall_target * quinticBlend(front_p);
        attach[i] = p > 0.15;
      } else {
        targets[i] = wall_target * (1.0 - rotate_p) + final_target * rotate_p;
        attach[i] = true;
      }
    }
    if (p > 0.68) {
      for (std::size_t i = 1; i < kLegs.size(); ++i) attach[i] = true;
    }
  }

  void update() {
    std::array<Eigen::Vector3d, 6> targets;
    std::array<bool, 6> attach{};
    std::string mode = "STAND";
    std::string transition_state = "APPROACH_WALL";

    const bool wall_phase = phase_ == "CLIMB" || phase_ == "INJECT_TEST_FAILURE" ||
                            phase_ == "RECOVER" || phase_ == "CONTINUE_CLIMB" ||
                            phase_ == "MISSION_COMPLETE";
    if (phase_ == "WALK_TO_WALL" && !hold_) {
      floorTripod(targets, attach);
      mode = "TRIPOD";
    } else if (phase_ == "TRANSITION_TO_WALL") {
      transition(targets, attach);
      mode = "TRANSITION";
      transition_state = progress_ < 0.25 ? "PLACE_FRONT_FEET" : progress_ < 0.75 ? "ROTATE_BODY" : "TRANSFER_SUPPORT";
    } else if (wall_phase && !hold_ && (active_.size() >= 4 || phase_ == "RECOVER")) {
      wallRipple(targets, attach);
      mode = "CLIMB_RIPPLE";
    } else {
      for (std::size_t i = 0; i < kLegs.size(); ++i) {
        targets[i] = bodyTarget(kLegs[i], 0.0, 0.0);
        attach[i] = !disabled_.count(kLegs[i].name);
      }
      mode = wall_phase ? "WALL_STAND" : "STAND";
    }

    publishAdhesion(attach);
    publishJoints(targets);
    std_msgs::msg::String gait;
    gait.data = mode;
    gait_pub_->publish(gait);
    std_msgs::msg::String transition_msg;
    transition_msg.data = transition_state;
    transition_pub_->publish(transition_msg);
  }

  void publishAdhesion(const std::array<bool, 6> &attach) {
    for (std::size_t i = 0; i < kLegs.size(); ++i) {
      std_msgs::msg::Bool msg;
      msg.data = attach[i] && !disabled_.count(kLegs[i].name);
      adhesion_pubs_[i]->publish(msg);
    }
  }

  void publishJoints(const std::array<Eigen::Vector3d, 6> &targets) {
    trajectory_msgs::msg::JointTrajectory command;
    command.header.stamp = now();
    trajectory_msgs::msg::JointTrajectoryPoint point;
    for (std::size_t i = 0; i < kLegs.size(); ++i) {
      const auto solved = targetToJoints(kLegs[i], targets[i]);
      const JointTargets q = solved.value_or(JointTargets{0.0, 1.18, -1.0});
      command.joint_names.emplace_back(std::string(kLegs[i].name) + "_coxa_joint");
      command.joint_names.emplace_back(std::string(kLegs[i].name) + "_femur_joint");
      command.joint_names.emplace_back(std::string(kLegs[i].name) + "_tibia_joint");
      point.positions.insert(point.positions.end(), {q.coxa_yaw, q.femur_pitch, q.tibia_pitch});
    }
    point.time_from_start = rclcpp::Duration::from_seconds(0.16);
    command.points.push_back(point);
    command_pub_->publish(command);
  }

  double update_rate_{50.0}, body_height_{0.185}, nominal_reach_{0.34};
  double stride_length_{0.10}, swing_height_{0.055}, step_period_{0.85}, wall_x_{2.45};
  double progress_{0.0}, speed_scale_{1.0}, body_x_{1.15}, body_pitch_{0.0};
  bool stable_{false}, hold_{false}, have_odom_{false};
  std::size_t reliable_{0};
  std::string phase_{"INITIALIZE"};
  rclcpp::Time started_, phase_started_;
  std::set<std::string> active_, disabled_;
  std::array<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr, 6> adhesion_pubs_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gait_pub_, transition_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr command_pub_;
  rclcpp::Subscription<ferroclimb_interfaces::msg::StabilityState>::SharedPtr stability_sub_;
  rclcpp::Subscription<ferroclimb_interfaces::msg::FootAdhesionStateArray>::SharedPtr adhesion_sub_;
  rclcpp::Subscription<ferroclimb_interfaces::msg::MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<ferroclimb_interfaces::msg::SafetyState>::SharedPtr safety_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ferroclimb_control

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ferroclimb_control::GaitController>());
  rclcpp::shutdown();
  return 0;
}
