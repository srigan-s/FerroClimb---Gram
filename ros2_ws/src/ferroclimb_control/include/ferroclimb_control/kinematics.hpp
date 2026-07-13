#pragma once
#include <Eigen/Core>
#include <optional>

namespace ferroclimb_control {
struct JointTargets { double coxa_yaw{}; double femur_pitch{}; double tibia_pitch{}; };
struct LegGeometry { double coxa{0.07}; double femur{0.16}; double tibia{0.215}; };
struct JointLimits {
  Eigen::Vector3d lower{-1.57, -1.40, -2.60};
  Eigen::Vector3d upper{1.57, 1.40, 0.0};
};
std::optional<JointTargets> solveLegIK(const Eigen::Vector3d & target_in_leg_frame,
                                      const LegGeometry & geometry = {},
                                      const JointLimits & limits = {});
Eigen::Vector3d forwardKinematics(const JointTargets & joints,
                                 const LegGeometry & geometry = {});
}  // namespace ferroclimb_control
