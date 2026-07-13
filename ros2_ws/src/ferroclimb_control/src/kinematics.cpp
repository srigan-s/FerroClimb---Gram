#include "ferroclimb_control/kinematics.hpp"
#include <algorithm>
#include <cmath>

namespace ferroclimb_control {
namespace { bool finite(const Eigen::Vector3d &v) { return v.allFinite(); } }

std::optional<JointTargets> solveLegIK(const Eigen::Vector3d &p, const LegGeometry &g,
                                      const JointLimits &lim) {
  if (!finite(p) || g.coxa <= 0.0 || g.femur <= 0.0 || g.tibia <= 0.0) return std::nullopt;
  const double yaw = std::atan2(p.y(), p.x());
  const double radial = std::hypot(p.x(), p.y()) - g.coxa;
  const double d2 = radial * radial + p.z() * p.z();
  double c_knee = (d2 - g.femur * g.femur - g.tibia * g.tibia) / (2.0 * g.femur * g.tibia);
  if (c_knee < -1.0 - 1e-9 || c_knee > 1.0 + 1e-9) return std::nullopt;
  c_knee = std::clamp(c_knee, -1.0, 1.0);
  const double knee = -std::acos(c_knee);
  const double hip = std::atan2(-p.z(), radial) -
                     std::atan2(g.tibia * std::sin(knee), g.femur + g.tibia * std::cos(knee));
  Eigen::Vector3d q{yaw, hip, knee};
  if (!finite(q) || (q.array() < lim.lower.array()).any() || (q.array() > lim.upper.array()).any())
    return std::nullopt;
  return JointTargets{yaw, hip, knee};
}

Eigen::Vector3d forwardKinematics(const JointTargets &q, const LegGeometry &g) {
  const double radial = g.coxa + g.femur * std::cos(q.femur_pitch) +
                        g.tibia * std::cos(q.femur_pitch + q.tibia_pitch);
  const double z = -(g.femur * std::sin(q.femur_pitch) +
                     g.tibia * std::sin(q.femur_pitch + q.tibia_pitch));
  return {radial * std::cos(q.coxa_yaw), radial * std::sin(q.coxa_yaw), z};
}
}  // namespace ferroclimb_control
