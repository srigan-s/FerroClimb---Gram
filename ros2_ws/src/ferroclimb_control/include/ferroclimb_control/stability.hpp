#pragma once
#include <Eigen/Core>
#include <string>
#include <vector>

namespace ferroclimb_control {
struct FootContact {
  std::string name;
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  bool attached{false}; bool contact{false}; bool slipping{false};
  double load_utilization{0.0};
};
struct SurfaceFrame {
  Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  Eigen::Vector3d tangent_x{Eigen::Vector3d::UnitX()};
  Eigen::Vector3d tangent_y{Eigen::Vector3d::UnitY()};
};
struct StabilityResult {
  bool valid{false}; bool stable{false}; double margin{-1.0};
  Eigen::Vector3d projected_com{Eigen::Vector3d::Zero()};
  std::vector<Eigen::Vector3d> support_polygon;
  std::string reason;
};
StabilityResult evaluateStability(const std::vector<FootContact> &contacts,
                                  const Eigen::Vector3d &center_of_mass,
                                  const Eigen::Vector3d &gravity,
                                  const SurfaceFrame &surface,
                                  double minimum_margin = 0.02,
                                  double maximum_utilization = 0.90);
}  // namespace ferroclimb_control
