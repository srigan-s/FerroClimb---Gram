#pragma once
#include <string>
namespace ferroclimb_safety {
enum class Level{NOMINAL,CAUTION,HOLD,RECOVERY,EMERGENCY_STOP};
struct Inputs{bool estimate_valid{true};double sensor_age{};double command_age{};double heartbeat_age{};double margin{.1};int reliable_feet{6};double max_utilization{};bool slip{};double tilt{};bool joint_limit_violation{};};
struct Decision{Level level;std::string reason;double speed_scale;};
Decision evaluate(const Inputs&i);
}
