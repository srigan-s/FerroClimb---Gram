#include "ferroclimb_safety/safety_logic.hpp"
namespace ferroclimb_safety {
Decision evaluate(const Inputs&i){
 if(i.sensor_age>.5||i.heartbeat_age>1.0||i.tilt>1.25||i.joint_limit_violation)return{Level::EMERGENCY_STOP,"critical stale data, tilt, or joint limit",0};
 if(!i.estimate_valid||i.command_age>.25||i.reliable_feet<3)return{Level::HOLD,"invalid estimate, stale command, or insufficient support",0};
 if(i.slip||i.margin<.02)return{Level::RECOVERY,"slip or unsafe stability margin",0};
 if(i.margin<.035||i.max_utilization>.80)return{Level::CAUTION,"reduced stability or adhesion reserve",.4};
 return{Level::NOMINAL,"all monitored limits nominal",1.0};
}}
