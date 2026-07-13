#include <chrono>
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "ferroclimb_interfaces/msg/stability_state.hpp"
#include "ferroclimb_interfaces/msg/mission_state.hpp"
#include "ferroclimb_interfaces/msg/safety_state.hpp"
#include "ferroclimb_control/gait_fsm.hpp"

using namespace std::chrono_literals;
namespace ferroclimb_control {
class GaitController : public rclcpp::Node {
 public:
  GaitController():Node("gait_controller"){
    gait_pub_=create_publisher<std_msgs::msg::String>("gait/state",10);
    transition_pub_=create_publisher<std_msgs::msg::String>("gait/transition_state",10);
    command_pub_=create_publisher<trajectory_msgs::msg::JointTrajectory>("joint_trajectory_controller/joint_trajectory",10);
    stability_sub_=create_subscription<ferroclimb_interfaces::msg::StabilityState>("stability/state",10,[this](ferroclimb_interfaces::msg::StabilityState::SharedPtr m){stable_=m->stable;reliable_=m->attached_feet.size();});
    mission_sub_=create_subscription<ferroclimb_interfaces::msg::MissionState>("mission/state",10,[this](ferroclimb_interfaces::msg::MissionState::SharedPtr m){phase_=m->current_phase;});
    safety_sub_=create_subscription<ferroclimb_interfaces::msg::SafetyState>("safety/state",10,[this](ferroclimb_interfaces::msg::SafetyState::SharedPtr m){speed_scale_=m->speed_scale;hold_=m->level>=ferroclimb_interfaces::msg::SafetyState::HOLD;});
    timer_=create_wall_timer(100ms,[this]{update();});
    started_=now();
  }
 private:
  void update(){
    std_msgs::msg::String mode;
    if(phase_=="TRANSITION_TO_WALL"){
      fsm_.update({static_cast<int>(reliable_),stable_,true,false,0.1});
      mode.data="TRANSITION";
    }else if(phase_=="CLIMB"||phase_=="CONTINUE_CLIMB") mode.data="CLIMB";
    else if(phase_=="RECOVER") mode.data="RECOVERY";
    else if(phase_=="WALK_TO_WALL") mode.data="TRIPOD";
    else mode.data="STAND";
    gait_pub_->publish(mode);std_msgs::msg::String transition;transition.data=TransitionFsm::name(fsm_.stage());transition_pub_->publish(transition);publishJoints(mode.data);
  }
  void publishJoints(const std::string &mode){
    static const std::vector<std::string> legs={"front_left","middle_left","rear_left","front_right","middle_right","rear_right"};
    trajectory_msgs::msg::JointTrajectory command;command.header.stamp=now();
    trajectory_msgs::msg::JointTrajectoryPoint point;const double t=(now()-started_).seconds();
    for(size_t i=0;i<legs.size();++i){const auto&leg=legs[i];command.joint_names.push_back(leg+"_coxa_joint");command.joint_names.push_back(leg+"_femur_joint");command.joint_names.push_back(leg+"_tibia_joint");
      double phase=t*3.141592653589793*speed_scale_+(i%2?3.141592653589793:0.0);double drive=0.0,lift=0.0;
      if(!hold_&&(mode=="TRIPOD"||mode=="CLIMB")){drive=.20*std::sin(phase);lift=std::max(0.0,std::sin(phase))*.20;}
      if(mode=="CLIMB")drive*=.5;
      point.positions.push_back(drive);point.positions.push_back(.75-lift);point.positions.push_back(-.25+lift*.4);
    }
    point.time_from_start=rclcpp::Duration::from_seconds(.18);command.points.push_back(point);command_pub_->publish(command);
  }
  TransitionFsm fsm_; bool stable_{false},hold_{false};size_t reliable_{0};double speed_scale_{1.0};std::string phase_{"INITIALIZE"};rclcpp::Time started_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gait_pub_,transition_pub_;
  rclcpp::Subscription<ferroclimb_interfaces::msg::StabilityState>::SharedPtr stability_sub_;
  rclcpp::Subscription<ferroclimb_interfaces::msg::MissionState>::SharedPtr mission_sub_;
  rclcpp::Subscription<ferroclimb_interfaces::msg::SafetyState>::SharedPtr safety_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr command_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace ferroclimb_control
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<ferroclimb_control::GaitController>());rclcpp::shutdown();return 0;}
