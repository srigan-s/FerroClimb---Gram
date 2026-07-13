#include <chrono>
#include <algorithm>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "ferroclimb_interfaces/msg/stability_state.hpp"
#include "ferroclimb_interfaces/msg/foot_adhesion_state_array.hpp"
#include "ferroclimb_interfaces/msg/safety_state.hpp"
#include "ferroclimb_interfaces/srv/reset_emergency_stop.hpp"
#include "ferroclimb_safety/safety_logic.hpp"
using namespace std::chrono_literals;
namespace ferroclimb_safety {
class Supervisor:public rclcpp::Node{public:Supervisor():Node("safety_supervisor"){
 pub_=create_publisher<ferroclimb_interfaces::msg::SafetyState>("safety/state",10);
 stability_=create_subscription<ferroclimb_interfaces::msg::StabilityState>("stability/state",10,[this](ferroclimb_interfaces::msg::StabilityState::SharedPtr m){in_.margin=m->stability_margin;in_.reliable_feet=m->attached_feet.size();in_.estimate_valid=m->estimate_valid;last_=now();});
 adhesion_=create_subscription<ferroclimb_interfaces::msg::FootAdhesionStateArray>("adhesion/states",10,[this](ferroclimb_interfaces::msg::FootAdhesionStateArray::SharedPtr m){in_.max_utilization=0;in_.slip=false;for(const auto&f:m->feet){in_.max_utilization=std::max(in_.max_utilization,f.load_utilization);in_.slip|=f.slip_detected;}});
 reset_=create_service<ferroclimb_interfaces::srv::ResetEmergencyStop>("safety/reset_emergency_stop",[this](const std::shared_ptr<ferroclimb_interfaces::srv::ResetEmergencyStop::Request>,std::shared_ptr<ferroclimb_interfaces::srv::ResetEmergencyStop::Response> res){if(evaluate(in_).level==Level::EMERGENCY_STOP){res->reset=false;res->reason="critical condition remains";}else{latched_=false;res->reset=true;res->reason="reset accepted";}});timer_=create_wall_timer(20ms,[this]{tick();});last_=now();}
private:void tick(){in_.sensor_age=(now()-last_).seconds();auto d=evaluate(in_);if(d.level==Level::EMERGENCY_STOP)latched_=true;if(latched_){d.level=Level::EMERGENCY_STOP;d.reason="latched emergency stop; explicit reset required";d.speed_scale=0;}
 ferroclimb_interfaces::msg::SafetyState m;m.stamp=now();m.level=static_cast<uint8_t>(d.level);m.reason=d.reason;m.emergency_stop_latched=latched_;m.speed_scale=d.speed_scale;pub_->publish(m);}
 Inputs in_;bool latched_{false};rclcpp::Time last_;rclcpp::Publisher<ferroclimb_interfaces::msg::SafetyState>::SharedPtr pub_;rclcpp::Subscription<ferroclimb_interfaces::msg::StabilityState>::SharedPtr stability_;rclcpp::Subscription<ferroclimb_interfaces::msg::FootAdhesionStateArray>::SharedPtr adhesion_;rclcpp::Service<ferroclimb_interfaces::srv::ResetEmergencyStop>::SharedPtr reset_;rclcpp::TimerBase::SharedPtr timer_;};}
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<ferroclimb_safety::Supervisor>());rclcpp::shutdown();}
