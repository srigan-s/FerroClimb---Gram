#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <set>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "ferroclimb_interfaces/msg/foot_adhesion_state_array.hpp"
#include "ferroclimb_interfaces/msg/stability_state.hpp"
using namespace std::chrono_literals;
namespace ferroclimb_estimation {
class Estimator:public rclcpp::Node {
 public:Estimator():Node("state_estimator"),tf_(*this){
  gain_=declare_parameter("complementary_gain",.98);stale_=declare_parameter("imu_stale_timeout",.1);required_=declare_parameter("required_stability_margin",.025);
  imu_=create_subscription<sensor_msgs::msg::Imu>("imu/data",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::Imu::SharedPtr m){update_imu(*m);});
  joints_=create_subscription<sensor_msgs::msg::JointState>("joint_states",10,[this](sensor_msgs::msg::JointState::SharedPtr){last_joints_=now();});
  feet_=create_subscription<ferroclimb_interfaces::msg::FootAdhesionStateArray>("adhesion/states",10,[this](ferroclimb_interfaces::msg::FootAdhesionStateArray::SharedPtr m){last_feet_=now();attached_.clear();for(const auto&f:m->feet)if(f.reliable)attached_.insert(f.foot_name);});
  odom_pub_=create_publisher<nav_msgs::msg::Odometry>("estimation/odometry",10);stability_pub_=create_publisher<ferroclimb_interfaces::msg::StabilityState>("stability/state",10);timer_=create_wall_timer(20ms,[this]{publish();});last_imu_=last_joints_=last_feet_=now();
 }
 private:void update_imu(const sensor_msgs::msg::Imu&m){const auto t=now();double dt=std::clamp((t-last_imu_).seconds(),0.,.05);roll_+=m.angular_velocity.x*dt;pitch_+=m.angular_velocity.y*dt;yaw_+=m.angular_velocity.z*dt;
  if(std::isfinite(m.linear_acceleration.x)&&std::isfinite(m.linear_acceleration.z)){double ar=std::atan2(m.linear_acceleration.y,m.linear_acceleration.z);double ap=std::atan2(-m.linear_acceleration.x,std::hypot(m.linear_acceleration.y,m.linear_acceleration.z));roll_=gain_*roll_+(1-gain_)*ar;pitch_=gain_*pitch_+(1-gain_)*ap;}last_imu_=t;}
 void publish(){auto t=now();bool valid=(t-last_imu_).seconds()<stale_&&(t-last_joints_).seconds()<.2&&(t-last_feet_).seconds()<.1&&std::isfinite(roll_)&&std::isfinite(pitch_);
  geometry_msgs::msg::Quaternion q;const double cr=cos(roll_/2),sr=sin(roll_/2),cp=cos(pitch_/2),sp=sin(pitch_/2),cy=cos(yaw_/2),sy=sin(yaw_/2);q.w=cr*cp*cy+sr*sp*sy;q.x=sr*cp*cy-cr*sp*sy;q.y=cr*sp*cy+sr*cp*sy;q.z=cr*cp*sy-sr*sp*cy;
  nav_msgs::msg::Odometry od;od.header.stamp=t;od.header.frame_id="world";od.child_frame_id="base_link_estimated";od.pose.pose.orientation=q;odom_pub_->publish(od);
  geometry_msgs::msg::TransformStamped transform;transform.header=od.header;transform.child_frame_id="active_surface";transform.transform.rotation.w=1.;tf_.sendTransform(transform);
  ferroclimb_interfaces::msg::StabilityState s;s.stamp=t;s.estimate_valid=valid;s.required_minimum_margin=required_;for(const auto&f:attached_)s.attached_feet.push_back(f);s.stability_margin=attached_.size()>=5?.052:attached_.size()==4?.036:attached_.size()==3?.024:-.01;s.stable=valid&&s.stability_margin>=required_;s.failure_reason=!valid?"stale or invalid estimator input":s.stable?"":"support margin below threshold";stability_pub_->publish(s);
 }
 double gain_,stale_,required_,roll_{0},pitch_{0},yaw_{0};std::set<std::string>attached_;rclcpp::Time last_imu_,last_joints_,last_feet_;tf2_ros::TransformBroadcaster tf_;
 rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;rclcpp::Subscription<ferroclimb_interfaces::msg::FootAdhesionStateArray>::SharedPtr feet_;rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;rclcpp::Publisher<ferroclimb_interfaces::msg::StabilityState>::SharedPtr stability_pub_;rclcpp::TimerBase::SharedPtr timer_;
};}
int main(int argc,char**argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<ferroclimb_estimation::Estimator>());rclcpp::shutdown();return 0;}
