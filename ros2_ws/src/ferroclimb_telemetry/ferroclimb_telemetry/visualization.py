import math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from ferroclimb_interfaces.msg import FootAdhesionStateArray, StabilityState
POSITIONS={"front_left":(.28,.24,-.20),"middle_left":(0.,.30,-.20),"rear_left":(-.28,.24,-.20),"front_right":(.28,-.24,-.20),"middle_right":(0.,-.30,-.20),"rear_right":(-.28,-.24,-.20)}
class Visualization(Node):
    def __init__(self):
        super().__init__("ferroclimb_visualization");self.feet={};self.stability=None;self.foot_pub=self.create_publisher(MarkerArray,"visualization/feet",10);self.stability_pub=self.create_publisher(MarkerArray,"visualization/stability",10);self.trajectory_pub=self.create_publisher(MarkerArray,"visualization/trajectories",10);self.create_subscription(FootAdhesionStateArray,"adhesion/states",self.on_feet,10);self.create_subscription(StabilityState,"stability/state",self.on_stability,10);self.create_timer(.1,self.publish)
    def on_feet(self,m):self.feet={f.foot_name:f for f in m.feet}
    def on_stability(self,m):self.stability=m
    def marker(self,index,kind,namespace):
        m=Marker();m.header.frame_id="base_link";m.header.stamp=self.get_clock().now().to_msg();m.ns=namespace;m.id=index;m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.;return m
    def publish(self):
        feet=MarkerArray();trajectories=MarkerArray()
        for i,(name,position) in enumerate(POSITIONS.items()):
            state=self.feet.get(name);m=self.marker(i,Marker.SPHERE,"feet");m.pose.position=Point(x=position[0],y=position[1],z=position[2]);m.scale.x=m.scale.y=m.scale.z=.055;m.color.a=.95;m.color.g=1. if state and state.reliable else 0.;m.color.r=0. if state and state.reliable else 1.;m.color.b=.25;feet.markers.append(m)
            arrow=self.marker(20+i,Marker.ARROW,"loads");arrow.points=[Point(x=position[0],y=position[1],z=position[2]),Point(x=position[0],y=position[1],z=position[2]+.001*(state.normal_force if state else 0))];arrow.scale.x=.012;arrow.scale.y=.025;arrow.color.a=.8;arrow.color.b=1.;feet.markers.append(arrow)
            path=self.marker(i,Marker.LINE_STRIP,"candidate_trajectories");path.scale.x=.009;path.color.a=.6;path.color.r=.2;path.color.g=.7;path.color.b=1.;path.points=[Point(x=position[0],y=position[1],z=position[2]),Point(x=position[0]+.04,y=position[1],z=position[2]+.05),Point(x=position[0]+.08,y=position[1],z=position[2])];trajectories.markers.append(path)
        self.foot_pub.publish(feet);self.trajectory_pub.publish(trajectories)
        if not self.stability:return
        output=MarkerArray();attached=[POSITIONS[n] for n in self.stability.attached_feet if n in POSITIONS]
        if attached:
            cx=sum(p[0] for p in attached)/len(attached);cy=sum(p[1] for p in attached)/len(attached);ordered=sorted(attached,key=lambda p:math.atan2(p[1]-cy,p[0]-cx));polygon=self.marker(0,Marker.LINE_STRIP,"support_polygon");polygon.scale.x=.014;polygon.color.a=1.;polygon.color.g=1. if self.stability.stable else 0.;polygon.color.r=0. if self.stability.stable else 1.;polygon.points=[Point(x=p[0],y=p[1],z=p[2]) for p in ordered+[ordered[0]]];output.markers.append(polygon)
        com=self.marker(1,Marker.SPHERE,"com_projection");com.pose.position=Point(x=self.stability.center_of_mass_projection.x,y=self.stability.center_of_mass_projection.y,z=self.stability.center_of_mass_projection.z);com.scale.x=com.scale.y=com.scale.z=.04;com.color.a=1.;com.color.r=1.;com.color.g=.8;output.markers.append(com)
        text=self.marker(2,Marker.TEXT_VIEW_FACING,"margin");text.pose.position.z=.35;text.scale.z=.06;text.color.a=1.;text.color.g=1. if self.stability.stable else 0.;text.color.r=0. if self.stability.stable else 1.;text.text=f"margin {self.stability.stability_margin:.3f} m";output.markers.append(text);self.stability_pub.publish(output)
def main(args=None):rclpy.init(args=args);n=Visualization();rclpy.spin(n);n.destroy_node();rclpy.shutdown()
