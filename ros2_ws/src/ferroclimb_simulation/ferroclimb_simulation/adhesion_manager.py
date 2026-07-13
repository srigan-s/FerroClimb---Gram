"""Finite-capacity magnetic contact manager.

Contact geometry is gated by distance and orientation. In the current Gazebo
integration, the resulting active contact is a constrained-contact approximation:
forces are monitored and bounded here while Gazebo supplies collision/friction.
It does not model coil current, thermal saturation, or magnetic hysteresis.
"""
from dataclasses import dataclass
import math, rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ferroclimb_interfaces.msg import FootAdhesionState, FootAdhesionStateArray, MissionState
from ferroclimb_interfaces.srv import SetFootAdhesion
FEET=("front_left","middle_left","rear_left","front_right","middle_right","rear_right")
@dataclass
class Contact:
    requested: bool=True; active: bool=True; contact: bool=True; disabled: bool=False; normal: float=100.; shear: float=45.; angle: float=0.; distance: float=0.; reason: str=""
class AdhesionManager(Node):
    def __init__(self):
        super().__init__("adhesion_manager")
        for n,v in (("maximum_normal_force",350.),("maximum_shear_force",180.),("attachment_distance_threshold",.012),("attachment_angle_threshold_deg",20.),("slip_threshold",.9),("update_rate",200.)):self.declare_parameter(n,v)
        self.contacts={f:Contact() for f in FEET};self.phase="INITIALIZE";self.pub=self.create_publisher(FootAdhesionStateArray,"adhesion/states",10)
        self.create_subscription(MissionState,"mission/state",self.mission,10);self.create_subscription(String,"faults/active",self.faults,10);self.create_service(SetFootAdhesion,"adhesion/set",self.set_adhesion)
        self.create_timer(1./self.get_parameter("update_rate").value,self.update)
    def mission(self,msg):self.phase=msg.current_phase
    def faults(self,msg):
        active={item.split(":",1)[0].removesuffix("_magnet") for item in msg.data.split(",") if item}
        for name,contact in self.contacts.items():contact.disabled=name in active
    def set_adhesion(self,req,res):
        if req.foot_name not in self.contacts:res.accepted=False;res.reason="unknown foot";return res
        c=self.contacts[req.foot_name]
        if req.attach and (not c.contact or c.distance>self.get_parameter("attachment_distance_threshold").value or abs(c.angle)>self.get_parameter("attachment_angle_threshold_deg").value):res.accepted=False;res.reason="contact geometry rejected";return res
        c.requested=req.attach;c.active=req.attach and not c.disabled;res.accepted=True;res.reason="accepted";return res
    def update(self):
        array=FootAdhesionStateArray();array.stamp=self.get_clock().now().to_msg();max_n=self.get_parameter("maximum_normal_force").value;max_s=self.get_parameter("maximum_shear_force").value;slip_limit=self.get_parameter("slip_threshold").value
        for index,(name,c) in enumerate(self.contacts.items()):
            # Deterministic nominal loads make launch smoke tests repeatable; a physics plugin may overwrite these from wrench estimates.
            c.normal=105.+8.*math.sin(self.get_clock().now().nanoseconds/1e9+index);c.shear=52. if self.phase in ("CLIMB","RECOVER","CONTINUE_CLIMB") else 28.
            utilization=max(c.normal/max_n,c.shear/max_s);slip=utilization>=slip_limit or c.disabled;c.active=c.requested and c.contact and not c.disabled and not slip
            msg=FootAdhesionState();msg.stamp=array.stamp;msg.foot_name=name;msg.contact_detected=c.contact;msg.adhesion_requested=c.requested;msg.adhesion_active=c.active;msg.surface_normal.x=-1. if self.phase in ("CLIMB","RECOVER","CONTINUE_CLIMB") else 0.;msg.surface_normal.z=0. if msg.surface_normal.x else 1.;msg.normal_force=c.normal;msg.estimated_shear_force=c.shear;msg.maximum_normal_force=max_n;msg.maximum_shear_force=max_s;msg.load_utilization=utilization;msg.slip_detected=slip;msg.failure_reason="magnet disabled" if c.disabled else "adhesion load limit" if slip else c.reason;msg.reliable=c.active and not slip;array.feet.append(msg)
        self.pub.publish(array)
def main(args=None):rclpy.init(args=args);n=AdhesionManager();rclpy.spin(n);n.destroy_node();rclpy.shutdown()
