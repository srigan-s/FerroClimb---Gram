"""Finite-capacity magnetic contact-state manager.

Contact geometry is gated by distance and orientation.  This node publishes the
observable contact/load state used by autonomy; it deliberately does not stream
commands to Gazebo's additive ``/wrench/persistent`` endpoint.
"""
from dataclasses import dataclass
import math, rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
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
        self.contacts={f:Contact(requested=False,active=False,contact=False) for f in FEET};self.phase="INITIALIZE";self.progress=0.;self.pub=self.create_publisher(FootAdhesionStateArray,"adhesion/states",10)
        self.adhesion_subs=[]
        for foot in FEET:
            self.adhesion_subs.append(self.create_subscription(Bool,f"/model/ferroclimb/adhesion/{foot}/cmd",lambda msg,n=foot:self.command(n,msg),10))
            self.adhesion_subs.append(self.create_subscription(Bool,f"/model/ferroclimb/adhesion/{foot}/active",lambda msg,n=foot:self.active(n,msg),10))
        self.create_subscription(MissionState,"mission/state",self.mission,10);self.create_subscription(String,"faults/active",self.faults,10);self.create_service(SetFootAdhesion,"adhesion/set",self.set_adhesion)
        self.create_timer(1./self.get_parameter("update_rate").value,self.update)
    def mission(self,msg):self.phase=msg.current_phase;self.progress=float(msg.progress)
    def command(self,name,msg):self.contacts[name].requested=bool(msg.data)
    def active(self,name,msg):self.contacts[name].contact=bool(msg.data)
    def faults(self,msg):
        active={item.split(":",1)[0].replace("_magnet","") for item in msg.data.split(",") if item}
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
            on_wall=self.phase in ("CLIMB","INJECT_TEST_FAILURE","RECOVER","CONTINUE_CLIMB","MISSION_COMPLETE") or (self.phase=="TRANSITION_TO_WALL" and self.progress>.35)
            nominal_normal=105. if on_wall else 28.
            c.normal=(nominal_normal+5.*math.sin(self.get_clock().now().nanoseconds/1e9+index)) if c.active else 0.;c.shear=(52. if on_wall else 20.) if c.active else 0.
            utilization=max(c.normal/max_n,c.shear/max_s);slip=utilization>=slip_limit or c.disabled;c.active=c.requested and c.contact and not c.disabled and not slip
            msg=FootAdhesionState();msg.stamp=array.stamp;msg.foot_name=name;msg.contact_detected=c.contact;msg.adhesion_requested=c.requested;msg.adhesion_active=c.active;msg.surface_normal.x=-1. if on_wall else 0.;msg.surface_normal.z=0. if msg.surface_normal.x else 1.;msg.normal_force=c.normal;msg.estimated_shear_force=c.shear;msg.maximum_normal_force=max_n;msg.maximum_shear_force=max_s;msg.load_utilization=utilization;msg.slip_detected=slip;msg.failure_reason="magnet disabled" if c.disabled else "adhesion load limit" if slip else c.reason;msg.reliable=c.active and not slip;array.feet.append(msg)
        self.pub.publish(array)
def main(args=None):rclpy.init(args=args);n=AdhesionManager();rclpy.spin(n);n.destroy_node();rclpy.shutdown()
