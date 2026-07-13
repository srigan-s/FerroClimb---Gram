from datetime import datetime, timezone
import math
from pathlib import Path
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ferroclimb_interfaces.msg import FootAdhesionStateArray, MissionState, SafetyState, StabilityState
from .report import FEET, write_report
class Recorder(Node):
    def __init__(self):
        super().__init__("telemetry_recorder");default=str(Path("run_outputs")/datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"));self.declare_parameter("output_directory",default);self.out=self.get_parameter("output_directory").value;self.rows=[];self.phase="INITIALIZE";self.safety="NOMINAL";self.margin=0.;self.attached=0;self.loads={f:0. for f in FEET};self.fault="";self.start=self.get_clock().now();self.estimated=(0.,0.,0.);self.truth=None
        self.create_subscription(MissionState,"mission/state",self.on_mission,10);self.create_subscription(SafetyState,"safety/state",self.on_safety,10);self.create_subscription(StabilityState,"stability/state",self.on_stability,10);self.create_subscription(FootAdhesionStateArray,"adhesion/states",self.on_feet,10);self.create_subscription(Odometry,"estimation/odometry",self.on_estimated,10);self.create_subscription(Odometry,"ground_truth/odometry",self.on_truth,10);self.create_timer(.05,self.sample)
    def on_mission(self,m):
        self.phase=m.current_phase
        if self.phase=="MISSION_COMPLETE":self.finish()
    def on_safety(self,m):self.safety=("NOMINAL","CAUTION","HOLD","RECOVERY","EMERGENCY_STOP")[m.level]
    def on_stability(self,m):self.margin=m.stability_margin;self.attached=len(m.attached_feet)
    def on_estimated(self,m):self.estimated=(m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z)
    def on_truth(self,m):self.truth=(m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z)
    def on_feet(self,m):
        for f in m.feet:
            self.loads[f.foot_name]=f.load_utilization
            if f.failure_reason:self.fault=f"{f.foot_name}_magnet:{f.failure_reason}"
    def sample(self):
        t=(self.get_clock().now()-self.start).nanoseconds/1e9;truth=self.truth or (math.nan,math.nan,math.nan);error=math.nan if self.truth is None else sum((a-b)**2 for a,b in zip(self.estimated,truth))**.5;self.rows.append({"timestamp":round(t,4),"phase":self.phase,"safety":self.safety,"stability_margin":self.margin,"attached_feet":self.attached,"fault":self.fault,"estimated_x":self.estimated[0],"estimated_y":self.estimated[1],"estimated_z":self.estimated[2],"truth_x":truth[0],"truth_y":truth[1],"truth_z":truth[2],"estimation_error":error,**self.loads});self.fault=""
    def finish(self):
        if not self.rows:return
        report=write_report(self.rows,self.out);self.get_logger().info(f"Measured run report: {report}");self.rows=[]
def main(args=None):rclpy.init(args=args);n=Recorder();rclpy.spin(n);n.destroy_node();rclpy.shutdown()
