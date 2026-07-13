from __future__ import annotations
import rclpy
from rclpy.node import Node
from ferroclimb_interfaces.msg import MissionState
from ferroclimb_interfaces.srv import InjectFault, MissionCommand
from .core import ORDER, PHASE_DURATION, Phase

class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager");self.phase=Phase.INITIALIZE;self.started=self.get_clock().now();self.heartbeat=0;self.paused=False
        self.publisher=self.create_publisher(MissionState,"mission/state",10);self.service=self.create_service(MissionCommand,"mission/command",self.command);self.fault_client=self.create_client(InjectFault,"faults/inject")
        self.timer=self.create_timer(.05,self.update)
    def command(self,req,res):
        command=req.command.lower();res.accepted=command in ("start","pause","abort")
        if command=="pause":self.paused=True
        elif command=="start":self.paused=False
        elif command=="abort":self.phase=Phase.ABORTED
        res.state=self.phase.value;res.reason="accepted" if res.accepted else "command must be start, pause, or abort";return res
    def update(self):
        if not self.paused and self.phase in PHASE_DURATION:
            elapsed=(self.get_clock().now()-self.started).nanoseconds/1e9
            if elapsed>=PHASE_DURATION[self.phase]:
                index=ORDER.index(self.phase);self.phase=ORDER[index+1] if index+1<len(ORDER) else Phase.MISSION_COMPLETE;self.started=self.get_clock().now()
                if self.phase==Phase.INJECT_TEST_FAILURE:self.send_fault("disabled")
                elif self.phase==Phase.CONTINUE_CLIMB:self.send_fault("clear")
        msg=MissionState();msg.stamp=self.get_clock().now().to_msg();msg.current_phase=self.phase.value;msg.requested_phase=self.phase.value
        msg.progress=0.0 if self.phase not in PHASE_DURATION else min(1.0,float((self.get_clock().now()-self.started).nanoseconds/1e9/PHASE_DURATION[self.phase]));msg.status_message="paused" if self.paused else "running";self.heartbeat+=1;msg.heartbeat=self.heartbeat;self.publisher.publish(msg)
    def send_fault(self,fault_type):
        if not self.fault_client.service_is_ready():self.get_logger().warning("fault service unavailable");return
        request=InjectFault.Request();request.component="middle_right_magnet";request.fault_type=fault_type;request.duration=0.;self.fault_client.call_async(request)
def main(args=None):rclpy.init(args=args);node=MissionManager();rclpy.spin(node);node.destroy_node();rclpy.shutdown()
