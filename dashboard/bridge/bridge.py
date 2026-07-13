#!/usr/bin/env python3
"""Read-only ROS-to-WebSocket telemetry bridge plus validated control forwarding."""
import asyncio, json, threading
import rclpy, websockets
from rclpy.node import Node
from ferroclimb_interfaces.msg import FootAdhesionStateArray, MissionState, SafetyState, StabilityState
from ferroclimb_interfaces.srv import InjectFault, MissionCommand
class Bridge(Node):
    def __init__(self):
        super().__init__("dashboard_bridge");self.clients=set();self.snapshot={"mission":{},"safety":{},"stability":{},"feet":[]}
        self.create_subscription(MissionState,"mission/state",lambda m:self.set("mission",{"phase":m.current_phase,"progress":m.progress,"status":m.status_message}),10)
        self.create_subscription(SafetyState,"safety/state",lambda m:self.set("safety",{"level":int(m.level),"reason":m.reason,"speedScale":m.speed_scale}),10)
        self.create_subscription(StabilityState,"stability/state",lambda m:self.set("stability",{"margin":m.stability_margin,"stable":m.stable,"attached":list(m.attached_feet)}),10)
        self.create_subscription(FootAdhesionStateArray,"adhesion/states",lambda m:self.set("feet",[{"name":f.foot_name,"active":f.adhesion_active,"reliable":f.reliable,"normal":f.normal_force,"shear":f.estimated_shear_force,"utilization":f.load_utilization,"slip":f.slip_detected,"reason":f.failure_reason} for f in m.feet]),10)
        self.mission=self.create_client(MissionCommand,"mission/command");self.fault=self.create_client(InjectFault,"faults/inject")
    def set(self,key,value):self.snapshot[key]=value
    async def handler(self,ws):
        self.clients.add(ws)
        try:
            while True:
                await ws.send(json.dumps(self.snapshot));
                try:message=await asyncio.wait_for(ws.recv(),.1);self.control(json.loads(message))
                except asyncio.TimeoutError:pass
        finally:self.clients.discard(ws)
    def control(self,data):
        action=data.get("action","")
        if action in ("start","pause","abort"):
            req=MissionCommand.Request();req.command=action;self.mission.call_async(req)
        elif action=="inject_failure" and data.get("foot") in ("front_left","middle_left","rear_left","front_right","middle_right","rear_right"):
            req=InjectFault.Request();req.component=data["foot"]+"_magnet";req.fault_type="disabled";self.fault.call_async(req)
async def serve(node):
    async with websockets.serve(node.handler,"127.0.0.1",8765):await asyncio.Future()
def main():
    rclpy.init();node=Bridge();threading.Thread(target=rclpy.spin,args=(node,),daemon=True).start()
    try:asyncio.run(serve(node))
    finally:node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
