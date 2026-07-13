import re, uuid, rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ferroclimb_interfaces.srv import InjectFault
VALID_TYPES={"disabled","false_negative_contact","slip","imu_delay","imu_noise","drop_messages","clear"}
COMPONENT=re.compile(r"^(front|middle|rear)_(left|right)(_magnet)?$|^imu$|^status$")
def validate(component,fault_type):
    if not COMPONENT.fullmatch(component):return False,"unknown component"
    if fault_type not in VALID_TYPES:return False,"unknown fault type"
    return True,"accepted"
class FaultInjector(Node):
    def __init__(self):
        super().__init__("fault_injector");self.active={};self.pub=self.create_publisher(String,"faults/active",10);self.srv=self.create_service(InjectFault,"faults/inject",self.inject)
    def inject(self,req,res):
        valid,reason=validate(req.component,req.fault_type);res.accepted=valid;res.reason=reason
        if valid:
            key=str(uuid.uuid4());res.fault_id=key
            if req.fault_type=="clear":self.active.pop(req.component,None)
            else:self.active[req.component]=(key,req.fault_type,req.magnitude,req.duration)
            msg=String();msg.data=",".join(f"{c}:{v[1]}" for c,v in sorted(self.active.items()));self.pub.publish(msg)
        return res
def main(args=None):rclpy.init(args=args);n=FaultInjector();rclpy.spin(n);n.destroy_node();rclpy.shutdown()
