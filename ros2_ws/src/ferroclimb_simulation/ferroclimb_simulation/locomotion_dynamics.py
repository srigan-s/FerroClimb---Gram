"""Experimental physics-level locomotion assist for the Gazebo testbed.

The detailed leg controller still supplies visible joint trajectories. This
optional simulation adapter closes a bounded PD loop around the Gazebo model
using force and torque only.
It never sets entity pose, and ground truth remains isolated from autonomy.
The default demo does not launch this node; its deterministic forward approach
is supplied once by the world SDF.  If this node is wired to Gazebo manually,
it uses the one-step wrench endpoint and never the additive persistent endpoint.
"""
from __future__ import annotations

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench
from std_msgs.msg import String

from ferroclimb_interfaces.msg import MissionState, SafetyState


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def quaternion_to_euler(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch_term = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_term)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def smoothstep(progress: float) -> float:
    p = max(0.0, min(1.0, progress))
    return p * p * (3.0 - 2.0 * p)


class LocomotionDynamics(Node):
    PRE_WALL_PHASES = {"INITIALIZE", "SELF_CHECK", "STAND", "WALK_TO_WALL"}
    WALL_PHASES = {"CLIMB", "INJECT_TEST_FAILURE", "RECOVER", "CONTINUE_CLIMB", "MISSION_COMPLETE"}

    def __init__(self) -> None:
        super().__init__("locomotion_dynamics")
        defaults = {
            "robot_mass": 27.5,
            "wall_x": 2.45,
            "approach_body_x": 2.02,
            "wall_body_x": 2.36,
            "transition_body_z": 0.55,
            "wall_pitch": -1.48,
            "climb_speed": 0.12,
            "position_kp": 180.0,
            "position_kd": 65.0,
            "vertical_kp": 220.0,
            "vertical_kd": 75.0,
            "attitude_kp": 180.0,
            "attitude_kd": 42.0,
            "maximum_force": 500.0,
            "maximum_torque": 140.0,
            "open_loop_forward_force": 280.0,
            "open_loop_wall_force": 180.0,
            "open_loop_climb_force": 340.0,
            "update_rate": 100.0,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        self.p = {name: float(self.get_parameter(name).value) for name in defaults}
        self.phase = "INITIALIZE"
        self.progress = 0.0
        self.safety_level = SafetyState.NOMINAL
        self.odom: Odometry | None = None
        self.phase_started = self.get_clock().now()
        self.climb_anchor_z: float | None = None
        self.hold_z: float | None = None
        self.publisher = self.create_publisher(
            EntityWrench, "world/ferroclimb_testbed/wrench", 10
        )
        self.status_publisher = self.create_publisher(String, "simulation/locomotion_status", 10)
        self.create_subscription(Odometry, "ground_truth/odometry", self.on_odometry, 10)
        self.create_subscription(MissionState, "mission/state", self.on_mission, 10)
        self.create_subscription(SafetyState, "safety/state", self.on_safety, 10)
        self.create_timer(1.0 / self.p["update_rate"], self.update)

    def on_odometry(self, message: Odometry) -> None:
        self.odom = message

    def on_safety(self, message: SafetyState) -> None:
        self.safety_level = message.level

    def on_mission(self, message: MissionState) -> None:
        if message.current_phase != self.phase:
            self.phase = message.current_phase
            self.phase_started = self.get_clock().now()
            self.get_logger().info(f"Locomotion phase: {self.phase}")
            if self.odom is not None:
                z = self.odom.pose.pose.position.z
                if self.phase in ("CLIMB", "CONTINUE_CLIMB"):
                    self.climb_anchor_z = z
                if self.phase in ("RECOVER", "MISSION_COMPLETE", "ABORTED"):
                    self.hold_z = z
        self.progress = float(message.progress)

    def elapsed_in_phase(self) -> float:
        return max(0.0, (self.get_clock().now() - self.phase_started).nanoseconds / 1e9)

    def update(self) -> None:
        if self.odom is None:
            self.update_open_loop()
            return
        pose = self.odom.pose.pose
        twist = self.odom.twist.twist
        roll, pitch, yaw = quaternion_to_euler(
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
        )
        fx = fy = fz = tx = ty = tz = 0.0
        if self.phase in self.PRE_WALL_PHASES:
            fx = self.p["position_kp"] * (self.p["approach_body_x"] - pose.position.x)
            fx -= self.p["position_kd"] * twist.linear.x
            fy = -self.p["position_kp"] * pose.position.y - self.p["position_kd"] * twist.linear.y
            tz = -self.p["attitude_kp"] * yaw - self.p["attitude_kd"] * twist.angular.z
        elif self.phase == "TRANSITION_TO_WALL":
            blend = smoothstep(self.progress)
            target_pitch = self.p["wall_pitch"] * blend
            target_z = max(0.28, pose.position.z) + (self.p["transition_body_z"] - max(0.28, pose.position.z)) * blend
            fx = self.p["position_kp"] * (self.p["wall_body_x"] - pose.position.x)
            fx -= self.p["position_kd"] * twist.linear.x
            fz = self.p["robot_mass"] * 9.81
            fz += self.p["vertical_kp"] * (target_z - pose.position.z)
            fz -= self.p["vertical_kd"] * twist.linear.z
            ty = self.p["attitude_kp"] * (target_pitch - pitch)
            ty -= self.p["attitude_kd"] * twist.angular.y
            tx = -self.p["attitude_kp"] * roll - self.p["attitude_kd"] * twist.angular.x
            tz = -self.p["attitude_kp"] * yaw - self.p["attitude_kd"] * twist.angular.z
        elif self.phase in self.WALL_PHASES or self.phase == "ABORTED":
            target_z = self.hold_z if self.phase in ("RECOVER", "MISSION_COMPLETE", "ABORTED") else None
            if target_z is None:
                anchor = self.climb_anchor_z if self.climb_anchor_z is not None else pose.position.z
                target_z = anchor + self.p["climb_speed"] * self.elapsed_in_phase()
            if self.safety_level >= SafetyState.HOLD and self.phase not in ("RECOVER", "MISSION_COMPLETE"):
                if self.hold_z is None:
                    self.hold_z = pose.position.z
                target_z = self.hold_z
            else:
                self.hold_z = None if self.phase in ("CLIMB", "CONTINUE_CLIMB") else self.hold_z
            fx = self.p["position_kp"] * (self.p["wall_body_x"] - pose.position.x)
            fx -= self.p["position_kd"] * twist.linear.x
            fy = -self.p["position_kp"] * pose.position.y - self.p["position_kd"] * twist.linear.y
            fz = self.p["robot_mass"] * 9.81
            fz += self.p["vertical_kp"] * (target_z - pose.position.z)
            fz -= self.p["vertical_kd"] * twist.linear.z
            tx = -self.p["attitude_kp"] * roll - self.p["attitude_kd"] * twist.angular.x
            ty = self.p["attitude_kp"] * (self.p["wall_pitch"] - pitch)
            ty -= self.p["attitude_kd"] * twist.angular.y
            tz = -self.p["attitude_kp"] * yaw - self.p["attitude_kd"] * twist.angular.z

        self.publish_wrench(fx, fy, fz, tx, ty, tz, "closed_loop")

    def update_open_loop(self) -> None:
        """Keep the demo mobile when Gazebo odometry is unavailable.

        This path still acts through physics wrenches; it never writes pose.
        The conservative force profile is indexed by observable mission state.
        """
        fx = fy = fz = tx = ty = tz = 0.0
        if self.phase in self.PRE_WALL_PHASES:
            fx = self.p["open_loop_forward_force"]
        elif self.phase == "TRANSITION_TO_WALL":
            blend = smoothstep(self.progress)
            fx = self.p["open_loop_wall_force"]
            fz = self.p["robot_mass"] * 9.81 + 55.0 * blend
            if 0.15 < self.progress < 0.72:
                ty = -42.0
        elif self.phase in self.WALL_PHASES:
            fx = self.p["open_loop_wall_force"]
            fz = self.p["open_loop_climb_force"]
            if self.phase in ("RECOVER", "MISSION_COMPLETE"):
                fz = self.p["robot_mass"] * 9.81
        self.publish_wrench(fx, fy, fz, tx, ty, tz, "open_loop_no_odometry")
        self.get_logger().warning(
            "No /ground_truth/odometry; applying mission-indexed open-loop physics forces",
            throttle_duration_sec=5.0,
        )

    def publish_wrench(
        self, fx: float, fy: float, fz: float, tx: float, ty: float, tz: float, mode: str
    ) -> None:
        max_force = self.p["maximum_force"]
        max_torque = self.p["maximum_torque"]
        message = EntityWrench()
        message.header.stamp = self.get_clock().now().to_msg()
        message.entity.name = "ferroclimb"
        message.entity.type = Entity.MODEL
        message.wrench.force.x = clamp(fx, max_force)
        message.wrench.force.y = clamp(fy, max_force)
        message.wrench.force.z = clamp(fz, max_force)
        message.wrench.torque.x = clamp(tx, max_torque)
        message.wrench.torque.y = clamp(ty, max_torque)
        message.wrench.torque.z = clamp(tz, max_torque)
        self.publisher.publish(message)
        status = String()
        status.data = (
            f"mode={mode} phase={self.phase} "
            f"force=({message.wrench.force.x:.1f},{message.wrench.force.y:.1f},"
            f"{message.wrench.force.z:.1f}) torque_y={message.wrench.torque.y:.1f}"
        )
        self.status_publisher.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocomotionDynamics()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
