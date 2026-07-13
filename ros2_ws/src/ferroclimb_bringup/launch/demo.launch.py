from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    gui=LaunchConfiguration("gui");record=LaunchConfiguration("record")
    description=Command([FindExecutable(name="xacro")," ",PathJoinSubstitution([FindPackageShare("ferroclimb_description"),"urdf","ferroclimb.urdf.xacro"])])
    world=PathJoinSubstitution([FindPackageShare("ferroclimb_simulation"),"worlds","steel_testbed.sdf"])
    common={"use_sim_time":True}
    feet=["front_left","middle_left","rear_left","front_right","middle_right","rear_right"]
    bridge_args=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock","/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU","/model/ferroclimb/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
    for foot in feet:
        bridge_args += [f"/model/ferroclimb/adhesion/{foot}/cmd@std_msgs/msg/Bool]gz.msgs.Boolean", f"/model/ferroclimb/adhesion/{foot}/active@std_msgs/msg/Bool[gz.msgs.Boolean"]
    return LaunchDescription([
        DeclareLaunchArgument("gui",default_value="true",description="Start Gazebo GUI and RViz"),
        DeclareLaunchArgument("record",default_value="true",description="Record a rosbag under run_outputs/latest"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("ros_gz_sim"),"launch","gz_sim.launch.py"])),launch_arguments={"gz_args":["-r ",world]}.items(),condition=IfCondition(gui)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("ros_gz_sim"),"launch","gz_sim.launch.py"])),launch_arguments={"gz_args":["-s -r ",world]}.items(),condition=UnlessCondition(gui)),
        Node(package="robot_state_publisher",executable="robot_state_publisher",parameters=[common,{"robot_description":description}],output="screen"),
        Node(package="ros_gz_sim",executable="create",arguments=["-name","ferroclimb","-topic","robot_description","-x","1.15","-y","0","-z","0.02"],output="screen"),
        Node(package="ros_gz_bridge",executable="parameter_bridge",arguments=bridge_args,remappings=[("/model/ferroclimb/odometry","/ground_truth/odometry")],output="screen"),
        TimerAction(period=2.0,actions=[Node(package="controller_manager",executable="spawner",arguments=["joint_state_broadcaster"]),Node(package="controller_manager",executable="spawner",arguments=["joint_trajectory_controller"])]),
        Node(package="ferroclimb_simulation",executable="adhesion_manager",parameters=[common,PathJoinSubstitution([FindPackageShare("ferroclimb_simulation"),"config","adhesion.yaml"])],output="screen"),
        Node(package="ferroclimb_estimation",executable="state_estimator_node",parameters=[common,PathJoinSubstitution([FindPackageShare("ferroclimb_estimation"),"config","estimator.yaml"])],output="screen"),
        Node(package="ferroclimb_control",executable="gait_controller_node",parameters=[common,PathJoinSubstitution([FindPackageShare("ferroclimb_control"),"config","gait.yaml"])],output="screen"),
        Node(package="ferroclimb_safety",executable="safety_supervisor_node",parameters=[common],output="screen"),
        Node(package="ferroclimb_mission",executable="fault_injector",parameters=[common],output="screen"),
        TimerAction(period=2.0,actions=[Node(package="ferroclimb_mission",executable="mission_manager",parameters=[common],output="screen")]),
        Node(package="ferroclimb_telemetry",executable="telemetry_recorder",parameters=[common],output="screen"),
        Node(package="ferroclimb_telemetry",executable="visualization",parameters=[common],output="screen"),
        Node(package="rviz2",executable="rviz2",arguments=["-d",PathJoinSubstitution([FindPackageShare("ferroclimb_description"),"rviz","ferroclimb.rviz"])],parameters=[common],condition=IfCondition(gui),output="screen"),
        ExecuteProcess(cmd=["ros2","bag","record","-o","run_outputs/latest","/tf","/tf_static","/joint_states","/imu/data","/adhesion/states","/stability/state","/mission/state","/safety/state","/gait/state","/gait/transition_state"],condition=IfCondition(record),output="screen"),
    ])
