from pathlib import Path
ROOT=Path(__file__).resolve().parents[4]
def test_launch_and_model_exist():
    assert (ROOT/"ros2_ws/src/ferroclimb_bringup/launch/demo.launch.py").exists();assert (ROOT/"ros2_ws/src/ferroclimb_description/urdf/ferroclimb.urdf.xacro").exists()
def test_required_packages_exist():
    expected={"ferroclimb_interfaces","ferroclimb_description","ferroclimb_simulation","ferroclimb_estimation","ferroclimb_control","ferroclimb_mission","ferroclimb_safety","ferroclimb_telemetry","ferroclimb_bringup","ferroclimb_gz_plugins"};assert expected<={p.name for p in (ROOT/"ros2_ws/src").iterdir() if p.is_dir()}
