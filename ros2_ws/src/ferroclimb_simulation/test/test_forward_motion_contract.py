"""Static checks for physics-rate leg crawling."""

from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[4]
SIMULATION = ROOT / "ros2_ws" / "src" / "ferroclimb_simulation"


def test_world_has_no_body_wrench() -> None:
    world = ET.parse(SIMULATION / "worlds" / "steel_testbed.sdf").getroot()
    assert not any(p.get("name") == "gz::sim::systems::ApplyLinkWrench" for p in world.findall(".//plugin"))

def test_leg_plugin_and_cartesian_gait_exist() -> None:
    urdf = (ROOT / "ros2_ws/src/ferroclimb_description/urdf/ferroclimb.urdf.xacro").read_text(encoding="utf-8")
    gait = (ROOT / "ros2_ws/src/ferroclimb_control/src/gait_controller_node.cpp").read_text(encoding="utf-8")
    plugin = (ROOT / "ros2_ws/src/ferroclimb_gz_plugins/src/magnetic_adhesion_system.cpp").read_text(encoding="utf-8")
    assert "ferroclimb::MagneticAdhesionSystem" in urdf
    assert "solveLegIK" in gait and "/adhesion/" in gait
    assert "AddWorldForce" in plugin and "persistent" not in plugin


def test_default_launch_cannot_stream_persistent_wrenches() -> None:
    launch = (
        ROOT / "ros2_ws" / "src" / "ferroclimb_bringup" / "launch" / "demo.launch.py"
    ).read_text(encoding="utf-8")
    assert "wrench/persistent@" not in launch
    assert 'executable="locomotion_dynamics"' not in launch

    python_sources = (SIMULATION / "ferroclimb_simulation").glob("*.py")
    for source in python_sources:
        contents = source.read_text(encoding="utf-8")
        assert 'create_publisher(EntityWrench,"world/ferroclimb_testbed/wrench/persistent"' not in contents
        assert 'EntityWrench, "world/ferroclimb_testbed/wrench/persistent"' not in contents


def test_only_existing_config_file_is_installed() -> None:
    setup = (SIMULATION / "setup.py").read_text(encoding="utf-8")
    assert '"config/adhesion.yaml"' in setup
    assert "locomotion.yaml" not in setup
