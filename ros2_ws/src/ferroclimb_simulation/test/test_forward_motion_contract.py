"""Static checks for the bridge-independent Gazebo approach force."""

from pathlib import Path
import math
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[4]
SIMULATION = ROOT / "ros2_ws" / "src" / "ferroclimb_simulation"


def test_world_has_one_bounded_forward_wrench() -> None:
    world = ET.parse(SIMULATION / "worlds" / "steel_testbed.sdf").getroot()
    plugins = [
        plugin
        for plugin in world.findall(".//plugin")
        if plugin.get("name") == "gz::sim::systems::ApplyLinkWrench"
    ]
    assert len(plugins) == 1

    persistent = plugins[0].findall("persistent")
    assert len(persistent) == 1
    assert persistent[0].findtext("entity_name") == "ferroclimb"
    assert persistent[0].findtext("entity_type") == "model"

    force = [float(value) for value in persistent[0].findtext("force", "").split()]
    torque = [float(value) for value in persistent[0].findtext("torque", "").split()]
    assert len(force) == len(torque) == 3
    assert 280.0 <= force[0] <= 350.0
    assert force[1:] == [0.0, 0.0]
    assert torque[0] == torque[2] == 0.0
    assert math.isclose(torque[1], 0.24 * force[0], rel_tol=0.02)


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
