from ferroclimb_mission.core import AdhesionConfig, Foot, Phase, Scenario, evaluate_adhesion
from ferroclimb_mission.fault_injector import validate
def test_mission_reaches_complete_and_recovers():
    s=Scenario();r=s.run();assert s.phase==Phase.MISSION_COMPLETE;assert r.mission_result=="SUCCESS";assert r.recovery_duration==2.7;assert r.emergency_stops==0
def test_disabled_magnet_is_unreliable():
    f=evaluate_adhesion(Foot("front_left",disabled=True),AdhesionConfig());assert not f.attached and not f.reliable
def test_overload_slips():
    f=Foot("front_left",normal_force=20,shear_force=170);evaluate_adhesion(f,AdhesionConfig());assert f.slipping
def test_fault_validation():
    assert validate("middle_right_magnet","disabled")[0];assert not validate("bogus","disabled")[0];assert not validate("imu","banana")[0]
