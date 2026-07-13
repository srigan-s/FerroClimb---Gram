import math

from ferroclimb_simulation.locomotion_dynamics import clamp, quaternion_to_euler, smoothstep


def test_clamp_is_symmetric():
    assert clamp(8.0, 3.0) == 3.0
    assert clamp(-8.0, 3.0) == -3.0


def test_quaternion_pitch_recovery():
    pitch = -1.2
    _, recovered, _ = quaternion_to_euler(0.0, math.sin(pitch / 2.0), 0.0, math.cos(pitch / 2.0))
    assert math.isclose(recovered, pitch, abs_tol=1e-9)


def test_smoothstep_endpoints():
    assert smoothstep(-1.0) == 0.0
    assert smoothstep(0.5) == 0.5
    assert smoothstep(2.0) == 1.0
