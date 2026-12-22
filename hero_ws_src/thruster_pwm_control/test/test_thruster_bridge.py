from thruster_pwm_control.thruster_bridge_node import setpoints_to_xyn


def mix(sx, sy, sw):
    """gtbot_formation/mixer.py setpoints 의 채널 식 [E,W,N,S]."""
    return [-sy + sw, sy + sw, -sx + sw, sx + sw]


def test_inverts_sim_mixer():
    x, y, n = setpoints_to_xyn(mix(0.4, -0.2, 0.05), [1.0, 1.0, 1.0])
    assert abs(x - 0.4) < 1e-12 and abs(y + 0.2) < 1e-12 and abs(n - 0.05) < 1e-12


def test_default_axis_gain_maps_to_flu():
    # 우현(+sy) 지령 -> FLU 좌측 음수, 전진·요는 부호 유지
    x, y, n = setpoints_to_xyn(mix(1.0, 1.0, 1.0), [0.3, -0.3, 1.0])
    assert (round(x, 9), round(y, 9), round(n, 9)) == (0.3, -0.3, 1.0)


def test_xy_limit_keeps_direction():
    x, y, n = setpoints_to_xyn(mix(0.7, 0.35, 0.05), [0.3, -0.3, 1.0], 0.15)
    assert abs(x - 0.15) < 1e-12 and abs(y + 0.075) < 1e-12 and abs(n - 0.05) < 1e-12
