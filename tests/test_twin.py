"""week11 디지털 트윈 API · 지연 실험 회귀 테스트 (박종진) — 기준값 = scenarios/results/delay_w11.md, 함태훈 72dd660 torque_mode.md"""
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "scenarios"))
from twin import ARM_JOINTS, B1Twin, DelayLine, make_cmd, quantize  # noqa: E402

Q_FWD = np.radians([-90, 0, 0, 0, 0, 0, 0, 0])   # 검증 ② 왼팔 앞으로 수평


def test_names_order_icd():
    assert ARM_JOINTS[:4] == ("left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint")
    assert ARM_JOINTS[4:] == tuple(j.replace("left", "right") for j in ARM_JOINTS[:4])


def test_torque_hold_matches_ham():
    """토크 모드 + 중력 FF 5 s 정지 유지 = 함태훈 E1(오차 0.000°, 토크 −25.40 · 0.00 · −0.25 · 2.99 N·m)"""
    tw = B1Twin("torque"); s = tw.reset(Q_FWD)
    for _ in range(5000):
        s = tw.step(make_cmd(q_des=Q_FWD, tau_ff=tw.gravity(s["q"])))
    assert np.degrees(np.abs(tw.truth()["q"] - Q_FWD)).max() < 1e-3
    assert np.allclose(s["tau"][:4], [-25.40, 0.00, -0.25, 2.99], atol=0.01)
    assert tw.sat == 0 and abs(s["t"] - 5.0) < 1e-9


def test_no_ff_sag_theory():
    """FF 없음 → pitch 처짐 ≈ τ_g / kp = 25.40 / 400 rad = 3.64° (함태훈 week11 로그 3.63°, 7주차 검증 ② 3.63°)"""
    tw = B1Twin("torque"); tw.reset(Q_FWD)
    for _ in range(5000):
        tw.step(make_cmd(q_des=Q_FWD))
    assert abs(np.degrees(abs(tw.truth()["q"][0] - Q_FWD[0])) - 3.63) < 0.02


def test_delay_line_and_quantize():
    dl = DelayLine(3); out = []
    for i in range(6):
        dl.push([i]); out.append(dl.get()[0])
    assert out == [0, 0, 0, 0, 1, 2]
    assert abs(quantize([0.001], 14)[0] - 2 * np.pi / 2**14 * round(0.001 / (2 * np.pi / 2**14))) < 1e-15


def test_fb_delay_timestamp():
    tw = B1Twin("torque", fb_delay_s=0.005); s = tw.reset(Q_FWD)
    for _ in range(20):
        s = tw.step(make_cmd(q_des=Q_FWD, tau_ff=tw.gravity(s["q"])))
    assert abs((s["t"] - s["t_meas"]) - 0.005) < 1e-9


def test_rates_decimation():
    tw = B1Twin("torque", joint_hz=1000)
    ticks = []
    for k in range(40):
        ticks.append((tw.due(500), tw.due(50))); tw.step(make_cmd())
    assert sum(a for a, _ in ticks) == 20 and sum(b for _, b in ticks) == 2
    with pytest.raises(AssertionError):
        B1Twin("torque", joint_hz=300)   # 1 ms 의 정수배가 아님


def test_line_crosscheck_ham():
    """1 kHz · 지연 0 · 양자화 없음 직선 추종 = 함태훈 torque(q̇_des) 7.44 mm · 0.071°, position 7.63 mm · 0.745°"""
    import run_delay_w11 as R
    t = R.line("torque", 1000, 0, enc=0); p = R.line("position", 1000, 0, enc=0)
    assert abs(t["e_max_mm"] - 7.44) < 0.01 and abs(t["q_err_max_deg"] - 0.071) < 0.001
    assert abs(p["e_max_mm"] - 7.63) < 0.01 and abs(p["q_err_max_deg"] - 0.745) < 0.001


@pytest.mark.parametrize("hz,ok_ms,bad_ms", [(1000, 14, 15), (100, 9, 10)])
def test_delay_limit(hz, ok_ms, bad_ms):
    """발산 지연 한계(통일 게인): 1 kHz 15 ms · 100 Hz 10 ms 에서 처음 발산"""
    import run_delay_w11 as R
    assert not R.line("torque", hz, ok_ms)["diverged"]
    assert R.line("torque", hz, bad_ms)["diverged"]
