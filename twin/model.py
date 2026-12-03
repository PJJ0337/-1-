"""B1 디지털 트윈 — 모델 로드 (week11, 박종진)

v1 빌드(b1/models/v1/mjcf/scene.xml + b1.xml)를 디스크에서 고치지 않고 메모리에서 바꿔 로드한다.
  - position 모드 : 빌드 그대로(팔 <position kp kv> = 시뮬 내부 암시 PD, gravcomp 켬) — 9주차까지와 같음
  - torque  모드  : 팔 <position> → <motor>, gravcomp 속성 전부 제거 (중력은 제어기 FF로만 보상)
                    = 함태훈 week11 sim/w11/w11_common.py to_torque_xml() 과 같은 변환(72dd660, 사본)
Windows 한글 경로 대응: xml · STL 을 bytes assets 로 넘긴다 (v1_mjio.py 와 같은 방식).
"""
import glob
import os
import re

import mujoco

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V1 = os.environ.get("B1_V1", os.path.join(ROOT, "b1", "models", "v1"))
SIDES = ("left", "right")
ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")
# ICD 이름 규칙 {side}_{부위}_{운동}_joint — 명령 · 상태 배열 순서 = 이 순서 (left 4 → right 4)
ARM_JOINTS = tuple(f"{s}_{a}_joint" for s in SIDES for a in ARM)
BASE_JOINTS = ("base_planar_joint_TX", "base_planar_joint_TY", "base_planar_joint_RZ")
BASE_ACT = ("base_vx", "base_vy", "base_wz")


def _assets():
    a = {}
    for f in glob.glob(os.path.join(V1, "mjcf", "*.xml")):
        a[os.path.basename(f)] = open(f, "rb").read()
    for f in glob.glob(os.path.join(V1, "meshes", "**", "*.stl"), recursive=True):
        a[os.path.relpath(f, os.path.join(V1, "meshes")).replace(os.sep, "/")] = open(f, "rb").read()
    return a


def to_torque_xml(x):
    """b1.xml 문자열: 팔 position → motor, gravcomp 제거. 베이스 velocity 는 그대로 (함태훈 72dd660 과 같은 변환)"""
    x = x.replace(' gravcomp="1"', "").replace(' actuatorgravcomp="true"', "")
    for s in SIDES:
        for a in ARM:
            x, n = re.subn(r'<position class="\w+" name="%s_%s" joint="%s_%s_joint" kp="[\d.]+" kv="[\d.]+" />' % (s, a, s, a),
                           '<motor name="%s_%s" joint="%s_%s_joint" />' % (s, a, s, a), x)
            assert n == 1, (s, a)
    return x  # 포화 = joint actuatorfrcrange (피크) 그대로


def add_payload(x, side, mass, r=0.03):
    """{side}_ee 아래 0.1 m(= 7주차 함태훈 edit_b1 과 같은 위치)에 짐 구(sphere) body 추가 — 제어기 모델에는 넣지 않으면 「모름」"""
    site = '<site name="%s_ee" pos="0 0 -0.1" size="0.012" rgba="1 0.3 0.1 1" group="3" />' % side
    assert site in x, side
    I = 0.4 * mass * r ** 2
    return x.replace(site, site + '<body name="%s_payload" pos="0 0 -0.1"><inertial pos="0 0 0" mass="%g" diaginertia="%g %g %g" />'
                     '<geom name="%s_payload_geom" type="sphere" size="%g" contype="0" conaffinity="0" group="1" density="0" /></body>'
                     % (side, mass, I, I, I, side, r))


def load(mode="position", timestep=0.001, payload=None):
    """mode: 'position' | 'torque'. payload: {'left': kg, ...} (플랜트에만 넣을 때 사용)"""
    assert mode in ("position", "torque"), mode
    a = _assets()
    x = a["b1.xml"].decode("utf-8")
    if mode == "torque":
        x = to_torque_xml(x)
    for s, kg in (payload or {}).items():
        if kg:
            x = add_payload(x, s, kg)
    a["b1.xml"] = x.encode("utf-8")
    m = mujoco.MjModel.from_xml_string(open(os.path.join(V1, "mjcf", "scene.xml"), encoding="utf-8").read(), assets=a)
    m.opt.timestep = timestep
    return m
