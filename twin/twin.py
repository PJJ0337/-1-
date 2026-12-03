"""B1 디지털 트윈 API — step(cmd) → state (week11, 박종진)

B2(저수준 관절 제어) · B3(WBC)가 실기와 같은 형식으로 붙을 수 있게 만든 얇은 층. 한 번의 step() = 관절 루프 한 주기(1/joint_hz).
  cmd   (명령, 관절 8개 = ARM_JOINTS 순서)  mode · q_des [rad] · dq_des [rad/s] · kp [N·m/rad] · kd [N·m·s/rad] · tau_ff [N·m] · base_vel [m/s, m/s, rad/s]
  state (측정, 같은 순서)                  t [s] · t_meas [s] · q [rad] · dq [rad/s] · tau [N·m] · imu.gyro [rad/s] · imu.acc [m/s²] · base_pose · base_vel · sat
  - torque 모드  : τ = clip(kp(q_des − q_m) + kd(dq_des − dq_m) + tau_ff, ±피크) 를 주기 시작에 한 번 계산해 주기 동안 유지(ZOH)
                   q_m · dq_m = 측정값(피드백 지연 · 양자화 포함). = 함태훈 TorqueCtl(72dd660)과 같은 식, gravity() = 그 τ_ff(grav)
                   kp = kd = 0 이면 순수 토크 명령(tau_ff 그대로)
  - position 모드: 팔 position 액추에이터(시뮬 내부 암시 PD, gravcomp)에 q_des 를 유지 — kp · kd · tau_ff 는 쓰지 않음(빌드 고정 게인)
  - 명령 지연 cmd_delay_s 는 주기 단위로 반올림, 피드백 지연 fb_delay_s 는 시뮬 스텝 단위
상위 루프 주기(WBC 500 Hz · 계획 50 Hz)는 due(hz) 로 관절 틱에 맞춰 나눈다(decimation). 시뮬 시간만 쓰므로 실시간과 무관하게 재현된다.
"""
import json
import os

import mujoco
import numpy as np

from .model import ARM, ARM_JOINTS, BASE_ACT, BASE_JOINTS, V1, load
from .sensor import DelayLine, SensorModel

_P = json.load(open(os.path.join(V1, "actuator_params.json"), encoding="utf-8"))["joint_gains"]
KP0 = np.array([_P[a]["kp"] for _ in range(2) for a in ARM])  # 통일 게인 (week07, actuator_params.json joint_gains)
KD0 = np.array([_P[a]["kv"] for _ in range(2) for a in ARM])
N = len(ARM_JOINTS)


def make_cmd(mode="torque", q_des=None, dq_des=None, kp=None, kd=None, tau_ff=None, base_vel=None):
    """명령 dict — 빠진 필드는 기본값(속도 0 · 통일 게인 · FF 0 · 베이스 정지). q_des 는 필수(None 이면 reset 자세)"""
    z = np.zeros(N)
    return dict(mode=mode, q_des=None if q_des is None else np.asarray(q_des, float),
                dq_des=z.copy() if dq_des is None else np.asarray(dq_des, float),
                kp=KP0.copy() if kp is None else np.asarray(kp, float), kd=KD0.copy() if kd is None else np.asarray(kd, float),
                tau_ff=z.copy() if tau_ff is None else np.asarray(tau_ff, float),
                base_vel=np.zeros(3) if base_vel is None else np.asarray(base_vel, float))


class B1Twin:
    def __init__(self, mode="torque", joint_hz=1000, sim_dt=0.001, fb_delay_s=0.0, cmd_delay_s=0.0,
                 enc_bits=0, tau_sigma_Nm=0.0, payload=None, seed=0):
        self.mode = mode
        self.m = load(mode, timestep=sim_dt, payload=payload)          # 플랜트(실제 로봇 역할) — 짐 포함 가능
        self.mc = load(mode, timestep=sim_dt)                          # 제어기 모델(짐 모름) — gravity()
        self.d = mujoco.MjData(self.m)
        self.dc = mujoco.MjData(self.mc)
        self.nsub = int(round(1.0 / (joint_hz * sim_dt)))
        assert abs(self.nsub * joint_hz * sim_dt - 1.0) < 1e-9, "joint_hz 주기는 sim_dt 의 정수배여야 함"
        self.joint_hz, self.dt = joint_hz, sim_dt
        m = self.m
        jid = [m.joint(j).id for j in ARM_JOINTS]
        self.qa = m.jnt_qposadr[jid]
        self.da = m.jnt_dofadr[jid]
        self.u = np.array([m.actuator(j.replace("_joint", "")).id for j in ARM_JOINTS])
        self.bu = np.array([m.actuator(a).id for a in BASE_ACT])
        self.bq = m.jnt_qposadr[[m.joint(j).id for j in BASE_JOINTS]]
        self.bd = m.jnt_dofadr[[m.joint(j).id for j in BASE_JOINTS]]
        self.lim = m.jnt_actfrcrange[jid, 1]                              # 피크 [N·m] (포화)
        self.qac = self.mc.jnt_qposadr[[self.mc.joint(j).id for j in ARM_JOINTS]]
        self.dac = self.mc.jnt_dofadr[[self.mc.joint(j).id for j in ARM_JOINTS]]
        self.gyro = m.sensor("base_gyro").adr[0]
        self.acc = m.sensor("base_acc").adr[0]
        self.sensor = SensorModel(sim_dt, fb_delay_s, enc_bits, tau_sigma_Nm, seed)
        self.cmd_line = DelayLine(round(cmd_delay_s * joint_hz))
        self.cfg = dict(mode=mode, joint_hz=joint_hz, sim_dt=sim_dt, fb_delay_s=fb_delay_s, cmd_delay_s=cmd_delay_s,
                        enc_bits=enc_bits, tau_sigma_Nm=tau_sigma_Nm, payload=payload or {})
        self.reset()

    # ------------------------------------------------------------------ 기본 동작
    def reset(self, q_arm=None, base=None):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[self.qa] = 0.0 if q_arm is None else np.asarray(q_arm, float)
        if base is not None:
            self.d.qpos[self.bq] = base
        mujoco.mj_forward(self.m, self.d)
        if self.mode == "position":
            self.d.ctrl[self.u] = self.d.qpos[self.qa]
        self.k = 0                       # 관절 틱 수
        self.tau_cmd = np.zeros(N)
        self.sat = 0
        self.q_hold = self.d.qpos[self.qa].copy()
        self.sensor.line.buf.clear()
        self.cmd_line.buf.clear()
        self._push_sensor()
        return self.state()

    def step(self, cmd):
        """관절 루프 한 주기 진행 → 주기 끝 state. cmd = make_cmd(...) 형식"""
        if cmd.get("q_des") is None:
            cmd = dict(cmd, q_des=self.q_hold)
        self.cmd_line.push(np.concatenate([cmd["q_des"], cmd["dq_des"], cmd["kp"], cmd["kd"], cmd["tau_ff"], cmd["base_vel"]]))
        c = self.cmd_line.get()
        q_des, dq_des, kp, kd, tff, bv = c[:N], c[N:2 * N], c[2 * N:3 * N], c[3 * N:4 * N], c[4 * N:5 * N], c[5 * N:]
        _, q_m, dq_m, _ = self.sensor.read()
        if self.mode == "torque":
            t = kp * (q_des - q_m) + kd * (dq_des - dq_m) + tff
            self.sat += int(np.any(np.abs(t) > self.lim))
            self.tau_cmd = np.clip(t, -self.lim, self.lim)
            self.d.ctrl[self.u] = self.tau_cmd
        else:
            self.d.ctrl[self.u] = q_des
        self.d.ctrl[self.bu] = bv
        for _ in range(self.nsub):           # ZOH: 주기 동안 같은 명령
            mujoco.mj_step(self.m, self.d)
            self._push_sensor()
        self.k += 1
        return self.state()

    def state(self):
        tm, q, dq, tau = self.sensor.read()
        return dict(t=float(self.d.time), t_meas=float(tm), q=q, dq=dq, tau=tau,
                    imu=dict(gyro=self.d.sensordata[self.gyro:self.gyro + 3].copy(), acc=self.d.sensordata[self.acc:self.acc + 3].copy()),
                    base_pose=self.d.qpos[self.bq].copy(), base_vel=self.d.qvel[self.bd].copy(), sat=self.sat)

    # ------------------------------------------------------------------ 도우미
    def gravity(self, q_arm):
        """제어기 모델(짐 모름)의 팔 중력 토크 g(q) [N·m] — tau_ff 로 넣는 값 (함태훈 TorqueCtl ff='grav' 와 같음)"""
        dc = self.dc
        dc.qpos[:] = 0
        dc.qpos[self.qac] = q_arm
        dc.qvel[:] = 0
        mujoco.mj_forward(self.mc, dc)
        return dc.qfrc_bias[self.dac].copy()

    def due(self, hz):
        """이번 관절 틱에서 hz 주기 루프를 돌릴 차례인가 (1 kHz → 500 Hz = 2틱마다, 50 Hz = 20틱마다)"""
        dec = int(round(self.joint_hz / hz))
        assert dec >= 1 and abs(dec * hz - self.joint_hz) < 1e-9, "상위 주기는 관절 주기의 정수 분주여야 함"
        return self.k % dec == 0

    def truth(self):
        """평가용 참값(실기에는 없음)"""
        return dict(q=self.d.qpos[self.qa].copy(), dq=self.d.qvel[self.da].copy(), tau=self.d.qfrc_actuator[self.da].copy())

    def _push_sensor(self):
        self.sensor.push(self.d.time, self.d.qpos[self.qa], self.d.qvel[self.da], self.d.qfrc_actuator[self.da])
