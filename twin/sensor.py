"""B1 디지털 트윈 — 측정 · 명령 경로 모델 (week11, 박종진)

실기에서 관절 루프가 보는 값은 「조금 전에 · 잘게 끊어 · 잡음이 섞인」 값이다. 이 파일이 그 세 가지를 만든다.
  - 지연 (delay)    : 링 버퍼. delay_s 를 시뮬 스텝 수로 반올림(1 ms 스텝이면 1 ms 단위). 피드백 · 명령 경로 둘 다 같은 클래스
  - ZOH             : 관절 루프 주기(joint_hz)마다 한 번만 명령을 바꾸고 그 사이는 유지 → twin.py 에서 처리
  - 양자화 (quant)  : 출력축 엔코더 enc_bits → 해상도 2π / 2^bits (14 bit = 0.022°). 속도는 지연된 참값(드라이버 내부 필터 가정)
  - 토크 측정 잡음  : τ_meas = τ + N(0, tau_sigma) — K_t · 전류 추정 오차 자리
기본값은 함태훈 params.yaml control.sensor(임시) 와 같은 형식 · 같은 이름 — 11주차 실험 결과로 권장값을 정한다 (docs/twin_interface.md §5)
"""
from collections import deque

import numpy as np


class DelayLine:
    """n 스텝 지연 링 버퍼. push(x) 후 get() = n 스텝 전에 push 한 값 (처음 n 스텝은 첫 값 유지)"""

    def __init__(self, n_steps):
        self.n = int(max(0, n_steps))
        self.buf = deque(maxlen=self.n + 1)

    def push(self, x):
        x = np.array(x, dtype=float, copy=True)
        if not self.buf:
            for _ in range(self.n):
                self.buf.append(x.copy())
        self.buf.append(x)

    def get(self):
        return self.buf[0].copy()


def quantize(q, bits):
    if not bits:
        return np.asarray(q, float).copy()
    res = 2 * np.pi / (2 ** int(bits))
    return np.round(np.asarray(q, float) / res) * res


class SensorModel:
    """피드백 경로: 지연 + 엔코더 양자화 + 토크 잡음. dt = 시뮬 스텝 [s]"""

    def __init__(self, dt, delay_s=0.0, enc_bits=0, tau_sigma_Nm=0.0, seed=0):
        self.delay_s = float(delay_s)
        self.enc_bits = int(enc_bits or 0)
        self.tau_sigma = float(tau_sigma_Nm)
        self.line = DelayLine(round(self.delay_s / dt))
        self.rng = np.random.default_rng(seed)

    def push(self, t, q, dq, tau):
        self.line.push(np.concatenate([[t], q, dq, tau]))

    def read(self):
        v = self.line.get()
        n = (len(v) - 1) // 3
        t, q, dq, tau = v[0], v[1:1 + n], v[1 + n:1 + 2 * n], v[1 + 2 * n:]
        q = quantize(q, self.enc_bits)
        if self.tau_sigma:
            tau = tau + self.rng.normal(0.0, self.tau_sigma, n)
        return t, q, dq, tau
