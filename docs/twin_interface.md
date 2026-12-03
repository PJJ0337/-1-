# B1 디지털 트윈 인터페이스 v0.1 — B2 · B3 전달용

| 항목 | 내용 |
|---|---|
| 작성 | 박종진 (B1), week11 · 2026-12-03 |
| 코드 | [`twin/`](../twin/) (`B1Twin`, `make_cmd`), 예제 [`twin/example.py`](../twin/example.py), 테스트 [`tests/test_twin.py`](../tests/test_twin.py) |
| 모델 | v1 빌드 `b1/models/v1/mjcf` (b1.xml md5 b4a314ad5c = 함태훈 `cdr-b1` 동결본과 같은 모델) |
| 토크 모드 | 함태훈 week11 `TorqueCtl`(72dd660, motor + 외부 PD + 중력 FF)과 같은 식 — 정지 유지 · 직선 추종 수치가 소수점까지 같음(§6) |
| 근거 실험 | [`scenarios/results/delay_w11.md`](../scenarios/results/delay_w11.md) — 제어 주기 × 지연 |

## 1. 한 줄 요약

`state = twin.step(cmd)` 한 번이 **관절 루프 한 주기(기본 1 kHz = 1 ms)** 다. 실기에서 B2 드라이버가 받는 명령과 같은 필드 · 단위를 쓰고, 돌려주는 상태도 실기에서 읽을 수 있는 값(지연 · 양자화된 측정값)만 준다. 참값은 평가용 `twin.truth()` 로만 본다.

```python
from twin import B1Twin, make_cmd
tw = B1Twin("torque", joint_hz=1000, fb_delay_s=0.002, enc_bits=14)   # 플랜트 + 측정 모델
s = tw.reset(q_arm)                                                    # q_arm: 8개 [rad]
for k in range(N):
    cmd = make_cmd("torque", q_des=q, dq_des=dq, tau_ff=tw.gravity(s["q"]))   # kp · kd 생략 = 통일 게인
    s = tw.step(cmd)                                                   # s["q"], s["dq"], s["tau"], s["imu"] ...
```

## 2. 관절 순서 · 이름 (ICD 이름 규칙 `{side}_{부위}_{운동}_joint`)

배열 인덱스 0 ~ 7 = 아래 순서. 베이스는 별도 필드.

| 인덱스 | 관절 | 구동기(a2_doc) | 정격 / 피크 N·m | 범위 rad |
|---|---|---|---|---|
| 0 | `left_shoulder_pitch_joint` | TQ | 118.8 / 381.7 | −3.00 ~ 3.00 |
| 1 | `left_shoulder_roll_joint` | TQ | 118.8 / 381.7 | −0.28 ~ 1.50 |
| 2 | `left_shoulder_yaw_joint` | TQ | 118.8 / 381.7 | −2.50 ~ 2.50 |
| 3 | `left_elbow_joint` | RI85 | 72.6 / 181.5 | −1.83 ~ 1.83 |
| 4 ~ 7 | `right_…` 같은 순서 | 같음 | 같음 | 같음(축 부호는 거울 — B2 부호표) |
| base | `base_planar_joint_TX · TY · RZ` | 속도 명령 | — | — |

- 영점 = 팔 내림 + 팔꿈치 전방 굽힘(팀장 10/14), +방향 = 오른손 법칙(REP-103). 구동기 출력 방향과 다른 관절은 B2 부호표에서 뒤집는다(모델은 관절 기준)
- 어깨 case 가 cad_ri85 로 확정되면 0 ~ 2 의 정격 / 피크만 RI85 로 바뀐다(필드 · 순서 그대로)

## 3. 명령 `cmd` (B3 → B2, `make_cmd()` 로 생성)

| 필드 | 크기 | 단위 | 의미 · 기본값 |
|---|---|---|---|
| `mode` | — | — | `"torque"`(motor + PD, 실기 기준) · `"position"`(시뮬 내부 PD — 대량 시뮬 · 9주차 호환) |
| `q_des` | 8 | rad | 목표 관절각. 없으면 직전 유지 |
| `dq_des` | 8 | rad/s | 목표 관절 속도(기본 0). **넣으면 추종 오차 10배 감소**(0.745 → 0.071°, 함태훈 E2) |
| `kp` | 8 | N·m/rad | 기본 = 통일 게인 pitch 400 · roll 350 · yaw 300 · elbow 300 |
| `kd` | 8 | N·m·s/rad | 기본 = 31 · 27.5 · 15 · 11 |
| `tau_ff` | 8 | N·m | 피드포워드(보통 `twin.gravity(q)` = 짐 모르는 중력 토크). kp = kd = 0 이면 순수 토크 명령 |
| `base_vel` | 3 | m/s, m/s, rad/s | 베이스 world 속도 vx · vy · ωz (한계 1.5 · 1.5 · 1.571) |

토크 모드에서 드라이버가 하는 계산(주기 시작에 한 번, 주기 동안 유지 = ZOH):

τ = clip( kp ⊙ (q_des − q_m) + kd ⊙ (dq_des − dq_m) + tau_ff , ±피크 ),   q_m · dq_m = **측정값**(지연 · 양자화 포함)

## 4. 상태 `state` (B2 → B3)

| 필드 | 크기 | 단위 | 의미 |
|---|---|---|---|
| `t` | 1 | s | 현재 시각(주기 끝) |
| `t_meas` | 1 | s | 측정값이 찍힌 시각 = t − 피드백 지연 |
| `q` | 8 | rad | 관절각 측정(엔코더 양자화) |
| `dq` | 8 | rad/s | 관절 속도 측정(지연, 드라이버 필터 가정 — 양자화 차분 잡음 없음) |
| `tau` | 8 | N·m | 관절 토크 측정(K_t · 전류 자리, 잡음 σ 옵션) |
| `imu.gyro` · `imu.acc` | 3 · 3 | rad/s · m/s² | `base_imu` site (센서 위치는 A팀 미수령 — 지금은 base_link 원점) |
| `base_pose` · `base_vel` | 3 · 3 | m · rad, m/s · rad/s | 베이스 x · y · yaw (참값 — 실기에선 오도메트리) |
| `sat` | 1 | 회 | 토크 포화가 난 주기 수 누적 |

## 5. 주기 · 지연 · 측정 모델 (생성자 인자)

| 인자 | 기본 | 권장(11주차 실험 근거) | 비고 |
|---|---|---|---|
| `joint_hz` | 1000 | **≥ 500 Hz** | 시뮬 1 ms 의 정수 분주만 허용. 100 Hz 는 지연 한계가 15 → 10 ms 로 줄어듦 |
| `fb_delay_s` | 0 | 측정 0.002, **설계 상한 0.005** | 통일 게인 발산 한계 15 ms(1 kHz) 의 1/3 |
| `cmd_delay_s` | 0 | 0 ~ 0.002 | 명령 경로. 루프 밖이면 지연만 생기고 발산 안 함(position 모드 10 ms 에서도 0.841°) |
| `enc_bits` | 0 | 14 (= 0.022°) | 함태훈 params.yaml `control.sensor` 임시값과 같음 — A2 엔코더 사양 오면 교체 |
| `tau_sigma_Nm` | 0 | 0.5 | 토크 측정 잡음, 식별 리허설과 같은 값 |
| `payload` | 없음 | `{"left": 3.0}` | 플랜트에만 짐 추가(제어기 `gravity()` 는 모름) |

**상위 주기**: `twin.due(hz)` 가 관절 틱 기준으로 「이번이 그 주기 차례인가」를 알려 준다 — 1 kHz 에서 WBC 500 Hz = 2틱마다, 계획 50 Hz = 20틱마다(`twin/example.py`). 시뮬 시각만 쓰므로 PC 속도와 무관하게 같은 결과가 나온다. 실기에서는 같은 분주를 실시간 루프가 지키고, 트윈은 그 루프가 지켜야 할 기준을 준다.

## 6. 검증 (tests/test_twin.py, 9개 통과)

| 항목 | 트윈 | 기준 |
|---|---|---|
| 정지 유지(중력 FF) 5 s | 오차 0.000°, 토크 −25.40 · 0.00 · −0.25 · 2.99 N·m | 함태훈 E1 같음 |
| FF 없음 처짐 pitch | 3.63° | 이론 25.40/400 = 3.64° |
| 직선 추종 1 kHz · 지연 0 | 7.44 mm · 0.071° (position 7.63 mm · 0.745°) | 함태훈 E2 같음 |
| 발산 지연 한계 | 1 kHz 15 ms · 100 Hz 10 ms 에서 처음 발산 | `delay_w11.md` §3 |
| 지연 · 시각 · 분주 | t − t_meas = 지연, 40틱 중 500 Hz 20 · 50 Hz 2 | — |

## 7. 실기 · Isaac Lab 대응과 남은 일

| 트윈 | 실기(B2) | Isaac Lab |
|---|---|---|
| torque 모드 `cmd` | 드라이버 위치 · 속도 · 게인 · FF 토크 명령(통신 필드는 A2 · B2 규약 확정 후 1:1 매핑) | `IdealPDActuator` (stiffness = kp, damping = kd) + effort FF |
| position 모드 | — | `ImplicitActuator` |
| `fb_delay_s` · `enc_bits` | 통신 · 드라이버 실측으로 교체 | `DelayedPDActuator` · 관측 노이즈 |

- **A팀 · B2 확인 필요**: 관절 ↔ 드라이버 주소(CAN ID 등), 드라이버 내부 PD 주기, 엔코더 비트 수, IMU 장착 위치 → 받으면 §2 · §5 갱신(함태훈 ICD 대조표 통신 행과 같은 항목)
- (12/3 정정, 함태훈 지적) `SensorModel` 은 t · q · dq · τ 를 **같이** 지연 → 제어 루프 기준(명령은 지금, 측정만 늦음)으로는 맞지만, 식별에 필요한 **상대 지연**(엔코더 q 만 토크보다 늦음)은 만들지 않음 → 그대로 sysid 「가짜 실측」에 바꿔 끼우면 지연 효과가 사라짐. 13주차에 채널별 지연(`delay_q_s` · `delay_dq_s` · `delay_tau_s`, 기본 = 지금처럼 같음) 추가 예정
