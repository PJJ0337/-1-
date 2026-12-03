"""트윈 API 사용 예제 — 3계층 주기(관절 1 kHz · WBC 500 Hz · 계획 50 Hz)로 왼팔 팔꿈치를 30° 굽혔다 펴기 (박종진, week11)

실행: python -m twin.example   (저장소 루트, ~2 s)
  계획 50 Hz : 다음 0.02 s 목표 관절각을 정한다(여기선 2 s 동안 5차 보간)
  WBC 500 Hz : 목표를 받아 q_des · dq_des · τ_ff(중력)를 만든다 — B3 자리
  관절 1 kHz : twin.step(cmd) — 실기에서는 B2 드라이버가 같은 cmd 를 받는다
"""
import numpy as np

from twin import B1Twin, make_cmd


def main(fb_delay_s=0.002, enc_bits=14):
    tw = B1Twin("torque", joint_hz=1000, fb_delay_s=fb_delay_s, enc_bits=enc_bits)
    q0 = np.zeros(8); q0[0] = np.radians(-30)          # 왼팔 pitch −30° 에서 시작
    s = tw.reset(q0)
    q_goal = q0.copy(); q_goal[3] = np.radians(30)    # 팔꿈치 +30°(전방 굽힘)
    plan = q0.copy(); cmd = make_cmd(q_des=q0)
    log = []
    for k in range(3000):                              # 3 s
        t = k / 1000
        if tw.due(50):                                 # 계획 50 Hz
            a = np.clip(t / 2.0, 0, 1); a = 10 * a**3 - 15 * a**4 + 6 * a**5
            plan = q0 + a * (q_goal - q0)
        if tw.due(500):                                # WBC 500 Hz (여기선 목표 그대로 + 중력 FF)
            cmd = make_cmd("torque", q_des=plan, tau_ff=tw.gravity(s["q"]))
        s = tw.step(cmd)                               # 관절 1 kHz
        log.append((s["t"], *np.degrees(tw.truth()["q"][[0, 3]]), *s["tau"][[0, 3]]))
    log = np.array(log)
    err = abs(log[-1, 2] - 30.0)
    print(f"끝 시각 {s['t']:.3f} s · 측정 시각 {s['t_meas']:.3f} s(지연 {1e3 * (s['t'] - s['t_meas']):.0f} ms) · "
          f"팔꿈치 {log[-1, 2]:.3f}°(목표 30°, 오차 {err:.3f}°) · pitch 토크 {log[-1, 3]:.2f} N·m · 포화 {s['sat']}회")
    return err


if __name__ == "__main__":
    main()
