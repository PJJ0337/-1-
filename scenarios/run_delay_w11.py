"""week11 | 제어 주기 × 지연 실험 — 7주차 직선 추종을 트윈 API(twin/)로 다시 돌림 (박종진, B1)

조건 (노션 10·11·12주차 커리큘럼 §2 월요일 실습)
  경로 A: z 0.75 m 전방 직선 x 0.30 → 0.80 m(y 0.287), 5차 4 s + 정지 1 s, 전신 W 10, CLIK 100 Hz(K 10 1/s, λ 0.03) — 7주차 w07_wb_rrc 와 같음
  관절 루프: torque 모드(motor + 외부 PD + 중력 FF, 함태훈 72dd660 과 같은 식) — 주기 1 kHz · 500 · 100 Hz(ZOH) × 피드백 지연 0 · 2 · 5 · 10 ms
  측정: 엔코더 14 bit(0.022°), 속도 = 지연된 참값. 게인 = 통일 게인(pitch 400·31 / roll 350·27.5 / yaw 300·15 / elbow 300·11), q̇_des 포함
  비교: position 모드(시뮬 내부 암시 PD)에 같은 지연을 「명령 지연」으로 — 피드백 루프 밖이라 발산하지 않음을 확인
  발산 판정: 이동 중 관절 오차 > 10° 또는 NaN. 지연 한계 = 주기마다 1 ms 단위로 올려 처음 발산하는 지연(이분 탐색, 단조 가정은 앞뒤 1 ms 로 확인)
  게인 조정: 한계 근처 지연에서 kp · kd 배수를 바꿔 다시 실행
출력: scenarios/results/delay_w11.{md,json}, scenarios/img/delay_w11.png    실행: python scenarios/run_delay_w11.py (~3 분)
"""
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "b1", "models", "v1", "scripts"))
from twin import B1Twin, KD0, KP0, make_cmd  # noqa: E402
import ik  # noqa: E402
from wb_ik import limit_avoid, wb_jacobian, wb_weights, wdls  # noqa: E402

RES_DIR = os.path.join(HERE, "results"); IMG_DIR = os.path.join(HERE, "img")
P0, P1 = np.array([0.30, 0.2867, 0.75]), np.array([0.80, 0.2867, 0.75])
HZ_PLAN = 100; KCL = 10.0; LAM = 0.03; T_SET, T_PATH, T_HOLD = 0.5, 4.0, 1.0; W = 10; ENC = 14
DIVERGE_DEG = 10.0


def quintic(T, t):
    s = np.clip(t / T, 0, 1)
    return 10 * s**3 - 15 * s**4 + 6 * s**5, (30 * s**2 - 60 * s**3 + 30 * s**4) / T


def line(mode="torque", hz=1000, delay_ms=0, kp_x=1.0, kd_x=1.0, enc=ENC, keep=False):
    fb, cd = (delay_ms / 1e3, 0.0) if mode == "torque" else (0.0, delay_ms / 1e3)
    tw = B1Twin(mode, joint_hz=hz, fb_delay_s=fb, cmd_delay_s=cd, enc_bits=enc)
    m, d = tw.m, tw.d
    q0 = ik.solve_ik(m, d, "left", P0).q.copy()
    qall = np.zeros(8); qall[:4] = q0; s = tw.reset(qall)
    Wt = wb_weights(True, W, W); sid = m.site("left_ee").id
    L = np.linalg.norm(P1 - P0); dv = (P1 - P0) / L
    jid = [m.joint(f"left_{a}_joint").id for a in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")]
    lo, hi = m.jnt_range[jid, 0], m.jnt_range[jid, 1]
    kp, kd = KP0 * kp_x, KD0 * kd_x
    q = q0.copy(); qd = np.zeros(4); bv = np.zeros(3)
    E, EQ, TQ, TT = [], [], [], []
    n_tick = int(round((T_SET + T_PATH + T_HOLD) * hz)); plan_every = hz // HZ_PLAN if hz >= HZ_PLAN else 1
    diverged = False
    for k in range(n_tick):
        t = k / hz
        if k % plan_every == 0:                                    # 계획(CLIK) 100 Hz — 7주차와 같은 식 (끝점 = 플랜트 FK, 7주차 동일)
            ss, sd = quintic(T_PATH, max(t - T_SET, 0.0)); xr = P0 + dv * L * ss; xdr = dv * L * sd if t >= T_SET else np.zeros(3)
            xc = xdr + KCL * (xr - d.site_xpos[sid]); J, _ = wb_jacobian(m, d, "left", True); Jw = wdls(J, Wt, LAM)
            qdot = Jw @ xc + (np.eye(len(Wt)) - Jw @ J) @ limit_avoid(m, d, "left", True, k=0.5)
            sc = max(np.abs(qdot[-4:]).max() / 3.0, np.linalg.norm(qdot[:2]) / 1.5, abs(qdot[2]) / (np.pi / 2), 1.0); qdot /= sc
            q = np.clip(q + qdot[-4:] / HZ_PLAN, lo, hi); qd = qdot[-4:]; bv = qdot[:3]
        qdes = np.r_[q, np.zeros(4)]; dqdes = np.r_[qd, np.zeros(4)]
        tff = tw.gravity(s["q"]) if mode == "torque" else None
        s = tw.step(make_cmd(mode, q_des=qdes, dq_des=dqdes, kp=kp, kd=kd, tau_ff=tff, base_vel=bv))
        tr = tw.truth()
        if not np.all(np.isfinite(tr["q"])):
            diverged = True; break
        eq = np.degrees(np.abs(tr["q"][:4] - q)).max()
        tp = (k // plan_every) * plan_every / hz                   # 이 계획 블록 시작 시각
        if (k + 1) % plan_every == 0 and T_SET < tp <= T_SET + T_PATH:   # 7주차 정의: 계획 블록 끝 상태 vs 블록 시작 기준점
            E.append(np.linalg.norm(d.site_xpos[sid] - xr)); EQ.append(eq)
        if keep: TQ.append(tr["tau"][:4]); TT.append(t)
        if eq > DIVERGE_DEG and t > 0.2:
            diverged = True; break
    E = np.array(E) * 1e3 if E else np.array([np.inf])
    r = dict(mode=mode, hz=hz, delay_ms=delay_ms, kp_x=kp_x, kd_x=kd_x, enc_bits=enc, diverged=diverged,
             e_max_mm=float(np.nanmax(E)), e_rms_mm=float(np.sqrt(np.nanmean(E**2))), q_err_max_deg=float(max(EQ) if EQ else np.nan),
             e_final_mm=float(np.linalg.norm(d.site_xpos[sid] - P1) * 1e3) if not diverged else float("nan"), sat=int(tw.sat))
    if keep: r["_trace"] = (np.array(TT), np.array(TQ))
    return r


def limit(hz, kp_x=1.0, kd_x=1.0, lo=0, hi=120):
    """처음 발산하는 지연 [ms] (lo 안정 · hi 발산 가정, 1 ms 단위 이분 탐색)"""
    assert not line("torque", hz, lo, kp_x, kd_x)["diverged"]
    if not line("torque", hz, hi, kp_x, kd_x)["diverged"]: return None
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if line("torque", hz, mid, kp_x, kd_x)["diverged"]: hi = mid
        else: lo = mid
    return hi


def theory():
    """연속 PD + 순수 지연: 관절 i 를 M ẍ = −kp x(t−τ) − kd ẋ(t−τ) 로 보면 교차 주파수 ω_c(|L(jω)| = 1)에서
       위상 여유 PM = π + ∠(kp + j kd ω_c) − π ... = atan(kd ω_c / kp) (M ω² 분모 위상 −π), 지연 한계 τ* = PM / ω_c.
       ZOH 는 반 주기 지연(T/2)을 더함 → 이산 한계 ≈ τ* − T/2.  M = 영점 자세 관성 대각(armature 포함)"""
    import mujoco
    tw = B1Twin("torque"); q0 = ik.solve_ik(tw.m, tw.d, "left", P0).q.copy(); qa = np.zeros(8); qa[:4] = q0; tw.reset(qa)
    Mf = np.zeros((tw.m.nv, tw.m.nv)); mujoco.mj_fullM(tw.m, tw.d, Mf); out = {}
    for i, a in enumerate(("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow")):
        Mi = Mf[tw.da[i], tw.da[i]]; kp, kd = KP0[i], KD0[i]
        # |kp + j kd w| = M w²  →  M² w⁴ − kd² w² − kp² = 0
        w2 = (kd**2 + np.sqrt(kd**4 + 4 * Mi**2 * kp**2)) / (2 * Mi**2); wc = np.sqrt(w2)
        pm = np.arctan2(kd * wc, kp); out[a] = dict(M=float(Mi), wc=float(wc), pm_deg=float(np.degrees(pm)), tau_ms=float(pm / wc * 1e3))
    return out


if __name__ == "__main__":
    T0 = time.time(); os.makedirs(RES_DIR, exist_ok=True); os.makedirs(IMG_DIR, exist_ok=True)
    R = dict(cond=dict(path="A z 0.75 x 0.30→0.80", plan_hz=HZ_PLAN, K=KCL, W=W, enc_bits=ENC, gains=dict(kp=KP0[:4].tolist(), kd=KD0[:4].tolist())))
    R["check"] = dict(no_quant_1k=line("torque", 1000, 0, enc=0), ham_ref_q_err_deg=0.071, ham_ref_e_max_mm=7.44)
    R["grid"] = [line(mo, hz, dl) for mo in ("torque", "position") for hz in (1000, 500, 100) for dl in (0, 2, 5, 10)]
    print("grid", time.time() - T0)
    R["limit"] = {hz: limit(hz) for hz in (1000, 500, 100)}
    print("limit", R["limit"], time.time() - T0)
    R["theory"] = theory()
    # 게인 조정: 주기별 한계 지연에서(발산 첫 지연), kd · kp 배수
    adj = []
    for hz, lim in R["limit"].items():
        if lim is None: continue
        for kp_x, kd_x in ((1, 1), (1, 0.5), (1, 0.25), (0.5, 0.5), (0.5, 1), (1, 1.5), (0.25, 0.25)):
            adj.append(line("torque", hz, lim, kp_x, kd_x))
    R["adjust"] = adj
    R["limit_adj"] = {hz: dict(kd_half=limit(hz, 1, 0.5), both_half=limit(hz, 0.5, 0.5)) for hz in (1000, 500, 100)}
    print("adj", time.time() - T0)
    tr = {f"{hz}_{dl}": line("torque", hz, dl, keep=True)["_trace"] for hz, dl in ((1000, 0), (1000, 10), (100, 10))}
    R["runtime_s"] = time.time() - T0
    json.dump(R, open(os.path.join(RES_DIR, "delay_w11.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=float)

    # ---------------------------------------------------------------- 표
    def cell(r):
        return "**발산**" if r["diverged"] else f"{r['e_max_mm']:.2f} / {r['e_rms_mm']:.2f} · {r['q_err_max_deg']:.3f}°"
    G = {(r["mode"], r["hz"], r["delay_ms"]): r for r in R["grid"]}
    c = R["check"]["no_quant_1k"]
    Lm = ["# 제어 주기 × 지연 — 7주차 직선 추종(경로 A, 전신 W 10) 트윈 API 재실행 (week11, 박종진) — 자동 생성 `scenarios/run_delay_w11.py`", "",
          f"관절 루프 torque 모드(motor + 외부 PD + 중력 FF, ZOH), 통일 게인 kp {KP0[:4].tolist()} · kd {KD0[:4].tolist()}, q̇_des 포함. 계획 CLIK {HZ_PLAN} Hz(K {KCL:g}). "
          f"엔코더 {ENC} bit(0.022°), 시뮬 1 ms, 어깨 a2_doc, 짐 0. 칸 = 이동 중 끝점 오차 최대 / RMS mm · 관절 추종 오차 최대 °. 발산 = 관절 오차 > {DIVERGE_DEG:g}°",
          "", f"- 교차 확인: 1 kHz · 지연 0 · 양자화 없음 = 끝점 최대 {c['e_max_mm']:.2f} mm · 관절 {c['q_err_max_deg']:.3f}° (함태훈 72dd660 torque 1 kHz q̇_des 포함 7.44 mm · 0.071°)",
          "", "## 1. torque 모드 — 피드백 지연(측정값이 늦게 옴, PD 루프 안)", "", "| 관절 주기 | 지연 0 ms | 2 ms | 5 ms | 10 ms |", "|---|---|---|---|---|"]
    for hz in (1000, 500, 100):
        Lm.append(f"| {hz} Hz | " + " | ".join(cell(G[("torque", hz, dl)]) for dl in (0, 2, 5, 10)) + " |")
    Lm += ["", "## 2. position 모드 — 같은 지연을 명령 지연으로(시뮬 내부 PD 는 1 ms 마다 참값 사용, 루프 밖)", "",
           "| 명령 주기 | 지연 0 ms | 2 ms | 5 ms | 10 ms |", "|---|---|---|---|---|"]
    for hz in (1000, 500, 100):
        Lm.append(f"| {hz} Hz | " + " | ".join(cell(G[("position", hz, dl)]) for dl in (0, 2, 5, 10)) + " |")
    th = R["theory"]
    Lm += ["", "## 3. 발산 지연 한계 (torque 모드, 통일 게인)", "", "| 관절 주기 | 처음 발산하는 피드백 지연 | 반 주기 ZOH 포함 루프 지연 |", "|---|---|---|"]
    for hz, lim in R["limit"].items():
        Lm.append(f"| {hz} Hz | **{lim} ms** | ≈ {lim + 500 / hz:.1f} ms |" if lim else f"| {hz} Hz | 120 ms 까지 발산 없음 | — |")
    Lm += ["", "이론(관절 하나 = 질량 M + PD + 순수 지연, 위상 여유 / 교차 주파수, 경로 시작 자세 관성 대각):", "",
           "| 관절 | M kg·m² | 교차 ω_c rad/s | 위상 여유 ° | 지연 한계 τ* ms |", "|---|---|---|---|---|"]
    for a, v in th.items():
        Lm.append(f"| {a} | {v['M']:.4f} | {v['wc']:.1f} | {v['pm_deg']:.1f} | {v['tau_ms']:.1f} |")
    Lm += ["", "## 4. 게인 조정 — 한계 지연(처음 발산)에서 kp · kd 배수", "", "| 관절 주기 · 지연 | kp × | kd × | 결과 |", "|---|---|---|---|"]
    for r in R["adjust"]:
        Lm.append(f"| {r['hz']} Hz · {r['delay_ms']} ms | {r['kp_x']:g} | {r['kd_x']:g} | {cell(r)} |")
    Lm += ["", "조정 후 지연 한계:", "", "| 관절 주기 | 통일 게인 | kd × 0.5 | kp · kd × 0.5 |", "|---|---|---|---|"]
    for hz, v in R["limit_adj"].items():
        Lm.append(f"| {hz} Hz | {R['limit'][hz]} ms | {v['kd_half']} ms | {v['both_half']} ms |")
    Lm += ["", f"실행 {R['runtime_s']:.0f} s"]
    open(os.path.join(RES_DIR, "delay_w11.md"), "w", encoding="utf-8").write("\n".join(Lm) + "\n")

    # ---------------------------------------------------------------- 그림
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    for f in ("Noto Sans CJK KR", "NanumGothic", "Malgun Gothic"):
        try:
            from matplotlib import font_manager; font_manager.findfont(f, fallback_to_default=False); plt.rcParams["font.family"] = f; break
        except Exception: pass
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.8)); col = {1000: "#2a78d6", 500: "#1baf7a", 100: "#eb6834"}
    for hz in (1000, 500, 100):
        ys = [G[("torque", hz, dl)]["q_err_max_deg"] if not G[("torque", hz, dl)]["diverged"] else np.nan for dl in (0, 2, 5, 10)]
        ax[0].plot([0, 2, 5, 10], ys, "o-", color=col[hz], label=f"torque {hz} Hz")
        yp = [G[("position", hz, dl)]["q_err_max_deg"] for dl in (0, 2, 5, 10)]
        ax[0].plot([0, 2, 5, 10], yp, "s--", color=col[hz], alpha=0.5, label=f"position {hz} Hz(명령 지연)")
    ax[0].set_yscale("log"); ax[0].set_xlabel("지연 ms"); ax[0].set_ylabel("관절 추종 오차 최대 °"); ax[0].set_title("주기 × 지연 (발산 = 점 없음, 100 Hz 10 ms)"); ax[0].legend(fontsize=7)
    hzs = [h for h in (1000, 500, 100) if R["limit"][h]]
    ax[1].bar([str(h) for h in hzs], [R["limit"][h] for h in hzs], color=[col[h] for h in hzs])
    for i, h in enumerate(hzs): ax[1].text(i, R["limit"][h], f"{R['limit'][h]} ms", ha="center", va="bottom")
    ax[1].set_xlabel("관절 루프 Hz"); ax[1].set_ylabel("처음 발산하는 피드백 지연 ms"); ax[1].set_title("발산 지연 한계 (통일 게인)")
    for key, cc in (("1000_0", "#2a78d6"), ("1000_10", "#eda100"), ("100_10", "#eb6834")):
        t, tq = tr[key]
        if len(t): ax[2].plot(t, tq[:, 0], color=cc, lw=1, label=f"{key.replace('_', ' Hz · ')} ms pitch")
    ax[2].set_xlabel("시간 s"); ax[2].set_ylabel("어깨 pitch 토크 N·m"); ax[2].set_title("토크 (torque 모드)"); ax[2].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(IMG_DIR, "delay_w11.png"), dpi=130)
    print(open(os.path.join(RES_DIR, "delay_w11.md"), encoding="utf-8").read())
