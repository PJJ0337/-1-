// CDR B1 박종진 담당 슬라이드(자료 2 · 4 · 6 + 5 지연 한계 · 7 계획) 생성 — pptxgenjs
// 테마 = 함태훈 CDR_B1_함태훈_자료1_3_5.pptx 와 같은 색 · 글꼴(합칠 때 그대로 붙게). 숫자 출처는 각 슬라이드 노트 · 각주
// 실행: node b1/docs/cdr/build_cdr_pjj.js  (저장소 루트, NODE_PATH 에 pptxgenjs)
const path = require("path");
const fs = require("fs");
const pptxgen = require("pptxgenjs");
const ROOT = path.resolve(__dirname, "..", "..", "..");
const OUT = path.join(__dirname, "CDR_B1_박종진_자료2_4_6.pptx");
const SKILL = process.env.PPTX_SKILL;
const delay = JSON.parse(fs.readFileSync(path.join(ROOT, "scenarios/results/delay_w11.json"), "utf-8").replace(/-?Infinity|NaN/g, "null"));  // 파이썬 json 의 NaN · Infinity(발산)

const THEME = {
  name: "B1 CDR", headFontFace: "Malgun Gothic", bodyFontFace: "Malgun Gothic",
  colors: { dk1: "1C2430", lt1: "FFFFFF", dk2: "1F3A4D", lt2: "EEF2F4", accent1: "E07A1F", accent2: "2E8B8B",
            accent3: "8A96A3", accent4: "C2410C", accent5: "4E6E81", accent6: "D9E2E8", hlink: "2E8B8B", folHlink: "4E6E81" },
};
const HX = THEME.colors;
const pres = new pptxgen();
pres.layout = "LAYOUT_16x9"; // 10 × 5.625 in (함태훈 덱과 같음)
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
pres.author = "박종진"; pres.title = "B1 CDR — 작업공간 · 시나리오 · 실기 연계 (박종진)";
const C = pres.SchemeColor;
const FOOT = "B1 모델링 · 시뮬레이션 · CDR · 동결 태그 cdr-b1 · 박종진";

pres.defineSlideMaster({
  title: "B1_TITLE", background: { color: C.text2 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 1.55, w: 8.8, h: 1.0, fontSize: 30, bold: true, color: C.background1, valign: "bottom" }, text: "" } },
    { placeholder: { options: { name: "body", type: "body", x: 0.6, y: 2.75, w: 8.8, h: 1.6, fontSize: 13, color: C.background2, valign: "top" }, text: "" } },
  ],
});
pres.defineSlideMaster({
  title: "B1_CONTENT", background: { color: C.background1 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.45, y: 0.22, w: 9.1, h: 0.6, fontSize: 22, bold: true, color: C.text2, align: "right", valign: "middle" }, text: "" } },
    { text: { text: FOOT, options: { x: 0.45, y: 5.22, w: 7, h: 0.3, fontSize: 9, color: C.accent3 } } },
  ],
  slideNumber: { x: 9.0, y: 5.22, w: 0.55, h: 0.3, fontSize: 9, color: C.accent3, align: "right" },
});

const SEC = ["표지", "자료 2 작업공간", "자료 4 시나리오 · 데이터", "자료 5 지연 한계", "자료 6 실기 연계", "자료 7 계획"];
let curSec = null;
function slide(sec, title) {
  if (sec !== curSec) { pres.addSection({ title: sec }); curSec = sec; }
  const s = pres.addSlide({ masterName: "B1_CONTENT", sectionTitle: sec });
  s.addText(title, { placeholder: "title" });
  return s;
}
function card(s, x, y, w, h, big, small, name, bigColor) {
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, fill: { color: C.background2 }, line: { color: C.background2 }, rectRadius: 0.06, objectName: name + "_bg" });
  s.addText([{ text: big, options: { fontSize: 22, bold: true, color: bigColor || C.accent1, breakLine: true } },
             { text: small, options: { fontSize: 10, color: C.text1 } }],
            { x: x + 0.12, y: y + 0.06, w: w - 0.24, h: h - 0.12, valign: "top", margin: 0, isTextBox: true, objectName: name });
}
const ASPECT = { "b1/models/v1/img/workspace_wb.png": 1950 / 598, "scenarios/img/pick_frames.png": 1790 / 330 };  // 폭 / 높이
function img(s, rel, x, y, w, alt) {
  s.addImage({ path: path.join(ROOT, rel), x, y, w, h: w / ASPECT[rel], altText: alt });
}
const TH = (t) => ({ text: t, options: { bold: true, color: C.background1, fill: { color: C.text2 } } });
function table(s, rows, x, y, w, colW, fs) {
  s.addTable(rows, { x, y, w, colW, fontSize: fs || 10, color: C.text1, border: { type: "solid", pt: 0.5, color: HX.accent6 },
                     margin: [2, 4, 2, 4], valign: "middle", autoPage: false });
}

// 1 ─ 표지
{
  pres.addSection({ title: SEC[0] }); curSec = SEC[0];
  const s = pres.addSlide({ masterName: "B1_TITLE", sectionTitle: SEC[0] });
  s.addText("B1 CDR — 작업공간 · 시나리오 · 실기 연계", { placeholder: "title" });
  s.addText([
    { text: "CDR 자료 2 · 4 · 6 (+ 5 지연 한계 · 7 13 ~ 16주 계획)", options: { breakLine: true } },
    { text: "박종진 (B1 모델링 · 시뮬레이션) · 2026. 12. 3.", options: { breakLine: true } },
    { text: "모든 숫자 = 동결 모델 cdr-b1 (b1.xml md5 b4a314ad5c) · 회귀 36/36", options: { breakLine: true } },
    { text: "재현: python tools/rebuild_and_test.py · python scenarios/run_delay_w11.py" },
  ], { placeholder: "body" });
  s.addNotes("박종진 담당 부분입니다. 함태훈 자료 1 · 3 · 5 와 같은 동결 모델 cdr-b1 기준이고, 회귀 테스트 36개가 이 모델에서 모두 통과합니다. 작업공간과 전신 IK, 집기 시나리오와 시연 데이터, 실기 연계(트윈 API · Isaac 명세), 그리고 11주차 제어 주기 · 지연 한계와 13 ~ 16주 계획을 다룹니다.");
}

// 2 ─ 자료 2 작업공간 · 전신 IK
{
  const s = slide(SEC[1], "2. 작업공간 — 팔만으로는 부족, 전신(베이스 + 팔)이면 됨");
  card(s, 0.45, 1.0, 2.9, 1.05, "0 → 10 / 13", "A팀 지적 13목표 도달: 팔만 → 전신 (남은 3개 = 높이 0.606 m 미만 · 베이스로도 불가)", "kpi_13");
  card(s, 3.55, 1.0, 2.9, 1.05, "13 → 100 %", "무작위 위치 300개 IK 수렴률 (위치 + 아래로 150개: 0 → 78 %)", "kpi_rand");
  card(s, 6.65, 1.0, 2.9, 1.05, "0.149 → 0.464 m", "테이블(z 0.7 ~ 0.8 m) 안쪽 도달 깊이, 베이스 옆면 붙이기 yaw −90°", "kpi_depth");
  img(s, "b1/models/v1/img/workspace_wb.png", 0.45, 2.2, 9.1, "높이별 테이블 안쪽 도달 깊이 팔만 대 전신, 베이스 yaw 별 깊이, 위에서 본 끝점 분포");
  s.addText("근거: b1/models/v1/results/workspace_wb.md · wb_ik_compare.md (7주차), 회귀 test_ik 13목표 · 수렴률 통과(cdr-b1)", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("팔이 4자유도라 팔만으로는 A팀이 지적한 13개 목표 중 하나도 못 닿았습니다. 베이스를 같이 움직이는 전신 IK로 10개가 닿고, 남은 3개는 바닥에서 0.606 m 아래라 베이스로도 높이를 못 바꿔 불가합니다. 무작위 300개 위치는 13 %에서 100 %로, 테이블 안쪽 깊이는 베이스를 옆으로 붙이면 0.149에서 0.464 m까지 늘어납니다. 대신 위에서 수직으로 내려 집는 자세는 끝점 높이 0.605 ~ 0.992 m 대역에서만 가능합니다.");
}

// 3 ─ 자료 2 · 4 도달 제한 세 방안
{
  const s = slide(SEC[1], "2. 도달 제한 · 짐 제한 — 3 kg 에서는 둘 다 걸리지 않음");
  const rows = [
    [TH("방안 (짐 3 kg, seed 0 ~ 19)"), TH("성공"), TH("사이클 s"), TH("베이스 경로 m"), TH("필요 pitch N·m")],
    ["제한 없음 (= 짐 · 도달 auto)", "19/20", "24.53", "2.06", "48.85 (동결)"],
    ["① 짐 2 kg 강제", "19/20", "24.52", "2.06", "42.43"],
    ["② 도달 r ≤ 0.37 m 강제", "17/20", "24.36", "1.99", "35.45"],
    ["② 도달 r ≤ 0.35 m 강제", "0/20", "—", "—", "—"],
  ];
  table(s, rows, 0.45, 1.0, 5.6, [2.15, 0.6, 0.75, 0.95, 1.15], 10);
  card(s, 6.3, 1.0, 3.25, 1.2, "r ≤ 0.385 m", "수직 하강 집기 자세의 어깨 → 파지 중심 수평 거리 최대(18,471자세). 이 범위만 쓰면 20 % 유지 최대 짐 RI85 9.89 · TQ 20.26 kg", "kpi_r");
  card(s, 6.3, 2.35, 3.25, 1.05, "48.6 %", "최소 여유율(필요 대비) RI85 pitch, 3 kg · 동결 최악 자세 — 함태훈 자료 3", "kpi_margin", C.accent2);
  s.addText([
    { text: "잃는 것: 도달 제한을 강제하면 작업공간이 줄어 깊은 물체 계획 실패 · 다른 파지로 낙하(0.37 m 17/20, 0.35 m 놓는 목표 밖 0/20)", options: { bullet: true, breakLine: true } },
    { text: "결론: 「제한 없음 + 3 kg」 기본값으로 동결, 두 방안은 params.yaml 플래그로 남김(결정 시 한 줄 + 회귀)", options: { bullet: true } },
  ], { x: 0.45, y: 2.85, w: 5.6, h: 1.05, fontSize: 11, color: C.text1, valign: "top", paraSpaceAfter: 4, isTextBox: true });
  img(s, "scenarios/img/pick_frames.png", 0.45, 3.95, 5.0, "seed 6 상자 2.9 kg 집기 네 장면: 접근, 파지, 이동, 후퇴");
  s.addText("근거: scenarios/results/limits_w10.md (10주차), 함태훈 freeze_cdr.md · 회귀 test_scenario", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("10주차에 도달 제한과 짐 제한을 플래그로 구현해 같은 20개 seed로 돌렸습니다. 3 kg 목표에서는 자동값이 걸리지 않아 제한 없음과 결과가 같습니다. 집기는 팔이 거의 수직인 자세라 수평 거리 0.385 m 안에서 일어나서 정적 최악 자세보다 토크가 훨씬 작습니다. 도달 제한을 강제로 0.37 m로 걸면 작업공간이 줄어 17/20으로 떨어지는 게 비용입니다. 필요 토크 48.85는 함태훈 동결값입니다.");
}

// 4 ─ 자료 4 집기 시나리오 · 시연 데이터 · BC
{
  const s = slide(SEC[2], "4. 집기 · 시연 데이터 · BC — 전문가는 충분, 학습 정책은 아직");
  card(s, 0.45, 1.0, 2.2, 1.05, "19/20", "무작위 집기 20회 (실패 1 = IK 해 없음), 목표 오차 평균 6.0 · 최대 13.6 mm", "kpi_pick");
  card(s, 0.45, 2.15, 2.2, 1.05, "100/100", "시연 수집 성공 · 재생 비트 단위 일치(qpos 차 0), 123,040 스텝 50 Hz", "kpi_data", C.accent2);
  card(s, 0.45, 3.3, 2.2, 1.05, "0/25", "BC 성공, 명령 지연 20 ms(1주기) — 전문가는 40 ms 도 40/40", "kpi_bc", C.accent4);
  s.addChart(pres.charts.BAR, [{ name: "성공률 %", labels: ["전문가", "BC", "BC+DART", "BC+DART+청킹25", "같은 정책 · 랜덤화(B1)", "같은 정책 · 함태훈 랜덤화"], values: [98, 0, 0, 36, 24, 8] }], {
    x: 2.85, y: 1.0, w: 6.7, h: 3.4, barDir: "bar", chartColors: [HX.accent5], showValue: true, dataLabelPosition: "outEnd", dataLabelFontSize: 10, dataLabelColor: HX.dk1,
    dataLabelFormatCode: '0"%"', valAxisMaxVal: 110, valAxisMinVal: 0, valAxisHidden: true, valGridLine: { style: "none" }, catGridLine: { style: "none" },
    catAxisLabelFontSize: 10, catAxisLabelColor: HX.dk1, catAxisLabelFontFace: "+mn-lt", dataLabelFontFace: "+mn-lt", catAxisOrientation: "maxMin",
    showLegend: false, showTitle: true, title: "집기 성공률 (평가 seed 50개)", titleFontSize: 12, titleColor: HX.dk2, titleFontFace: "+mj-lt", objectName: "chart_bc",
  });
  s.addText("BC 민감 = 지연 · 테이블 낮음 · 팔 질량 → 지연 실측(14주차) 뒤 「지연 0 ~ 실측 × 2」 랜덤화 재수집이 다음 후보", { x: 2.85, y: 4.45, w: 6.7, h: 0.45, fontSize: 10, color: C.text1, isTextBox: true, margin: 0 });
  s.addText("근거: scenarios/results/pick20.md · collect.md (8주차), policies/results/eval.md · eval_taehoon.md (9주차), 함태훈 bc_eval_pjj.md", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("상태기계 전문가 정책은 무작위 20회 중 19회 성공하고, 시연 100개를 모두 성공시켜 저장 action 만으로 재생하면 비트 단위로 같습니다. 이 데이터로 행동 복제(BC)를 학습하면 그냥은 0 %, DART 노이즈와 액션 청킹 25를 더해 36 %입니다. 함태훈 랜덤화 범위에서는 8 %로 떨어지고, 특히 명령 지연 20 ms에서 0/25입니다. 그래서 CDR 결론은 전문가 정책 기준이고, BC는 지연 실측 뒤 랜덤화 재수집이 다음 과제입니다.");
}

// 5 ─ 자료 5 보완: 주기 × 지연 한계
{
  const s = slide(SEC[3], "5. 제어 주기 × 지연 — 발산 한계 15 ms, 권장 상한 5 ms");
  const L = delay.limit;
  s.addChart(pres.charts.BAR, [
    { name: "통일 게인", labels: ["1 kHz", "500 Hz", "100 Hz"], values: [L["1000"], L["500"], L["100"]] },
    { name: "kp · kd × 0.5", labels: ["1 kHz", "500 Hz", "100 Hz"], values: [delay.limit_adj["1000"].both_half, delay.limit_adj["500"].both_half, delay.limit_adj["100"].both_half] },
  ], {
    x: 0.45, y: 1.0, w: 4.6, h: 3.0, barDir: "col", barGrouping: "clustered", chartColors: [HX.accent1, HX.accent3], showValue: true, dataLabelPosition: "outEnd",
    dataLabelFontSize: 10, dataLabelColor: HX.dk1, dataLabelFormatCode: '0" ms";;""', valAxisHidden: true, valGridLine: { style: "none" }, catGridLine: { style: "none" },
    catAxisLabelFontSize: 10, catAxisLabelColor: HX.dk1, catAxisLabelFontFace: "+mn-lt", dataLabelFontFace: "+mn-lt", valAxisMaxVal: 30, valAxisMinVal: 0,
    showLegend: true, legendPos: "b", legendFontSize: 10, legendFontFace: "+mn-lt", legendColor: HX.dk1,
    showTitle: true, title: "처음 발산하는 피드백 지연", titleFontSize: 12, titleColor: HX.dk2, titleFontFace: "+mj-lt", objectName: "chart_delay",
  });
  const G = {}; delay.grid.forEach((r) => { G[`${r.mode}_${r.hz}_${r.delay_ms}`] = r; });
  const cell = (k) => (G[k].diverged ? "발산" : G[k].q_err_max_deg.toFixed(3) + "°");
  const rows = [[TH("torque 모드 관절 오차"), TH("0 ms"), TH("2"), TH("5"), TH("10")]];
  for (const hz of [1000, 500, 100]) rows.push([`${hz} Hz`, ...[0, 2, 5, 10].map((d) => cell(`torque_${hz}_${d}`))]);
  rows.push(["position · 명령 지연 1 kHz", ...[0, 2, 5, 10].map((d) => cell(`position_1000_${d}`))]);
  table(s, rows, 5.3, 1.0, 4.25, [1.65, 0.65, 0.65, 0.65, 0.65], 10);
  s.addText([
    { text: "한계 관절 = 팔꿈치(관성 최소 0.158 kg·m²): 이론 τ* = 위상 여유 69.8° ÷ 교차 74 rad/s = 16.5 ms, ZOH 반 주기만큼 줄어듦(100 Hz −5 ms)", options: { bullet: true, breakLine: true } },
    { text: "한계 아래서는 끝점 오차 7.4 mm 그대로(CLIK 가 지배) — 성능이 서서히가 아니라 절벽처럼 무너짐", options: { bullet: true, breakLine: true } },
    { text: "지연이 크면 kp · kd 를 같이 낮춤(× 0.5 → 24 ms). kd 만 낮추면 +1 ms, kd × 1.5 는 발산", options: { bullet: true } },
  ], { x: 5.3, y: 2.55, w: 4.25, h: 2.3, fontSize: 10, color: C.text1, valign: "top", paraSpaceAfter: 4, isTextBox: true });
  s.addText("근거: scenarios/results/delay_w11.md · run_delay_w11.py (11주차, 7주차 경로 A 전신 W 10 · 엔코더 14 bit), 1 kHz 지연 0 = 함태훈 7.44 mm · 0.071° 일치", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("함태훈 자료 5의 「박종진 실험 대기」 칸을 채우는 결과입니다. 토크 모드에서 측정값이 늦게 들어오면 1 kHz와 500 Hz는 15 ms, 100 Hz는 10 ms에서 처음 발산합니다. 한계를 정하는 건 관성이 가장 작은 팔꿈치이고, 위상 여유를 교차 주파수로 나눈 이론값 16.5 ms와 맞습니다. 한계 아래에서는 끝점 오차가 거의 그대로라 실기에서 서서히 나빠지는 게 아니라 갑자기 무너질 수 있다는 점이 중요합니다. 그래서 설계 상한은 한계의 1/3인 5 ms로 제안합니다. 지연이 크면 kp와 kd를 함께 절반으로 낮추면 24 ms까지 버팁니다. position 모드에서 같은 지연을 명령에 넣으면 루프 밖이라 발산하지 않습니다.");
}

// 6 ─ 자료 6 트윈 API
{
  const s = slide(SEC[4], "6. 디지털 트윈 API — 실기와 같은 명령 · 상태로 B2 · B3 연결");
  const box = (x, y, w, h, t1, t2, fill, name, tc) => {
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, fill: { color: fill }, line: { color: fill }, rectRadius: 0.06, objectName: name + "_bg" });
    s.addText([{ text: t1, options: { bold: true, fontSize: 12, color: tc || C.background1, breakLine: true } }, { text: t2, options: { fontSize: 9.5, color: tc || C.background1 } }],
              { x: x + 0.08, y, w: w - 0.16, h, valign: "middle", align: "center", margin: 0, isTextBox: true, objectName: name });
  };
  box(0.45, 1.05, 1.9, 0.8, "계획 50 Hz", "목표 · 경로 (due(50))", C.accent5, "b_plan");
  box(2.75, 1.05, 1.9, 0.8, "WBC 500 Hz · B3", "q_des · dq_des · τ_ff", C.accent2, "b_wbc");
  box(5.05, 1.05, 2.0, 0.8, "관절 1 kHz · B2", "twin.step(cmd) → state", C.accent1, "b_joint");
  box(7.45, 1.05, 2.1, 0.8, "플랜트 · 측정 모델", "지연 · ZOH · 14 bit · 토크 잡음", C.text2, "b_plant");
  for (const [x1, x2] of [[2.35, 2.75], [4.65, 5.05], [7.05, 7.45]]) s.addShape(pres.shapes.LINE, { x: x1, y: 1.45, w: x2 - x1, h: 0, line: { color: HX.accent3, width: 1.5, endArrowType: "triangle" } });
  const rows = [
    [TH("cmd (관절 8개 · ICD 순서)"), TH("단위"), TH("state"), TH("단위")],
    ["mode  torque | position", "—", "t · t_meas (측정 시각)", "s"],
    ["q_des · dq_des", "rad · rad/s", "q (엔코더 양자화) · dq", "rad · rad/s"],
    ["kp · kd (기본 통일 게인)", "N·m/rad · N·m·s/rad", "tau (측정, 잡음 옵션)", "N·m"],
    ["tau_ff (gravity(q) = 짐 모름)", "N·m", "imu.gyro · imu.acc", "rad/s · m/s²"],
    ["base_vel  vx · vy · ωz", "m/s · rad/s", "base_pose · base_vel · sat", "m · rad"],
  ];
  table(s, rows, 0.45, 2.1, 6.0, [2.0, 1.1, 1.75, 1.15], 9.5);
  card(s, 6.7, 2.1, 2.85, 1.25, "소수점까지 일치", "함태훈 토크 모드: 정지 유지 −25.40 · 0 · −0.25 · 2.99 N·m, 직선 7.44 mm · 0.071°", "kpi_twin", C.accent2);
  card(s, 6.7, 3.5, 2.85, 1.2, "36 / 36", "회귀 테스트(트윈 9개 포함) cdr-b1 재빌드 md5 같음", "kpi_reg");
  s.addText("τ = clip(kp(q_des − q_m) + kd(dq_des − dq_m) + τ_ff, ±피크), 주기 동안 유지 — q_m 은 측정값. 실기에서 B2 드라이버가 받는 같은 필드", { x: 0.45, y: 4.3, w: 6.0, h: 0.5, fontSize: 10, color: C.text1, isTextBox: true, margin: 0 });
  s.addText("근거: twin/ · docs/twin_interface.md · tests/test_twin.py (11주차)", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("트윈 API는 step 한 번이 관절 루프 한 주기입니다. 명령과 상태의 필드 이름과 단위를 실기 드라이버와 같게 맞춰서, B2와 B3가 같은 코드를 트윈과 실기에 둘 다 붙일 수 있게 했습니다. 상태는 지연과 양자화가 들어간 측정값만 주고, 참값은 평가용 함수로만 봅니다. 상위 주기는 due 함수로 관절 틱을 나눠 지킵니다. 함태훈 토크 모드와 같은 식이라 정지 유지 토크와 직선 추종 오차가 소수점까지 같습니다. 통신 주소와 IMU 위치는 A팀 · B2 확인 대기입니다.");
}

// 7 ─ 자료 6 Isaac · 식별 연계
{
  const s = slide(SEC[4], "6. 실기 · Isaac Lab 이식 — 같은 인터페이스를 세 곳에");
  const rows = [
    [TH("요소"), TH("MuJoCo · 트윈 (지금)"), TH("실기 (B2, 14주차 ~)"), TH("Isaac Lab (실습 PC 배정 후)")],
    ["팔 구동", "torque 모드 motor + 외부 PD", "드라이버 위치 · 게인 · FF 명령", "IdealPDActuator (kp · kd 같은 값)"],
    ["대량 시뮬", "position 모드(암시 PD)", "—", "ImplicitActuator"],
    ["지연", "fb_delay_s · cmd_delay_s", "E9 실측(명령 → 엔코더)", "DelayedPDActuator"],
    ["관측 잡음", "엔코더 14 bit · τ σ 0.5 N·m", "드라이버 사양 · 실측", "관측 noise 항"],
    ["식별 리허설", "함태훈 sysid 가짜 실측 = SensorModel", "1축 벤치 → 2관절 (첫 2주)", "식별값으로 Event 범위 축소"],
    ["집기 과제", "pick_env · expert · 판정", "시연 테이블 E1 ~ E3", "명세 v0.2: Scene · 관측 12항 · 액션 4항 · Event"],
  ];
  table(s, rows, 0.45, 1.0, 9.1, [1.3, 2.6, 2.4, 2.8], 10);
  s.addText([
    { text: "함태훈 식별 리허설 정확도: 1축 J +0.4 % · 2관절 J_e +1.2 %(2단계) — 지연 10 ms 를 보정 안 하면 마찰 b 가 +5 % 틀림(0.84 vs 참 0.80) → 식별 전에 지연(E9)부터", options: { bullet: true, breakLine: true } },
    { text: "필드 · 단위를 한 벌로 고정했기 때문에, 실측값이 오면 트윈 생성자 인자와 actuator_params.json 만 바꾸고 나머지 코드는 그대로", options: { bullet: true } },
  ], { x: 0.45, y: 3.1, w: 9.1, h: 1.2, fontSize: 11, color: C.text1, valign: "top", paraSpaceAfter: 4, isTextBox: true });
  s.addText("근거: b1/docs/isaaclab_env_spec.md v0.2 (9주차), docs/twin_interface.md §7, 함태훈 docs/sysid_plan.md v0.3", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("트윈, 실기, Isaac Lab 세 곳이 같은 명령과 상태 정의를 쓰도록 대응표를 만들었습니다. Isaac 쪽은 9주차 이식 명세 v0.2가 집기 과제 전체를 Manager-Based 환경 항목으로 1:1 대응시켜 두었고, 액추에이터는 Ideal PD, 지연은 Delayed PD로 바로 옮깁니다. 함태훈 식별 리허설 결과상 지연을 먼저 재야 마찰 식별이 맞으므로, 14주차 첫 측정을 지연으로 잡았습니다.");
}

// 8 ─ 자료 7 13 ~ 16주 계획
{
  const s = slide(SEC[5], "7. 13 ~ 16주 계획 — MTR 에서 「모델 v1 검증」을 숫자로");
  const cols = [
    ["13주", "CDR 지적 반영", "트윈 v0.2 · 1축 벤치 트윈\n(함태훈: E1 ~ E3, 구동기 불필요)", C.accent5],
    ["14주", "지연 · 1축 실측", "E9 지연 → 게인 판정, B2 코드를 트윈 1축에서 먼저\n필요: RI85 1개 · 드라이버 로그", C.accent2],
    ["15주", "팔 조립 비교", "정지 유지 · 계단 응답 트윈 재생 vs 실측\n필요: 팔 조립(어깨 + 팔꿈치)", C.accent1],
    ["16주 MTR", "판정 · 인계", "V1 ~ V6 판정표, 트윈 v1.0 → B2 · B3\n태그 mtr-b1", C.text2],
  ];
  cols.forEach(([wk, head, body, col], i) => {
    const x = 0.45 + i * 2.32;
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y: 1.0, w: 2.12, h: 0.55, fill: { color: col }, line: { color: col }, rectRadius: 0.06, objectName: `wk${i}_bg` });
    s.addText(`${wk} · ${head}`, { x, y: 1.0, w: 2.12, h: 0.55, fontSize: 11.5, bold: true, color: C.background1, align: "center", valign: "middle", margin: 0, isTextBox: true, objectName: `wk${i}` });
    s.addText(body, { x, y: 1.62, w: 2.12, h: 1.05, fontSize: 9.5, color: C.text1, valign: "top", margin: 2, isTextBox: true, fill: { color: C.background2 }, objectName: `wk${i}_body` });
  });
  const rows = [
    [TH("MTR 판정 기준(제안)"), TH("기준"), TH("왜 이 숫자")],
    ["V1 링크 질량 저울 vs 모델", "≤ 5 %", "팔 질량 +41.7 % 까지 20 % 유지 → 결론 불변"],
    ["V2 PD 만 정지 처짐(예측 3.63°)", "차 ≤ 0.5°", "≈ 중력 토크 3.5 N·m = RI85 정격 5 %"],
    ["V3 1축 응답 각도 RMS · 계단", "≤ 1° · ≤ 20 %", "식별 정확도 ~1 %, 남는 차 = 백래시 · 유연성"],
    ["V4 루프 지연", "≤ 5 ms", "발산 한계 15 ms 의 1/3 (넘으면 kp · kd × 0.5)"],
    ["V5 · V6 트윈 ↔ 실기 필드 · 회귀", "100 % · 전체 통과", "같은 코드가 둘 다에서 돌고 결론 테스트 통과"],
  ];
  table(s, rows, 0.45, 2.8, 9.1, [2.9, 1.5, 4.7], 10);
  s.addText("조건(함태훈 일정 대조): 구동기 1개 14주차 시작 · 팔 조립 15주차 시작까지 와야 MTR 전 측정 완료 — 늦으면 리허설 정확도 + E1 ~ E3 로 판정 요청", { x: 0.45, y: 4.65, w: 9.1, h: 0.32, fontSize: 9.5, color: C.accent4, isTextBox: true, margin: 0 });
  s.addText("근거: b1/docs/cdr/b1_plan_w13_16.md, 함태훈 b1_risk_register.md R7 · 2절", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("13 ~ 16주는 MTR에서 모델 v1 검증을 숫자로 판정하는 게 목표입니다. 제안하는 기준은 여섯 가지이고, 각 숫자는 그 차이가 나도 CDR 결론이 안 바뀌는 크기로 정했습니다. 예를 들어 질량 5 %는 팔 질량이 41.7 % 늘어도 토크 여유가 유지된다는 함태훈 결과에서, 지연 5 ms는 오늘 보인 발산 한계 15 ms의 1/3에서 나왔습니다. 일정의 전제는 구동기 1개가 14주차, 팔 조립이 15주차 시작까지 오는 것입니다.");
}

// 9 ─ 예상 질문 대비: 신뢰도 낮은 가정
{
  const s = slide(SEC[5], "7. 가장 불확실한 가정 3개와, 틀리면 바뀌는 결론");
  const items = [
    ["그리퍼 사양", "0.9 kg · 손가락당 40 N · 패드 μ 1.0 (가정)", "집기 성공률 — μ 0.2 에서 30/40, 3 kg 경계 μ 0.37", "E2 · E4 (13 · 14주)"],
    ["링크 질량 · COM", "BOM 없음, CAD + Al 밀도", "토크 여유 — 단, RI85 +41.7 % 까지 20 % 유지라 바뀔 가능성 낮음", "V1 저울 (14주)"],
    ["구동기 동특성", "로터 관성만 · 마찰 0 · 지연 0", "게인 · 지연 한계 15 ms, BC(지연 20 ms 0/25), 마찰 2 N·m 면 관절 오차 0.745 → 1.04°", "E5 · E6 · E9 (14주)"],
  ];
  items.forEach(([h, now, risk, when], i) => {
    const y = 1.0 + i * 1.28;
    s.addShape(pres.shapes.OVAL, { x: 0.45, y: y + 0.15, w: 0.6, h: 0.6, fill: { color: [C.accent1, C.accent2, C.accent4][i] }, line: { color: C.background1 }, objectName: `n${i}_bg` });
    s.addText(String(i + 1), { x: 0.45, y: y + 0.15, w: 0.6, h: 0.6, fontSize: 18, bold: true, color: C.background1, align: "center", valign: "middle", margin: 0, isTextBox: true, objectName: `n${i}` });
    s.addText([{ text: h, options: { bold: true, fontSize: 13, color: C.text2, breakLine: true } }, { text: now, options: { fontSize: 10, color: C.accent5 } }],
              { x: 1.25, y, w: 2.6, h: 0.9, valign: "middle", margin: 0, isTextBox: true, objectName: `h${i}` });
    s.addText([{ text: "틀리면: ", options: { bold: true } }, { text: risk, options: { breakLine: true } }, { text: "확인: ", options: { bold: true } }, { text: when }],
              { x: 4.0, y, w: 5.55, h: 0.9, fontSize: 10.5, color: C.text1, valign: "middle", fill: { color: C.background2 }, margin: 6, isTextBox: true, objectName: `r${i}` });
  });
  s.addText("근거: 함태훈 9주차 민감도 · freeze_cdr §4, 11주차 torque_mode.md · delay_w11.md, b1_plan_w13_16.md §4", { x: 0.45, y: 4.98, w: 9.1, h: 0.24, fontSize: 9, color: C.accent5, isTextBox: true, margin: 0 });
  s.addNotes("구술 질문 1번 대비입니다. 가장 불확실한 건 그리퍼 사양으로, 틀리면 집기 성공률이 직접 바뀝니다. 링크 질량은 BOM이 없지만 41.7 %까지 여유가 있어 토크 결론이 바뀔 가능성은 낮습니다. 구동기 동특성은 지금 마찰과 지연을 0으로 두고 있어서 게인과 지연 한계, 특히 학습 정책 성능이 바뀔 수 있고, 14주차 측정으로 확인합니다.");
}

(async () => {
  await pres.writeFile({ fileName: OUT });
  const { applyTheme } = require(path.join(SKILL, "scripts", "apply_theme.js"));
  await applyTheme(OUT, THEME);
  console.log("written", OUT);
})();
