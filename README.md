# 캡스톤디자인 — 홀로노믹 모바일 베이스 기반 전신 휴머노이드 (TEAM B · 서브팀 B1)

영남대학교 2026학년도 캡스톤디자인 프로젝트 저장소입니다.
B1 서브팀은 **모델링 · 시뮬레이션**(URDF/MJCF/USD 모델 구축, Isaac Sim/Isaac Lab 환경 세팅)을 담당합니다.

| 항목 | 내용 |
|---|---|
| 팀 / 서브팀 | TEAM B / B1 (모델링 · 시뮬레이션) |
| 구성원 | 박종진(22212289), 함태훈 |
| 담당 대학원생 | 김이겸 |
| 기간 | 1학기(1~16주: 기획·설계·모듈 검증) · 2학기(17~32주: 조립·통합·데모) |
| 대상 환경 | Ubuntu 24.04 · CUDA 12 · Isaac Sim 5.1 · Isaac Lab 2.3.2 (실습 PC 배정 전에는 Windows + MuJoCo) |

## 이 저장소가 평가에 쓰이는 방식

주차별 평가표의 **④ 문서화 · 주차 보고(15점)** 는 이 저장소를 근거로 채점됩니다.

- **개인 기여 로그가 공유 저장소에 없으면 ④는 척도 1(3점)** 로 처리됩니다. (기획서 공통 원칙 ①)
- 척도 4 조건: 기한 내 제출 + **수치 · 파일 · 저장소 태그가 연결되어 재현 가능**
- 척도 5 조건: 타인이 그대로 이어받아 작업할 수 있는 수준, 절차서 · BOM · ICD 갱신에 기여
- 그래서 매주 **`weekNN` 태그**를 금요일 제출 시점 커밋에 붙이고, 주간 보고서의 「산출물」 칸에는 노션 페이지 대신 **이 저장소의 파일 경로 + 태그**를 적습니다.

작성 규칙은 [CONTRIBUTING.md](CONTRIBUTING.md)를 따릅니다.

## 폴더 구조

```
.
├── README.md                  ← 이 문서 (저장소 개요 · 주차 인덱스)
├── CONTRIBUTING.md            ← 기여 로그 · 커밋 · 태그 규칙
├── requirements.txt           ← GPU 없는 실습 환경 (mujoco · usd-core · yourdfpy)
├── templates/
│   └── contribution_log.md    ← 주차별 기여 로그 양식
├── tools/
│   └── new_week.sh            ← 새 주차 폴더 생성 스크립트
├── members/                   ← 개인 기여 로그 (평가 ④의 근거)
│   ├── park-jongjin/          ← 박종진
│   │   ├── README.md          ← 개인 주차 인덱스
│   │   ├── week01/ week02/ …  ← 주차별 log.md + 산출물
│   │   ├── notes/             ← 학습 정리 (노션 → md 이전본)
│   │   └── reports/           ← 제출한 주간 활동 보고서 원본
│   └── ham-taehoon/           ← 함태훈
└── b1/                        ← B1 서브팀 공용 산출물 (모델 · ICD · 절차서)
    ├── models/{urdf,mjcf,usd}/
    ├── docs/icd/
    └── docs/procedures/
```

## 주차 인덱스

게이트 주차는 평가 가중치 ×2 입니다.

| 주차 | 게이트 | 태그 | 박종진 | 함태훈 | 비고 |
|---|---|---|---|---|---|
| 1주 | – | – | [log](members/park-jongjin/week01/log.md) | – | 저장소 개설 전 (노션을 기여 로그로 인정) |
| 2주 | **SRR (×2)** | [`week02`](../../tree/week02) (10/1 제출) | [log](members/park-jongjin/week02/log.md) | – | 저장소 개설 · MuJoCo · G1 분석 · 2링크 URDF · ICD v0 요청 초안 |
| 3주 | – | `week03` | [log](members/park-jongjin/week03/log.md) | – | MuJoCo 심화(MJCF 구성 · 구동 · URDF 로딩, 10/6 변경) · [MuJoCo 로딩 체크리스트](b1/docs/procedures/mujoco-urdf-loading-checklist.md) |
| 4주 | – | `week04` | [log](members/park-jongjin/week04/log.md) | – | CAD → v0 URDF · 링크 분할 · 가정값 표 |
| 5주 | – | `week05` | [log](members/park-jongjin/week05/log.md) | – | v1 양팔 + 홀로노믹 베이스 MJCF · 검증 5종 |
| 6주 | **PDR (×2)** | `week06` | [log](members/park-jongjin/week06/log.md) | – | 작업공간 · DLS IK · Isaac 임포트 패키지 · 토크 예산 |
| 7주 | – | `week07` | [log](members/park-jongjin/week07/log.md) | – | 전신 IK `wb_ik` · 작업공간 확장 · 토크 예산 B1 통합 |
| 8주 | – | `week08` | [log](members/park-jongjin/week08/log.md) | – | [접촉 집기 시나리오 · 시연 데이터](scenarios/README.md) (성공 19/20, 수집 100/100 · 재생 일치 · 데이터 명세 v1.0) |
| 9주 | – | `week09` | [log](members/park-jongjin/week09/log.md) | – | [BC 학습 · 평가](policies/README.md)(전문가 98 % · BC 0 → 36 %, DART + 청킹) · [Isaac Lab 환경 명세](b1/docs/isaaclab_env_spec.md) · [손목 2축 예측](members/park-jongjin/week09/wrist_prediction.md) |
| 10주 | – | `week10` | [log](members/park-jongjin/week10/log.md) | – | [도달 제한 · 세 방안 비교](scenarios/results/limits_w10.md)(3 kg = 제한 불필요, 19/20) · [회귀 테스트 26/26](docs/regression_report.md)(`tools/rebuild_and_test.py`) · `config/params.yaml`(함태훈) |
| 11주 | – | `week11` | [log](members/park-jongjin/week11/log.md) | – | [제어 주기 × 지연](scenarios/results/delay_w11.md)(발산 1 kHz 15 ms · 100 Hz 10 ms) · [트윈 API](docs/twin_interface.md) `twin/` · 회귀 36/36 |
| 12주 | **CDR ×2** | `week12` | [log](members/park-jongjin/week12/log.md) | – | [CDR 슬라이드 2 · 4 · 6](b1/docs/cdr/CDR_B1_박종진_자료2_4_6.pptx) · [13 ~ 16주 계획안 v1](b1/docs/cdr/b1_plan_w13_16.md)(MTR 기준 V1 ~ V6), 동결 = 함태훈 `cdr-b1` |
| 16주 | **모듈검증 (×2)** | | | | |

## 출처 표기

`members/*/notes/` 의 학습 정리는 **김이겸 대학원생이 작성한 Notion「캡스톤디자인(1)」** 과 Isaac Lab 공식 문서(v2.1.0)를 바탕으로 학부생이 학습하며 옮겨 적은 것입니다. 원 자료의 저작권과 공은 원작성자에게 있습니다.
