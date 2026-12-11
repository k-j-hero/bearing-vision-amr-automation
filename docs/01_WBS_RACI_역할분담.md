# 01. 팀 역할 분담(R&R), RACI 및 WBS

> **프로젝트**: 데이터 기반 베어링 후공정 비전 검사·분류 및 AMR 배치 이송 자동화 시스템  
> **기간**: 2026-12-09 ~ 2026-12-24  
> **팀 구성**: 2인 (임나경 — 파트 A / 강주호 — 파트 B)

---

## 1. 파트별 역할 분담 (R&R)

병렬 개발과 의존성 최소화를 위해 **공급·검사·적재 작업 셀(컨베이어·D435i 비전·SO-101)**과 **중앙 제어·핸드오버·물류·MES(별도 RPi·Dobot·Waffle Pi·로깅·MES/AI 에이전트)** 두 축으로 분리하고, **기구 시뮬레이션(Onshape·Gazebo)**은 공동 수행한다.

| 구분 | 임나경 (파트 A — 공급·검사·적재 작업 셀) | 강주호 (파트 B — 중앙 제어·핸드오버·물류·MES) |
| :--- | :--- | :--- |
| **핵심 책임** | 컨베이어(Modbus TCP) · 비전 검사(D435i) · 베어링 적재(SO-101 · Physical AI 픽 비교) | 중앙 RPi 오케스트레이션 · **Dobot 트레이 핸드오버** · AMR 4단계 도킹 · 중앙 로깅 · 경량 MES & AI 에이전트 |
| **담당 물리 노드** | **② Jetson Orin Nano** (`JetPack 6.x Ubuntu 22.04`: D435i·YOLO·SO-101)<br>**④ 컨베이어 RPi** (RP5 스텝모터·Modbus 서버 `:5020`) | **① 노트북** (IT MES·PostgreSQL·AI 에이전트, `Nav2` 미배치)<br>**③ 별도 RPi** (`Ubuntu 22.04 ARM64`: 상태 머신·로거·HTTP 브리지·Dobot 순수 Python 직결)<br>**⑤ TB3 Waffle Pi 내장 RPi** (`Ubuntu 22.04 ARM64`: `Nav2/AMCL`·전면 카메라 도킹) |
| **ROS 2 / SW** | - **`Conveyor Belt` (`RP5 libgpiod` + `Modbus TCP :5020` `reg[0..1]` 4-Phase)**<br>- 상단 탑뷰 단일 **`Intel RealSense D435i` + `YOLO` + `OpenCV`** (`part_type`, `verdict`, `glare_pixel_ratio`, `solvePnP` 좌표, `/workcell/verify_place`)<br>- 작업대 캘리브레이션(고정 기준 마커)<br>- SO-101(5-DOF **Place는 IK/FK**, 정지형 **Pick은 결정론적 픽 + Physical AI 국소 비교**) | - 별도 RPi 단일 노드(ROS 2 중앙 상태 머신 마스터 · 6상태 Slot Mutex · `Modbus TCP` 마스터 · Edge 로거 `runs.csv`/`events.jsonl` · HTTP 브리지)<br>- **`Dobot Magician` (순수 Python 시리얼 직결 트레이 상차/복귀 핸드오버)**<br>- TurtleBot3 Waffle Pi(OT 내 `Nav2/AMCL` + `twist_mux` + 전면 수직/45° 마커 4단계 도킹)<br>- 경량 MES(`FastAPI + PostgreSQL(Docker) + Vue.js`), **관제·진단 AI 에이전트(제어 개입 0%)**, 선택 브라우저 TTS *(STT 제외)* |
| **기구 (Onshape / 3D 출력)** | - 6구 포켓형 트레이 (`125×90×18mm`, 2~3개, 중앙 T-핸들·U-슬롯 반영)<br>- *(커스텀 핑거 팁 미사용 — 기본 그리퍼 사용)*<br>- 더미 베어링 15~25개 출력 | - Waffle Pi `Z=200mm` 상단 적재 데크 (1~2개, 4×`Ø6mm` 스탠드오프)<br>- 도킹 가이드 후면 벽 수직/45° 마커(ArUco) 및 물리 정렬 가이드 배치 |
| **기구 시뮬레이션 (Gazebo)** | **공동 (A + B)** — 작업대·트레이·상단 가이드 Onshape STL 정합, Gazebo Classic 11 다중 로봇 스폰, 임시 Attach/Detach 및 `baseline_sim` End-to-End 통합 검증 | **공동 (A + B)** — Gazebo 월드 뼈대, Dobot·TB3 모션, 전체 상태 머신/핸드셰이크 및 자동 로깅 파이프라인 통합 검증 |

---

## 2. RACI 매트릭스

* **R (Responsible)**: 실제 수행 / **A (Accountable)**: 최종 책임 및 승인 / **C (Consulted)**: 사전 협의 / **I (Informed)**: 결과 공유

| 작업 항목 | 임나경 (A) | 강주호 (B) | 비고 |
| :--- | :---: | :---: | :--- |
| 컨베이어 벨트 (`RP5` 스텝모터 · `Modbus :5020 reg[0..1]`) | **R / A** | C | 컨베이어 RPi 서버(A) ↔ 별도 RPi 마스터(B) 4-Phase Req/Ack 연동 |
| 상단 비전 검사 (`D435i`+YOLO+OpenCV) 및 캘리브레이션 | **R / A** | I | Jetson Orin Nano 탑재, 조명·마커 고정 후 임의 이동 금지 |
| SO-101 베어링 적재(IK/FK) & Physical AI 픽 비교 | **R / A** | C | 정지형 픽(`pai_pick_static`) 한정 비교 *(정속 이동 픽은 Future Work)* |
| **Dobot Magician 만재/빈 트레이 핸드오버** | C | **R / A** | 별도 RPi USB 직결, 2-Slot·TB3 도킹과 단일 소유 통합 |
| 별도 RPi 중앙 상태 머신 & Edge 로거 (`runs`/`events`) | C | **R / A** | 작업 셀(A)은 Stateless 실행기, 마스터(B)가 상태·로깅 전담 |
| TurtleBot3 Nav2 주행 & 4단계 마커 도킹 | I | **R / A** | 4단계 루프 통과(`settle_ms`) 후 `DOCKED` → Dobot 상차 |
| 포켓 트레이(A) · AMR 상단 가이드(B) & **기구 시뮬레이션** | **R / A** | **R / A** | Onshape 치수 정합 및 Gazebo Classic 11 시뮬레이션 공동 수행 |
| 경량 MES (`FastAPI+PostgreSQL+Vue.js`) & **AI 에이전트** | I / C | **R / A** | 노트북 IT 서버, Read-Only Tool-Calling · 제어 개입 0% |
| 인터페이스 계약(ICD) 및 스키마 동결 | **R** | **R / A** | `12/11` 밤까지 공동 확정 후 동결 |

---

## 3. 단계별 WBS (12/9 ~ 12/24)

| 구간 | 목표 | 임나경 (파트 A) | 강주호 (파트 B) |
| :--- | :--- | :--- | :--- |
| **12/9** | 기준 확정 및 물량 준비 | `part_type`·`verdict` 규칙, `608ZZ`(10~15개)·소형 규격(5~10개) 구매 및 NG 분리 계획 | (공동) R&R 및 시스템 구조 기준 확정 |
| **12/10 ~ 12/11** | 기구 설계·출력 & SW 뼈대 | - 6구 트레이(기본 그리퍼 파지부 반영) Onshape 설계 및 Meter `.stl` Export<br>- 3D 프린팅 착수, 고정 캘리브레이션 기준점 위치 확정 | - AMR 상단 적재 가이드 Onshape 설계 및 Meter `.stl` Export<br>- Git 레포, Gazebo 월드 뼈대, 인터페이스·로그 스키마 동결 |
| **12/12 ~ 12/15** | 1차 Baseline 파이프라인 (`sim`) | - (공동 기구 시뮬) Gazebo 내 **정지형 컨베이어(`Modbus`)**·비전·SO-101 6구 적재(IK/FK) 구현<br>- RPi 지시 응답 및 이벤트 발행 연동 | - (공동 기구 시뮬) 별도 RPi 상태 머신, **Dobot 핸드오버**, **AMR 4단계 도킹 루프**, 예외/복구 구동<br>- `runs.csv`·`events.jsonl` 자동 로깅 및 `baseline_sim` 산출 |
| **12/16 ~ 12/20** | 실물 수급·정비 및 MES 연동 | - 실물 베어링·6구 트레이 검수<br>- Jetson(`D435i`·YOLO·SO-101) + 컨베이어 RPi(`Modbus :5020 reg[0..1]`)·조명·고정 마커 세팅 및 티칭 | - 별도 RPi(마스터·로거·**Dobot 순수 Python 직결**) + Waffle Pi(`Z=200mm` 데크·수직/45° 마커·정렬 가이드) 세팅<br>- 노트북 **경량 MES(`FastAPI+PostgreSQL+Vue.js`)·AI 에이전트 MVP** 연동 |
| **12/21 ~ 12/23** | 실물 통합, 개선(`imp*`) & 비교 트랙 | - `baseline_real` 측정 및 트레이(`jig_ver`)·조명/캘리브레이션 순차 개선<br>- **Physical AI 정지형 픽 국소 비교(`pai_pick_static`)** 수행 *(정속 이동 픽은 Future Work)* | - `baseline_real` 측정 및 Dobot 핸드오버·AMR 정차 가이드 개선 전후 데이터 수집<br>- MES 전후 비교 리포트 및 AI 에이전트 3줄 원인 진단·배치 리포트 검증 |
| **12/24** | 결과 정리 및 발표 | 전후 비교 요약표·포트폴리오 핵심 수치 정리 | 로그 검증 완료 및 수료증·발표 자료 마무리 |

---

## 4. 노션(Notion) 운영 원칙

* **노션에 둘 것 (SSOT 대시보드)**: 팀 R&R 표, Gate 일정, 장비 IP/포트, 하드웨어 점유 스케줄, 의사결정 3줄 요약, 전후 실험 비교 캡처 아카이브
* **노션에 두지 말 것 (Git이 원본)**: ROS 2 인터페이스 명세, Modbus 레지스터 맵, `runs.csv` 스키마, `yaml` 설정값은 Git 레포에만 두고 노션에는 링크만 유지 (이중 관리로 인한 불일치 방지)
