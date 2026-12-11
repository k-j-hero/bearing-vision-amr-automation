# 01. 팀 역할 분담(R&R), RACI 및 WBS

> **프로젝트**: 데이터 기반 베어링 후공정 비전 검사·분류 및 AMR 배치 이송 자동화 시스템  
> **기간**: 2026-12-09 ~ 2026-12-24  
> **팀 구성**: 2인 (임나경 — 파트 A / 강주호 — 파트 B)

---

## 1. 파트별 역할 분담 (R&R)

병렬 개발과 의존성 최소화를 위해 **작업 셀(비전·로봇 암)**과 **물류·시스템(오케스트레이션·AMR·로깅)** 두 축으로 분리한다.

| 구분 | 임나경 (파트 A — 작업 셀) | 강주호 (파트 B — 물류·시스템) |
| :--- | :--- | :--- |
| **핵심 책임** | 비전 검사 · 베어링 적재(SO-101) · 트레이 핸드오버(Dobot) · Physical AI 픽 비교 트랙 | RPi 오케스트레이션 · AMR 4단계 도킹 · 중앙 로깅 · 경량 MES & LLM 코파일럿 |
| **ROS 2 / SW** | - 상단 비전 **`Intel RealSense D435i` + `YOLO` + `OpenCV`** (`part_type`, `verdict`, `glare_pixel_ratio`)<br>- 작업대 캘리브레이션(고정 기준 마커)<br>- SO-101(`ros2_control` / LeRobot: 고정 좌표 **Place는 IK/FK**, 컨베이어 **Pick은 결정론적 픽 + Physical AI 국소 비교**)<br>- Dobot Magician(`ros2_control` 트레이 핸드오버) | - Raspberry Pi 단일 노드(`Modbus TCP` + 상태 머신 마스터 + 컨베이어 스텝 구동 `reg[0]`)<br>- TurtleBot3(`Nav2` + 4단계 마커 도킹 루프 + `DOCKED` 판정)<br>- 중앙 로거(`runs.csv`, `events.jsonl` 생성 및 집계)<br>- 경량 MES(`FastAPI + PostgreSQL(Docker) + Vue.js`), LLM 코파일럿(제어 개입 0%), Voice(TTS/STT — MES 단계 추가) |
| **기구 (Onshape / 3D 출력)** | - 6구 포켓형 트레이 (2~3개, 기본 그리퍼 파지부 반영)<br>- *(커스텀 핑거 팁 미사용 — 기본 그리퍼 사용)*<br>- *(필요 시 더미 베어링 15~25개 출력)* | - TurtleBot3 상단 적재 가이드/데크 (1~2개)<br>- 바닥 정차 마커(ArUco/AprilTag) 및 물리 정렬 가이드 배치 |
| **시뮬레이션 (Gazebo)** | - 작업대 위 검사·파지·적재·핸드오버 동작<br>- 파지 안정화(임시 Attach/Detach) 적용 | - Gazebo 기본 월드 뼈대 및 TurtleBot3 스폰<br>- 전체 상태 머신/핸드셰이크 및 로깅 파이프라인 검증 |

---

## 2. RACI 매트릭스

* **R (Responsible)**: 실제 수행 / **A (Accountable)**: 최종 책임 및 승인 / **C (Consulted)**: 사전 협의 / **I (Informed)**: 결과 공유

| 작업 항목 | 임나경 (A) | 강주호 (B) | 비고 |
| :--- | :---: | :---: | :--- |
| 상단 비전 검사 및 캘리브레이션 | **R / A** | I | 조명·마커 고정 후 임의 이동 금지 |
| SO-101 베어링 적재(IK/FK) & Dobot 핸드오버 | **R / A** | C | 인터페이스 및 작업 반경 협의 |
| Physical AI 국소 비교 트랙 (컨베이어 Pick) | **R / A** | C | 필수: 정지형 픽 비교 → 도전: 정속 이동 픽 (`exp_tag="pai_*"` 로깅 연계) |
| 포켓 트레이 Onshape/출력 | **R / A** | C | AMR 상단 가이드와 트레이 외곽 치수 및 기본 그리퍼 파지부 정합 |
| RPi 상태 머신 & Modbus TCP 중계 | C | **R / A** | 작업 셀 지시/응답 인터페이스 합의 |
| TurtleBot3 Nav2 주행 & 4단계 마커 도킹 | I | **R / A** | 4단계 루프 통과(`settle_ms`) 후 `DOCKED` 트리거 |
| AMR 상단 적재 가이드 Onshape/출력 | C | **R / A** | 트레이 외곽 치수 + 공차 여유 반영 |
| 중앙 로거 (`runs.csv`, `events.jsonl`) | C | **R / A** | 파트 A는 이벤트 발행, 파트 B가 파일 저장 |
| 경량 MES (`FastAPI+PostgreSQL+Vue.js`) & LLM 코파일럿 | I / C | **R / A** | Edge 파일 버퍼 → PostgreSQL 멱등 적재, 제어 개입 0% |
| 인터페이스 계약(ICD) 및 스키마 동결 | **R** | **R / A** | `12/11` 밤까지 공동 확정 후 동결 |

---

## 3. 단계별 WBS (12/9 ~ 12/24)

| 구간 | 목표 | 임나경 (파트 A) | 강주호 (파트 B) |
| :--- | :--- | :--- | :--- |
| **12/9** | 기준 확정 및 물량 준비 | `part_type`·`verdict` 규칙, `608ZZ`(10~15개)·소형 규격(5~10개) 구매 및 NG 분리 계획 | (공동) R&R 및 시스템 구조 기준 확정 |
| **12/10 ~ 12/11** | 기구 설계·출력 & SW 뼈대 | - 6구 트레이(기본 그리퍼 파지부 반영) Onshape 설계 및 Meter `.stl` Export<br>- 3D 프린팅 착수, 고정 캘리브레이션 기준점 위치 확정 | - AMR 상단 적재 가이드 Onshape 설계 및 Meter `.stl` Export<br>- Git 레포, Gazebo 월드 뼈대, 인터페이스·로그 스키마 동결 |
| **12/12 ~ 12/15** | 1차 Baseline 파이프라인 (`sim`) | - Gazebo 내 **정지형** 공급 기반 비전·SO-101 6구 적재(IK/FK)·두봇 핸드오버 모션 구현<br>- RPi 지시 응답 및 이벤트 발행 연동 | - RPi 상태 머신(`TRAY_FULL`→`DOCKED`→`TRAY_LOADED`→`MOVING_NEXT`), **AMR 4단계 도킹 루프**, 예외/복구 구동<br>- `runs.csv`·`events.jsonl` 자동 로깅 및 `baseline_sim` 산출 |
| **12/16 ~ 12/20** | 실물 수급·정비 및 MES 연동 | - 실물 베어링·6구 트레이 검수<br>- 상단 카메라·조명(디퓨저)·고정 마커·정지형 공급 벨트 세팅 및 실물 티칭 | - AMR 상단 가이드·바닥 마커·정렬 가이드 세팅<br>- RPi `Modbus TCP`·로거 실물 전환 + **경량 MES(`FastAPI+PostgreSQL+Vue.js`)·LLM 코파일럿 MVP** 연동 |
| **12/21 ~ 12/23** | 실물 통합, 개선(`imp*`) & 도전 트랙 | - `baseline_real` 측정 및 트레이(`jig_ver`)·조명/캘리브레이션 순차 개선<br>- **Physical AI 국소 픽 비교**(필수: 정지형 → 도전: 정속 이동 픽) 수행 | - `baseline_real` 측정 및 AMR 정차 가이드 개선 전후 데이터 수집<br>- MES 전후 비교 리포트 및 LLM 코파일럿 이상 원인 요약·배치 리포트 검증 |
| **12/24** | 결과 정리 및 발표 | 전후 비교 요약표·포트폴리오 핵심 수치 정리 | 로그 검증 완료 및 수료증·발표 자료 마무리 |

---

## 4. 노션(Notion) 운영 원칙

* **노션에 둘 것 (SSOT 대시보드)**: 팀 R&R 표, Gate 일정, 장비 IP/포트, 하드웨어 점유 스케줄, 의사결정 3줄 요약, 전후 실험 비교 캡처 아카이브
* **노션에 두지 말 것 (Git이 원본)**: ROS 2 인터페이스 명세, Modbus 레지스터 맵, `runs.csv` 스키마, `yaml` 설정값은 Git 레포에만 두고 노션에는 링크만 유지 (이중 관리로 인한 불일치 방지)
