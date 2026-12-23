# 01. 역할 분담(R&R) 및 실제 수행 이력 — As-Built (`2026-12-23`)

> **원본 계획 문서**: [`docs/01_WBS_RACI_역할분담.md`](../01_WBS_RACI_역할분담.md) · [`docs/wbs_notion_import.csv`](../wbs_notion_import.csv)  
> **작성 기준**: 저장소 Git 커밋 이력 및 [`docs/logs/EXPERIMENT_WORKLOG.md`](../logs/EXPERIMENT_WORKLOG.md) 객관 기록 기준

---

## 1. 초기 계획 vs 실제 수행 범위 비교

| 단계 | 임나경 (파트 A) | 강주호 (파트 B) | 근거 |
| :--- | :--- | :--- | :--- |
| **초기 계획 (`docs/01`)** | 컨베이어(`:5020`), `D435i` 비전·캘리브, `SO-101`(IK/FK+PAI), 6구 트레이·더미 출력 | 중앙 RPi 오케스트레이션, `Dobot`, `TB3` 도킹(`Nav2/AMCL`), 로깅, 경량 MES, AI 에이전트, TB3 데크·가이드 | `docs/01` §1 |
| **시뮬·단위 검증 (`12/12~12/19`)** | `bearing_workcell` 시뮬레이션·광학/재촬영·회귀 검증(`1,812건`), 추가 통합관제 화면(`RoboDK+Gazebo`) 제작 (`YIM551` 102커밋) | `bearing_logistics` 중앙 FSM·Mutex·Dobot/TB3 시뮬·`pytest 69/69`, Jetson GPU HIL 연동, `mes_app` 풀 스택, Read-Only AI 에이전트 & GMS 벤치 (`k-j-hero` 68커밋) | `git shortlog`, `EXPERIMENT_WORKLOG.md` |
| **실물 5-노드 통합·시연 (`12/21~12/23`)** | *(※ `EXPERIMENT_WORKLOG.md` 기준 `12/20~12/23` 파트 A 실물 작업 기록 없음; 원격 `origin/feat/a-v3-field-validation` `22182d9` 미병합)* | **전 구간 실물 통합·브링업·최종 시연 주도 완주**:<br>• ④ 컨베이어(`.141`) 실물 구동 & `:5020` 검증<br>• ② `D435i` 실물 비전 & 독립 평가(`n=200`, 정지존 `n=120`)<br>• ② `SO-101` 12포켓/`NG_ZONE`/2D 오프셋/`LEFT90`<br>• ③ RPi5(`.135`) Docker · `Dobot` 3점 티칭 · `RIGHT90`<br>• ⑤ `TB3`(`.172`) `ArUco ID=10` 2-Stage 정밀 도킹 & 커플드 워터마크<br>• ① 경량 MES · AI 에이전트 · 3D 트윈 v2 · UDP 릴레이 · 원테이크 영상 & `logs/exp/` 박제 | `EXPERIMENT_WORKLOG.md:749~1063` |

> **정리**: 초기에는 작업 셀(A)과 중앙 제어·물류·MES(B)로 나눠 시뮬·단위 검증을 병렬 수행했고, **`12/19` 이후 실물 5-노드 통합·디버깅·최종 시연은 강주호(파트 B)가 주도해 완주**했다.

---

## 2. 실제 16일 주요 타임라인 (워크로그 실측 기준)

| 기간 | 주요 달성 내역 |
| :---: | :--- |
| **`12/09 ~ 12/11`** | SSOT(`AGENTS.md`, `docs/00~08`) 수립, `bearing_interfaces` 동결(`268ea40`), `pr_guard.yml` 구축, 3D 프린팅 팩 준비 |
| **`12/12 ~ 12/15`** | 파트 A `bearing_workcell` 시뮬·회귀 검증 / 파트 B `bearing_logistics` 중앙 FSM·Mutex·Dobot/TB3 도킹 시뮬 및 단위 테스트 구축 |
| **`12/16 ~ 12/19`** | `mes_app`(`FastAPI + PG16 + Vue 3 + SSE`) 구축, SSAFY GMS 5축 루브릭 모델 선정(`DEC-050/051`), Dobot 흡착컵 Gazebo E2E |
| **`12/20`** | 단일 Gazebo + Jetson GPU HIL + MES 통합, `kill -9`(`10/10`) · `docker stop/start`(`8/8`) · 라이브 `ESTOP 488ms` 검증 |
| **`12/21`** | ③ RPi5(`.135`) ARM64 Docker 구축, `udev`(`1a86:55d4`→`/dev/dobot`), Dobot 3점 티칭(`home 40.6s`, 펌프 단자 복구) |
| **`12/21 ~ 12/22`** | TB3 `imp1` 정밀 도킹 `5/5`, ④ 컨베이어(`.141:5020`) 실물 Modbus 4-Phase PASS(`10.90s`), SO-101 `12/12` 포켓 `Jump(75mm)` |
| **`12/22`** | `task-5659` 충돌 → 양방향 90° 엔코더 인터록(`DEC-068`), 최초 실물 5-노드 완주(`int5_20261222_175950/180543`, `3.05mm/0.94°`), `Innomaker 720p` 12포켓 추적 |
| **`12/23`** | `NG_ZONE` 실물 티칭, Dobot 극성 `180°` & `lever_gain=0.0` & 커플드 워터마크 확정, `demo_full_6slot`(`1.49mm/1.21°`), **`demo_full_6slot_final`(`2.24mm/0.05°`)**, **`demo_ng_clips`**(3종 NG + `NO_PART`), 독립 비전 평가(`n=200`, 정지존 `n=120`), 3D 트윈 v2 Bright Studio, AI 마크다운 뷰어(`PR #17`) |
| **`12/24`** | 코드·기구 동결 및 최종 발표·시연 리허설 |

---

## 3. 실물 완료 vs 미구현 (Plan B / Future Work)

- **완료**: 실물 5-노드 원테이크(`6/6`+NG 3종+`NO_PART`), 비전 정지존 독립 평가(`n=120`), 경량 MES & Read-Only AI 에이전트(`SLA 15/15`), 3D 트윈 v2, `logs/exp/` 4코호트 검증.
- **Future Work (미실행)**: Physical AI(`pai_pick_static` / `pai_pick_moving`), 실물 `SLAM/AMCL/Nav2` + LiDAR, 실물 `2-Slot` 동시 교대 적재, 기기 간 통합 DDS, `:5020` 가변 거리 `reg[2]` 확장, NG 원본 사진 영구 저장(`image_path`), `:5021` 읽기 전용 미러.
