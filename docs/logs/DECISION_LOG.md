# 의사결정 기록 (DECISION_LOG — ADR 경량판)

> **목적**: 프로젝트 진행 중 아키텍처·장비 역할·인터페이스·기구 치수·알고리즘을 **왜 그렇게 결정/변경했는지 판단 근거를 보존**한다.  
> **포트폴리오 활용**: 최종 발표·이력서·포트폴리오의 *"설계 의사결정 및 트레이드오프 분석"* 원천 자료로 그대로 활용한다.  
> **작성 규칙 (Append-Only)**: 기존 결정이 바뀌면 이전 항목을 지우지 말고 상태를 `Superseded by DEC-XXX`로 표시한 뒤 새 번호로 추가한다.

---

## 기록 템플릿

```markdown
## DEC-XXX: [결정 제목]
- **일자 / 결정자**: YYYY-MM-DD / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted`) / 대체됨 (`Superseded`)
- **배경 / 문제**: 어떤 제약이나 이슈 때문에 결정이 필요했는가?
- **고려한 대안**:
  1. 대안 A (장단점)
  2. 대안 B (장단점)
- **최종 결정 및 근거**: 무엇을 선택했고, 왜 그것이 최선이었는가?
- **영향 범위**: 관련 문서, 패키지, 기구/실험 항목
```

---

## DEC-001: 2인 병렬 개발을 위한 파트 분리(작업 셀 A vs 물류·시스템 B) 및 중앙 집중 제어 채택
- **일자 / 결정자**: 2026-12-10 / 임나경(A), 강주호(B)
- **상태**: 부분 대체 (`Accepted` — 단, R&R 세부 배분은 `DEC-010`으로 갱신)
- **배경 / 문제**: 16일(12/9~12/24) 초단기 일정에 2명이 다중 로봇(SO-101, Dobot, TurtleBot3)·비전·RPi·로깅을 동시에 구현해야 함. 기술 스택(ROS 2 vs 비전/기구)으로만 나누면 ROS 2 담당 1명에게 병목이 집중됨.
- **고려한 대안**:
  1. `[ROS 2/제어]` vs `[비전/기구/데이터]` 분리 → ROS 2 담당자에게 3대 로봇+Gazebo+RPi가 몰려 통합 병목 발생.
  2. `[작업 셀: 비전+로봇 암]` vs `[물류·시스템: RPi+AMR+로깅]` 분리 → 두 사람 모두 독립된 ROS 2 도메인을 병렬 개발 가능.
  3. 작업 셀 자율 실행(위임형) vs RPi 상태 머신 마스터(중앙 집중형) → 예외(`ERROR`→`RECOVERING`) 통제 및 슬롯 상태 일관성 차이.
- **최종 결정 및 근거**:
  - **도메인 축 분리(임나경 A: 작업 셀 / 강주호 B: 물류·시스템)** 및 **중앙 집중 제어(RPi 마스터)** 채택.
  - 작업 셀을 Stateless 실행기로 두고 RPi가 `target_slot`·`pocket_idx`·중앙 로깅을 단일 소유함으로써 결합도를 낮추고 예외 복구 시 상태 불일치를 원천 차단.
- **영향 범위**: `docs/01_WBS_RACI_역할분담.md`, `docs/02_시스템_아키텍처_및_상태전이.md`, `bearing_workcell/`, `bearing_logistics/`

---

## DEC-002: 로봇 역할 분담(SO-101 적재 / Dobot 핸드오버) 및 6구 2-Slot 교대 적재 방식 채택
- **일자 / 결정자**: 2026-12-10 / 임나경(A), 강주호(B)
- **상태**: 부분 대체 (`Accepted` — 단, 커스텀 핑거 팁 항목은 `DEC-005`로 대체됨)
- **배경 / 문제**: TurtleBot3가 만재 트레이를 이송하는 동안 메인 작업 셀이 멈추는(Blocking) 현상을 방지하고, 두 로봇 암(SO-101, Dobot)의 작업 반경 충돌을 없애야 함.
- **고려한 대안**:
  1. 임시 버퍼 존에 베어링을 쌓았다가 빈 트레이 복귀 후 재적재 → 중복 픽앤플레이스 모션 증가, 사이클 타임 및 상태 머신 복잡도 상승.
  2. 작업대에 `SLOT_A`, `SLOT_B` 2개 슬롯을 두고 6구 트레이를 교대 적재 + Dobot이 만재 트레이 상차 및 복귀 빈 트레이 원위치 복귀.
- **최종 결정 및 근거**:
  - **SO-101(베어링 적재) / Dobot Magician(트레이 핸드오버)**으로 역할을 명확히 분리하고, **6구 트레이 2-Slot 교대 적재** 채택.
  - 한 슬롯이 만재(`TRAY_FULL`)되어도 SO-101은 대기 시간 없이 반대편 슬롯에 즉시 적재를 이어가며, 불필요한 버퍼 재이송 모션을 제거함.
  - *(주의)* 기존 노션 초안과 달리 SO-101이 베어링을, Dobot이 트레이를 잡으므로 각 로봇 그리퍼 개폐 한계에 맞춰 별도 핑거 팁을 설계함.
- **영향 범위**: `docs/02_시스템_아키텍처_및_상태전이.md`, Onshape 기구 설계(6구 트레이, SO-101/Dobot 핑거 팁)

---

## DEC-003: ROS 2 Service/Action 혼합 인터페이스, Modbus TCP 유지 및 15컬럼 로그 스키마 고정
- **일자 / 결정자**: 2026-12-10 / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted`)
- **배경 / 문제**: 비전 판별(수백 ms 단발)과 로봇 암 물리 이동(수 초 장시간)의 특성이 다르며, 시뮬레이션(`12/12~15`)과 실물(`12/21~23`) 로그를 동일 기준으로 전후 비교해야 함.
- **고려한 대안**:
  1. 전부 `Topic` 또는 전부 `Service`로 구현 → Topic은 요청-응답 매칭 및 타임아웃 감지 취약, 장시간 모션에 Service 사용 시 예외(`ERROR`) 중 모션 취소(Cancel) 불가.
  2. 단발 판별(`/cell/inspect`)은 `Service`, 장시간 물리 모션(`/cell/pick_place`, `/cell/handover_tray`)은 `Action`으로 분리.
- **최종 결정 및 근거**:
  - **Service + Action 혼합** 및 **Modbus TCP 상태 중계 유지** 채택.
  - `runs.csv`는 `record_type`(`CYCLE`/`BATCH`)을 포함한 **15개 컬럼**으로 고정해 배치 이송 대기가 단일 베어링 사이클 지표를 왜곡하지 않게 분리.
  - 가변 디버깅 정보는 `events.jsonl`의 `meta`로 분리하고, 원인 계층별 `fail_code` 6종을 선고정해 문제 발생 시 담당 파트와 개선 변수를 즉시 식별 가능하게 함.
- **영향 범위**: `docs/03_인터페이스_및_로그스키마.md`, `bearing_interfaces/`, `bearing_logistics/`(중앙 로거)

---

## DEC-004: 이기종 AI 에이전트(Antigravity · Codex) 협업 수렴을 위한 `AGENTS.md` SSOT 및 수정 경계 도입
- **일자 / 결정자**: 2026-12-10 / 임나경(A), 강주호(B)
- **상태**: 부분 대체 (`Accepted` — 단, `mes_app/` 경계 및 R&R은 `DEC-007`·`DEC-010`으로 확장)
- **배경 / 문제**: 강주호는 Antigravity, 임나경은 Codex를 사용해 병렬 개발할 예정. 별도 규칙 없이는 에이전트가 타 파트/공용 파일을 임의 수정하거나 스키마를 다르게 해석할 위험이 높음.
- **고려한 대안**:
  1. 각자 구두/프롬프트로만 지시 → 세션마다 컨텍스트 유실 및 인터페이스 드리프트 발생.
  2. 레포 루트 `AGENTS.md` 단일 지침서 + 패키지별 수정 금지 경계 + `bearing_interfaces` 선동결(Contract-First) + 커밋 전 `git diff --stat` 검수.
- **최종 결정 및 근거**:
  - **`AGENTS.md`를 프로젝트 공통 헌법(SSOT)**으로 배치하고, `bearing_workcell/`(파트 A)과 `bearing_logistics/`(파트 B) 간 상호 수정 금지 규칙을 강제함.
  - 인터페이스 코드(`bearing_interfaces`)를 선동결해 두 에이전트가 문서 해석이 아닌 실제 코드 계약을 읽고 구현하도록 수렴시킴.
- **영향 범위**: `AGENTS.md`, `docs/04_형상관리_및_실험규칙.md`, 전체 개발 워크플로우

---

## DEC-005: 커스텀 그리퍼 핑거 팁 미사용(기본 그리퍼 유지) 및 트레이 중심 기구 단순화
- **일자 / 결정자**: 2026-12-10 / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted`)
- **배경 / 문제**: 기존 노션 초안에는 Dobot용 커스텀 핑거 팁 설계·출력이 포함되어 있었으나, `DEC-002`로 SO-101(베어링 적재)과 Dobot(트레이 핸드오버) 역할이 분리되면서 두 로봇 각각에 핑거 팁을 설계·체결·반복 출력하면 초단기 일정(`12/10~11`)에 기구 리스크와 소요 시간이 증가함.
- **고려한 대안**:
  1. SO-101 베어링용 핑거 팁 + Dobot 트레이용 핑거 팁을 별도 제작 → 체결 공차 및 파손/재출력 리스크 증가.
  2. 커스텀 핑거 팁을 제작하지 않고 양 로봇 모두 **기본 그리퍼를 그대로 사용**하되, 6구 트레이의 포켓 간격과 트레이 파지부(손잡이/탭)를 기본 그리퍼 치수에 맞춰 설계.
- **최종 결정 및 근거**:
  - **커스텀 핑거 팁 미사용(기본 그리퍼 유지)** 결정.
  - Onshape 모델링·3D 프린팅 대상을 **6구 포켓 트레이**와 **TurtleBot3 상단 적재 가이드**(및 더미 베어링)로 집중해 `Gate 1(12/11)` 준수 확률을 높이고, 그리퍼 체결부 변수 없이 트레이 형상(`jig_ver`)과 파지 오차(`place_err_mm`)에 집중함.
- **영향 범위**: `docs/01_WBS_RACI_역할분담.md`, `docs/02_시스템_아키텍처_및_상태전이.md`, `docs/03_인터페이스_및_로그스키마.md`, `docs/04_형상관리_및_실험규칙.md`, `docs/05_Gate별_통합체크리스트.md`, Onshape 설계 대상

---

## DEC-006: 노션 PDF 의존 제거(마크다운 SSOT 통합), 외장 SSD LF 고정 및 PR 자동 검증(`pr_guard`) 도입
- **일자 / 결정자**: 2026-12-10 / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted`)
- **배경 / 문제**:
  1. 기존 노션 원안 PDF 5종은 바이너리라 AI 에이전트 검색 효율이 떨어지고, 수정된 결정(`DEC-002`, `DEC-005`: SO-101 적재/Dobot 핸드오버, 핑거 팁 미사용)과 내용이 충돌할 위험이 있음.
  2. 외장 SSD를 Windows와 Ubuntu 22.04에 번갈아 연결해 작업할 때 `CRLF` 줄바꿈 오류 및 `fileMode` 권한 변경 폭탄이 빈발함.
  3. 두 AI 에이전트(Antigravity · Codex)가 생성한 PR이 타 파트 영역을 침범하거나 빌드 파일·잘못된 Gazebo API를 섞는지 수동 검토만으로 놓칠 위험이 있음.
- **최종 결정 및 근거**:
  - 노션 PDF의 핵심 기술 스펙을 `docs/00_프로젝트_마스터스펙.md`로 완전 이관(충돌 제거)하고 `노션 문서/`는 `.gitignore`로 제외.
  - `.gitattributes`(`eol=lf`) 및 `core.fileMode false` 설정으로 Windows ↔ Ubuntu 왕복 안정성 확보.
  - `main` 직접 Push를 금지하고 `.github/pull_request_template.md`, `.github/CODEOWNERS`, `.github/workflows/pr_guard.yml`을 도입해 PR 생성 즉시 경계·줄바꿈·금지 파일·Gazebo Classic 11 호환성을 자동 검증.
- **영향 범위**: `docs/00_프로젝트_마스터스펙.md`, `.gitignore`, `.gitattributes`, `README.md`, `.github/`, `AGENTS.md`, `docs/04_형상관리_및_실험규칙.md`


---

## DEC-007: 4계층 아키텍처 고도화 (경량 MES · 비개입 LLM 코파일럿 · Physical AI 국소 픽 비교 · AMR 4단계 도킹)
- **일자 / 결정자**: 2026-12-11 / 임나경(A), 강주호(B)
- **상태**: 부분 대체 (`Accepted` — DBMS는 `DEC-008`, AI 에이전트·정속 컷라인은 `DEC-010`·`DEC-011`로 갱신)
- **배경 / 문제**:
  1. 로그(`runs.csv`, `events.jsonl`)를 생성하는 것만으로는 현장 작업 지시·실시간 관제·전후 비교 증명이 수동 분석에 머무르고, `fail_code` 발생 시 원인 파악 및 복구 지연(`recovery_ms`)이 발생함.
  2. Physical AI를 전체 공정에 무리하게 투입하면 16일 일정 내 재현성과 오차 원인 분리가 붕괴될 위험이 있으나, 컨베이어 위 베어링 파지(Pick) 구간은 고정 좌표 적재(Place)와 달리 위치/자세 변동이 존재해 국소 비교 가치가 높음.
  3. TurtleBot3 정차 오차(`dock_pos_err_mm`, `dock_yaw_err_deg`)를 제어하는 구체적 단계와 재시도 상한이 명문화되어야 시뮬레이션과 실물에서 동일하게 검증 가능함.
- **고려한 대안**:
  1. Physical AI로 Pick & Place 전체를 대체 + LLM이 상태 머신 예외 복구를 직접 제어 → 재현성 붕괴, LLM 지연으로 로봇 루프 블로킹 및 안전 리스크 발생.
  2. 결정론적 ROS 2 상태 머신과 `runs.csv`·`events.jsonl` SSOT를 그대로 동결하고, ① 상위 관제 계층(`mes_app/`: `FastAPI + SQLite + Vue.js`)과 제어 개입 0% LLM 코파일럿을 비동기 분리 추가, ② SO-101의 **Place는 100% IK/FK**, **Pick만 Physical AI 국소 비교 트랙**(필수 1단계: 정지형 `pai_pick_static` → 도전 2단계: 정속 이동 `pai_pick_moving`)으로 격리, ③ AMR 도킹을 4단계 결정론적 루프로 명세.
- **최종 결정 및 근거**:
  - **대안 2 채택**. `runs.csv` 15컬럼과 `fail_code` 6종을 깨지 않고 상위 관제(경량 MES + LLM 코파일럿)를 파생 Read-Model(SQLite)로 결합해 포트폴리오 증명력과 운영 완성도를 높이면서도, 로봇 제어 루프의 100% 독립 동작(생존 1순위)을 보장함.
  - SO-101의 **Pick(컨베이어 파지 — 변동 포즈)**과 **Place(고정 지그 적재 — IK/FK)**를 명확히 분리함으로써 Physical AI 비교 실험의 오차 원인을 Pick 구간으로 순수 분리하고, 정지형 필수 완결 후 정속 이동에 도전하는 2단계 리스크 격리 전략을 확립함.
- **영향 범위**: `AGENTS.md`, `README.md`, `docs/00~05`, `mes_app/`(파트 B 신규 소유), `.gitignore`, `.gitattributes`, `.github/workflows/pr_guard.yml`, `.github/CODEOWNERS`


---

## DEC-008: 실공정 지속가능성·장애 복구를 위한 중앙 MES DBMS `PostgreSQL(Docker)` 승격 및 Edge Store-and-Forward 2계층 채택
- **일자 / 결정자**: 2026-12-11 / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted` — `DEC-007`의 SQLite 항목 대체)
- **배경 / 문제**:
  1. 단기 프로젝트(수천 사이클, ~10MB) 수준에서는 SQLite로 충분하지만, 실제 제조 공정(다중 라인 · 20시간/일 · 3~5년 품질 역추적 보존 시 수억 행 · 수백 GB)을 가정하면 SQLite는 다중 Writer 락 병목, `VACUUM` 정지(무중단 삭제 불가), HA/백업·권한 분리 한계에 부딪힘.
  2. 동시에 중앙 DB나 사내망 장애(Fail)가 발생해도 현장 로봇 셀의 제어 루프는 1ms도 멈추지 않고, 복구 시 유실·중복 없이 자동 동기화되어야 함.
- **고려한 대안**:
  1. SQLite 유지 → 16일 개발은 간편하나 실공정 장기 가동·다중 라인 확장성 및 무중단 보존 정책(Retention) 증명 불가.
  2. **2계층 하이브리드(`Edge 로컬 파일 버퍼` + `Central PostgreSQL(Docker Compose)`)** → RPi는 기존 `runs.csv`·`events.jsonl`에 1행씩 즉시 `flush()`(Store-and-Forward)하여 제어 루프 100% 독립을 보장하고, 중앙 PostgreSQL은 비동기 적재 워커의 `UNIQUE + ON CONFLICT DO NOTHING`(멱등 적재)으로 장애 복구 시 유실 `0건`·중복 `0건` 달성.
- **최종 결정 및 근거**:
  - **대안 2 채택 (`FastAPI + PostgreSQL(Docker) + Vue.js`)**.
  - PostgreSQL의 WAL 기반 ACID 크래시 복구, MVCC 동시성, `events.meta` `JSONB`+GIN 인덱싱, 월 단위 파티셔닝/보존 정책(TimescaleDB 확장 호환)으로 **실공정 지속가능성**을 확보하면서, `Docker Compose`로 Windows/Ubuntu 환경 일치성까지 동시에 해결함.
  - 비전 NG 이미지는 DB `BLOB`에 넣지 않고 파일/오브젝트 스토리지 경로만 저장하는 원칙을 병행함.
- **영향 범위**: `AGENTS.md`, `README.md`, `docs/00~05`, `mes_app/`(`docker-compose.yml` 및 FastAPI 멱등 적재 워커), `.gitignore`, `.github/workflows/pr_guard.yml`


---

## DEC-009: SSAFY 로봇 트랙 기술 스택 정합 확정 (`D435i` · `YOLO` · `Conveyor reg[0]` · `Gazebo` 단일화 · `rosbridge` 미사용 · Voice 2단계)
- **일자 / 결정자**: 2026-12-11 / 임나경(A), 강주호(B)
- **상태**: 부분 대체 (`Accepted` — 단, AI 에이전트·Voice 컷라인은 `DEC-010`·`DEC-011`로 갱신)
- **배경 / 문제**:
  1. SSAFY 로봇 트랙 기술 스택 점검표(5계층)와 필수 제공 HW/SW 목록(`Dobot`, `TurtleBot3`, `SO-ARM`, `Conveyor Belt`, `D435i`, `RoboDK`) 기준으로 상단 비전 카메라 모델, 컨베이어 구동 프로토콜, 시뮬레이터 범위, 프론트-로봇 통신 방식(`rosbridge` 여부), Voice(`TTS`/`STT`) 포함 시점을 명확히 확정할 필요가 있음.
  2. Gate 1(`12/11`) 인터페이스 동결을 위해 `.srv`/`.action` 자료형, Modbus 번지 맵, PostgreSQL DDL, FastAPI 엔드포인트, `config.yaml` 전체 키를 문서상 선확정해야 함.
- **고려한 대안**:
  1. `RoboDK` + `Gazebo` 이중 시뮬레이터 운영 + `rosbridge` 추가 도입 → 16일 2인 일정에 시뮬레이터·중계 서버 이중 관리 부담 및 브라우저 직접 ROS 제어 보안 리스크 증가.
  2. **`Intel RealSense D435i + YOLO + OpenCV`** 및 **`Conveyor Belt (RP5 Motion Profile · Modbus reg[0])`**를 공식 반영하되, 시뮬레이터는 **`Gazebo Classic 11` 단일화**(`RoboDK` 제외 사유 명문화), 프론트 실시간 통신은 **FastAPI REST/SSE 단일 통로**(`rosbridge` 미사용), **Voice(`TTS`/`STT`)는 MES 구현 2단계에서 추가**.
- **최종 결정 및 근거**:
  - **대안 2 채택**. 제공된 물리 HW 5종(`Dobot`, `TurtleBot3`, `SO-101`, `Conveyor Belt`, `D435i`)을 모두 공정 핵심 기능에 자연스럽게 통합하면서, 다중 로봇·Nav2·상태 머신·로깅 통합 검증에 최적인 `Gazebo Classic 11` 단일 시뮬레이터와 `FastAPI REST/SSE` 단일 통로로 복잡도를 최소화함.
  - LLM 코파일럿은 **SSAFY GMS 프록시 기준 용도별(트랙 A: 3줄 원인 요약 / 트랙 B: 자연어 조회·리포트) 모델 선정 평가 방법론**을 도입해 정확도·속도·크레딧 근거를 확보함.
- **영향 범위**: `AGENTS.md`, `README.md`, `docs/00~03`, `docs/06_기술스택_주요기능_및_통신프로토콜.md`, `docs/07_LLM모델선정_및_AI활용기록.md`


---

## DEC-010: R&R 재정렬 (Dobot→B · 컨베이어 Modbus→A · 기구 시뮬→공동), Read-Only AI 에이전트 격상 및 ISA-95 5-노드 IT/OT 물리 분리 확정
- **일자 / 결정자**: 2026-12-11 / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted`)
- **배경 / 문제**:
  1. 기존 R&R에서는 파트 A가 Dobot 핸드오버를, 파트 B가 컨베이어 구동을 맡아 `컨베이어→비전→SO-101` 공급 셀과 `도킹→Dobot 상차→이송` 물류 핸드오버 간 소유권 경계가 교차하는 통합 마찰이 존재했음.
  2. 보유 컴퓨팅 자원(노트북 1 · Jetson Orin Nano 1 · 별도 RPi 1 · 컨베이어 RPi 1 · TB3 내장 RPi 1)을 단일 RPi에 몰아넣으면 GPU·RAM 병목이 발생하며, 실제 제조 현장(ISA-95) 수준의 IT/OT 물리 분리와 장애 복구 실증 구조가 필요했음.
  3. 단순 텍스트 요약(LLM 코파일럿)보다 읽기 전용 도구 호출(Tool-Calling)을 스스로 조합하는 **관제·진단 AI 에이전트**가 원인 분석과 수치 무환각 집계에 더 적합함.
- **고려한 대안**:
  1. 젯슨 제외 4-노드(노트북에 MES/DB + D435i/YOLO/SO-101 통합) → 세팅은 빠르나 노트북 다운 시 현장 비전·SO-101까지 함께 정지해 물리적 IT/OT 분리 불가.
  2. **ISA-95 5-노드 물리 분리 (젯슨 포함 + 세팅 지연 시 노트북 폴백 Plan B)** + R&R 재정렬 + Read-Only AI 에이전트 격상.
- **최종 결정 및 근거**:
  - **대안 2 채택**.
  - **R&R 재정렬**: 임나경(A)은 **공급·검사·적재 셀(`Conveyor Modbus TCP` + `D435i/YOLO` + `SO-101`)**, 강주호(B)는 **중앙 제어·핸드오버·물류·MES(`별도 RPi 마스터/Edge 로거` + `Dobot 핸드오버` + `TB3 도킹` + `노트북 MES/DB/AI 에이전트`)**, **기구 시뮬레이션(`Gazebo`/`Onshape`)은 공동(A/B)**으로 통합 마찰을 최소화함.
  - **5-노드 IT/OT 물리 분리**: ①노트북(IT Level 3: MES·PostgreSQL·AI 에이전트)을 꺼도 ②Jetson(OT Edge AI) + ③별도 RPi(OT 마스터·Dobot) + ④컨베이어 RPi + ⑤TB3 RPi만으로 현장 생산이 100% 무중단 지속되며, 복구 시 `ON CONFLICT DO NOTHING`으로 유실·중복 `0건` 자동 복구를 물리 실증함.
  - **AI 에이전트 격상**: `get_recent_events`·`query_metrics_compare`·`get_recovery_sop` 등 **Read-Only Tool만 허용(제어 개입 0%)**하는 관제·진단 AI 에이전트로 고도화함.
- **영향 범위**: `AGENTS.md`, `README.md`, `docs/00~07`, `docs/프로젝트_아키텍처_및_기능명세_발표자료.pdf`


---

## DEC-011: 3축 원점 감사 결과 일괄 반영 — Waffle Pi 3D Z-높이 정합, IT↔OT HTTP 분리, 6상태 Slot Mutex, Modbus 분리, DB 파티션 보정 및 MVP 컷라인 확정
- **일자 / 결정자**: 2026-12-11 / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted` — 단, 2D 배치·`Z_cam`·Modbus 4-Phase·`TOOL-04`는 `DEC-012`로 보완)
- **배경 / 문제**:
  1. 코드 동결(Gate 1) 직전 3축(SSOT 정합성 · 하드웨어/물리 타당성 · 일정/PR Guard) 원점 감사를 실시한 결과, ① `Nav2` 노트북 오프로드(IT/OT 모순), ② ③RPi→①노트북 로그 적재 API 누락 및 FastAPI `rclpy` 결합, ③ Modbus `:5020` SPOF/이중 쓰기, ④ SO-101↔Dobot 슬롯 Mutex·`WAIT_AVAILABLE_SLOT` 부재, ⑤ PostgreSQL `events` 자식/DEFAULT 파티션 누락, ⑥ Dobot ARM64(`DobotDll.so` 불가)·작업대-Waffle Pi Z-gap·측면 탭 탈락 위험·TB3 하향 카메라 부재, ⑦ `pr_guard.yml` 한글 경로 우회 버그, ⑧ 12일 잔여 일정 대비 과도한 스코프 등 치명 결함 10건을 포착함.
- **고려한 대안**:
  1. 기존 문서 그대로 코딩 착수 → Gate 2~3 통합 단계에서 DB INSERT 실패, Arm 충돌, Dobot 도달 불가, ARM64 크래시 및 일정 붕괴 확실.
  2. 코딩·3D 출력 직전 **모든 치명 결함을 설계/계약 단계에서 일괄 수정**하고, 16일 생존선 사수를 위한 **MVP 컷라인**을 명시한 뒤 Gate 1 `bearing_interfaces` 패키지를 즉시 동결.
- **최종 결정 및 근거**:
  - **대안 2 채택**.
  - **IT↔OT 완전 HTTP 분리 & OT 내 `Nav2` 유지**: `Nav2/AMCL`은 OT(`⑤ Waffle Pi`)에 유지해 노트북 다운 시 100% OT 무중단을 보장하고, ①노트북 FastAPI는 `rclpy` 없는 순수 Python으로 유지하며 ③별도 RPi에 `log_shipper`(HTTP `POST /api/ingest/*`) + `mes_workorder_bridge`를 배치함.
  - **Modbus 분리 & 6상태 Slot Mutex**: ④컨베이어 RPi(`:5020` `reg[0..1]` 전용)와 ③별도 RPi 선택적 HMI 미러(`:5021`, `reg[2]` 비트마스크)로 분리, TB3는 ROS 2 단일 제어. 슬롯 6상태 FSM + `WAIT_AVAILABLE_SLOT` + 트레이 상공 Corridor Mutex + STD 4.2 `LOAD`/`RETURN` 복구 분리를 도입함.
  - **Waffle Pi 3D Z-높이 & 기구 확정**: `Z_floor=0mm` / `Z_table=180mm` / `Z_amr_deck=200mm`(4개 `Ø6mm` 스탠드오프로 LiDAR 95%+ 비간섭) / `Z_slot_grip=210mm` / `Z_amr_grip=230mm` / `Z_cam=580mm(+400mm)`. 6구 트레이 **`90×125×18mm`** + **중앙 CoM T-브리지 핸들(`11mm` + 걸림 턱)** + **U자형 SO-101 포켓 홈** + **도킹 가이드 후면 수직/45° 마커(전면 카메라 인식)** + **Dobot 순수 Python 시리얼(`pyserial`)** 확정.
  - **MVP 컷라인 확정**: 상단 탑뷰 `D435i` 단독(`wrist_camera_enabled: false`, 손목 카메라는 후속 과제), `pai_pick_moving` Future Work 분리, `STT` 제외·브라우저 경량 `TTS` 선택, `docs/07` 벤치마크 3모델 축소, Jetson `12/16 18:00` 1일 타임박스, `bearing_interfaces` 실제 ROS 2 패키지 동결.
- **영향 범위**: 전체 SSOT(`AGENTS.md`, `docs/00~07`), `.github/workflows/pr_guard.yml`, `.gitignore`, `.gitattributes`, `.env.example`, `requirements.txt`, `mes_app/backend/requirements.txt`, `bearing_ws/src/bearing_interfaces/`, 9장 발표 PDF


---

## DEC-012: WBS 기반 전체 인터페이스(87종)·기능(72종) 정의 및 2차 3축 심층 감사 결함 일괄 보완
- **일자 / 결정자**: 2026-12-11 / 임나경(A), 강주호(B)
- **상태**: 확정 (`Accepted`)
- **배경 / 문제**:
  1. WBS 분해와 보고서 작성을 위해 전 계층 인터페이스·기능 명세서(`docs/08`)를 작성한 뒤 3개 축(ICD/SSOT 교차 · ROS 2/하드웨어 장애모드 · MES/DB/WBS 준비도)으로 2차 심층 감사를 수행한 결과, 실물·시뮬레이션 착수 시 치명적 문제를 유발할 결함들이 추가 발견됨:
     - **기하/광학 결함**: 기준 마커 원점이 Dobot 베이스 아래 중첩, `ng_zone`이 SO-101 수직 파지 도달 한계(`240mm`) 밖 `403mm`, `TB3_DOCK`에서 Waffle Pi가 `SLOT_B` 작업대와 충돌, `Z_cam=+400mm` RGB FOV(`69°×42°`) 세로 잘림 + 컨베이어 높이 시차 오차 `~26mm`.
     - **ROS 2 / 제어 동시성 결함**: `DROP_OFF` 하역 완료 트리거 및 OT 운전 제어(`/cell/operator_cmd`) 부재, D435i USB 독점 경합(`/workcell/verify_place` 부재), Modbus `reg[0..1]` 폴링 누락·재기동 에지 교착, STD 4.2 복귀 도킹 실패 시 Dobot 오출동 경로, `/cmd_vel` Nav2↔도킹 경합, `map↔world` TF 단절, `SensorDataQoS` 불일치, 빈 컨베이어(`NO_PART`) 규약 부재, 예외 3단계 스코프 미분리.
     - **MES / DB / AI 결함**: `API-11` SQL `CYCLE`/`BATCH` 혼합 및 `N=1`/`baseline=0` 크래시, `TOOL-01~03`만으로 `docs/07` Track B("최대 도킹 오차 run 추적" 등) 수행 불가, `log_shipper` 멀티파일 커서·헤더·Poison Line 미대응, 누락 API(`experiments`, `status/current`, `work-orders/{run_id}`, `runs/export`).
- **고려한 대안**:
  1. 동결된 `bearing_interfaces` `.srv`/`.action`을 재수정해 신규 필드를 추가 → Gate 1 동결 훼손 및 양측 코드 재동기화 부담.
  2. **동결된 `bearing_interfaces` 4종(`.srv`/`.action`)은 100% 보존**하면서, 파트 내부 전용 인터페이스(`/workcell/verify_place`, `/cell/operator_cmd`, `/amr/precision_dock`)는 각 파트 내부 경량 `ament_cmake` 패키지로 분리하고, 3D/2D 좌표·타임아웃·Modbus 4-Phase·SQL·`TOOL-04`·`docs/00~08`을 일괄 정합.
- **최종 결정 및 근거**:
  - **대안 2 채택**.
  - **3D/2D 기하 재정합**: 고정 마커를 비간섭 코너로 분리, Dobot `-X,+Y` L자 컷아웃 코너 배치, SO-101 대향 `ΔX=365mm`(전 포켓 `148~219.5mm`, 컨베이어 `-Y` `R=176mm`, `ng_zone` `+Y` `R=175mm` 비간섭), `TB3_DOCK` `R=246.8mm(+97°)`(+25.5mm/+9.5mm 이격), `Z_cam=+540mm`(`Z_abs=720mm`, RGB FOV `743×415mm`, `0.58 mm/px`) + **`solvePnP` 광선-평면 교차(시차 `0mm`)**, HIL 해상도 `640×360`(16:9).
  - **통신·동시성·안전 보강**: Modbus 4-Phase Req/Ack(`reg[1]=3 DONE` + `conveyor_step: 5000ms`), `NO_PART` 규약(`UNKNOWN`+`NONE`+`NONE`), STD 4.2 복귀 경로 2분리(`RETURN_DOCK_ERROR → MOVING_NEXT` vs `RETURN_HANDOVER_ERROR → RETURN_DOCKED`), 3단계 예외 격리, `twist_mux` 우선순위 중재, `map→world` TF 연결, ③ RPi Fallback `chrony`(`local stratum 10`), Dobot `wait=False` 폴링 + `ClearAllAlarmsState` + `udev` 심링크.
  - **MES·DB·AI·문서 완결**: `API-11` SQL 분리 집계·`NULL`/0나눗셈 방어, `handover_wait_ms` `CYCLE` 귀속 고정, `log_shipper` 멀티파일 원자 커서+DLQ, Read-Only **`TOOL-04(query_runs_summary)`** 신설, `docs/08_전체_인터페이스_및_기능정의서.md`(87 인터페이스 ↔ 72 기능 고아 0건) 영구 편입.
- **영향 범위**: `bearing_ws/src/bearing_interfaces/config/config.yaml`, `AGENTS.md`, `docs/00~08`, `requirements.txt`, `.env.example`, 9장 발표 PDF

