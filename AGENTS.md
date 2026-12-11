# AGENTS.md — 프로젝트 공통 AI 에이전트 지침서 (Antigravity · Codex 공용)

> 이 파일은 **강주호(Antigravity, 파트 B)**와 **임나경(Codex, 파트 A)**이 서로 다른 AI 에이전트를 사용해 협업할 때, 코드·인터페이스·로그 스키마가 하나의 목표로 수렴하도록 강제하는 **단일 진실 공급원(SSOT)**이다.  
> 모든 에이전트는 코드를 작성하거나 수정하기 전에 이 파일과 `docs/` 내 확정 문서를 반드시 준수해야 한다.

---

## 1. 프로젝트 개요 및 최우선 원칙

* **프로젝트명**: 데이터 기반 베어링 후공정 비전 검사·분류 및 AMR 배치 이송 자동화 시스템
* **일정**: 2026-12-09 ~ 2026-12-24 (초단기 2인 팀 프로젝트)
* **최종 우선순위 (의사결정 및 구현 시 절대 기준)**:
  1. **1순위 (생존)**: 끊기지 않는 상태 전이와 `runs.csv` · `events.jsonl` 로그 파이프라인 완결
  2. **2순위 (증명)**: `Baseline` 대비 개선(`imp1` 등) 전후의 정량 지표(`total_ms`, `handover_wait_ms`, `place_err_mm`, `dock_pos_err_mm`, `dock_yaw_err_deg`, `recovery_ms`, `fail_code`) 비교 확보
  3. **3순위 (완성도)**: 부가 기구·과도한 물리 정밀도·세부 연출은 1·2순위가 완결된 뒤 남는 시간에만 반영 (오버엔지니어링 금지)

---

## 2. 필수 참조 문서 (`docs/`)

구현 전 아래 확정 문서를 반드시 확인하고, 문서에 없는 스펙을 임의로 창작하지 마라. (기존 노션 PDF 스펙은 `docs/00`에 완전 통합되었으므로 마크다운 문서만 참조한다.)
* `docs/00_프로젝트_마스터스펙.md`: 대상 베어링 규격·물량, Onshape/Gazebo 기준, 두 가지 기준점, 6대 정량 지표, 4대 리스크 방어선
* `docs/01_WBS_RACI_역할분담.md`: 2인 역할 분담(R&R), RACI, 일정별 WBS
* `docs/02_시스템_아키텍처_및_상태전이.md`: 중앙 집중 제어, SO-101/Dobot/TurtleBot3 역할, 6구 2-Slot 교대 적재, STD 및 시퀀스
* `docs/03_인터페이스_및_로그스키마.md`: ROS 2 Service/Action 계약, Modbus TCP 플래그, `runs.csv`/`events.jsonl` 스키마, `fail_code` 6종
* `docs/04_형상관리_및_실험규칙.md`: 패키지 구조, Git 브랜치, 에이전트 협업 규칙, 실험 태그 규칙
* `docs/05_Gate별_통합체크리스트.md`: Gate 1~4 통과 기준(DoD), 일정 지연 시 Plan B, 실물 안전·동결 수칙
* `docs/06_기술스택_주요기능_및_통신프로토콜.md`: 5계층 기술 스택 점검표, 주요 기능 4대 요약, 4대 시나리오 동작 흐름, 통신 프로토콜 다이어그램, 시뮬레이터·치수 기준
* `docs/07_LLM모델선정_및_AI활용기록.md`: SSAFY GMS 프록시 기반 관제·진단 AI 에이전트 모델 선정 평가 계획 및 AI 활용(프롬프트·결과) 누적 기록장
* `docs/08_전체_인터페이스_및_기능정의서.md`: 87개 전 계층 인터페이스 명세(ICD) 및 72개 구현 기능 정의서(SRS · WBS 분해 기반)
* `docs/logs/DECISION_LOG.md`: 설계·변경 의사결정 근거(ADR) 누적 기록
* `docs/logs/EXPERIMENT_WORKLOG.md`: 작업·트러블슈팅·개선 전후 지표(Before→After) 누적 기록

---

## 3. 확정된 시스템 아키텍처 요약 (4계층 · ISA-95 IT/OT 5-노드 물리 분리)

* **제어 구조**: **중앙 집중형** — 별도 Raspberry Pi 단일 노드(파트 B)가 OT 현장 셀 전체 상태 머신 마스터이며, 작업 셀(파트 A)과 물류 핸드오버(파트 B)를 단계별로 지휘한다.
* **5-노드 하드웨어 물리 배치 (IT/OT 완전 분리 — ISA-95)**:
  * **① 노트북 (IT Level 3 — 파트 B)**: 경량 MES(`FastAPI` 단일 서버 · 순수 Python `rclpy` 미사용 · Vue `dist/` 서빙 · SSE · **관제·진단 AI 에이전트**) + `PostgreSQL 16(Docker)` *(꺼져도 현장 OT 100% 무중단 — `Nav2` 절대 배치 금지)*
  * **② Jetson Orin Nano (OT Level 2 Edge AI — 파트 A · JetPack 6.x Ubuntu 22.04)**: 상단 `Intel RealSense D435i` + `YOLO/OpenCV`(GPU) + `SO-101`(IK/FK Place · LeRobot Physical AI 별도 `venv` 격리) *(1일 타임박스 `12/16` 미통과 시 노트북 폴백 Plan B)*
  * **③ 별도 RPi (OT Level 1 셀 마스터 — 파트 B · Ubuntu 22.04 ARM64)**: 중앙 ROS 2 상태 머신(6상태 슬롯 Mutex) + Edge 로컬 로거(`runs.csv`·`events.jsonl`) + `log_shipper`/`mes_workorder_bridge`(HTTP) + `Dobot Magician`(순수 Python 시리얼 USB 직결)
  * **④ 컨베이어 RPi (OT Level 1 구동 — 파트 A)**: `Conveyor Belt` (`RP5 gpiod` 스텝모터 + `Modbus TCP` 전용 서버 `:5020` `reg[0..1]`)
  * **⑤ TB3 Waffle Pi 내장 RPi (OT Level 1 이동체 — 파트 B · Ubuntu 22.04 ARM64)**: `TurtleBot3 Waffle Pi` 온보드 구동·LiDAR·`Nav2/AMCL` + 전면 카메라 수직/45° 도킹 마커 4단계 정밀 도킹
* **4계층 서브시스템 구조**:
  1. **운영/관제 계층 (`mes_app/`, 파트 B — 노트북)**: **경량 MES**(`FastAPI + PostgreSQL(Docker) + Vue.js` 단일 페이지 대시보드 MVP, `rosbridge`·`rclpy` 미사용 · IT↔OT 100% HTTP/REST)로 작업 지시, 실시간 관제(SSE), 전후 비교 리포트, **관제·진단 AI 에이전트(Read-Only Tool-Calling, 제어 개입 0%, SSAFY GMS)** 및 선택적 브라우저 TTS(`window.speechSynthesis`, STT 제외)를 제공한다.
  2. **제어·조율 계층 (`bearing_logistics/`, 파트 B — 별도 RPi)**: 중앙 ROS 2 상태 머신 마스터(6상태 슬롯 Mutex · `WAIT_AVAILABLE_SLOT` · 트레이 상공 Corridor Mutex), Edge 로컬 로거 + HTTP `log_shipper`/`mes_workorder_bridge` 전담.
  3. **인지·계측 계층 (파트 A + 파트 B)**: 상단 탑뷰 단일 **`Intel RealSense D435i` + `YOLO` + `OpenCV`**(파트 A — Jetson: `part_type`/`verdict`/`glare_pixel_ratio`·픽 좌표 판별, 고정 마커 캘리브레이션, 탑뷰 트레이 안착 `place_err_mm` 검증 — 손목 카메라는 후속 과제 제외) + TB3 전면 카메라 기반 수직/45° 도킹 마커 계측(파트 B — Waffle Pi: `dx`, `dy`, `dyaw`).
  4. **구동·기구 계층 (파트 A + 파트 B)**:
     * **Conveyor Belt (파트 A — 컨베이어 RPi · Modbus `:5020` `reg[0..1]`)**: **정지형(Stop-and-Pick)** 스텝 이송 후 정지 *(정속 이동은 Future Work로 분리)*.
     * **SO-101 (파트 A — Jetson / LeRobot)**: 컨베이어 공급 베어링 **픽(Pick)** + **6구 포켓 트레이 / NG 구역 적재(Place)**.
       * **하이브리드 역할 분리**: 고정 지그 적재(**Place**)는 **100% 결정론적 5-DOF IK/FK**로 수행하며, **Physical AI**는 `baseline_real` vs `imp1` 확보 후 여유 시 정지형 컨베이어 **파지(Pick)** 비교 트랙(`pai_pick_static`)에만 제한 적용한다. *(정속 이동 픽 `pai_pick_moving`은 Future Work)*
     * **Dobot Magician (파트 B — 별도 RPi 순수 Python 시리얼 직결)**: 만재(6구) 트레이를 Waffle Pi 상단(`Z=200mm`)으로 상차(`LOAD_TO_AMR`) 및 복귀한 빈 트레이를 빈 슬롯(`Z=180mm`)으로 원위치 복귀(`RETURN_TO_SLOT`). *(`DobotDll.so` x86 전용 사용 금지)*
     * **TurtleBot3 Waffle Pi (파트 B — TB3 내장 RPi)**: 만재 트레이 배치 이송(`Nav2`, OT 내 구동) 및 **4단계 도킹·정차 루프**(① Nav2 감속 접근 → ② 도킹 가이드 후면 수직/45° 마커 상대 오차 2~3회 미세 보정 → ③ 물리 정렬 가이드/챔퍼 흡수 → ④ 허용 오차 내 `settle_ms` 유지 후 `DOCKED`).
* **Blocking 방지 (2-Slot 교대 적재 + Slot/Corridor Mutex)**:
  * 작업대에 `SLOT_A`, `SLOT_B` 2개 슬롯을 두고, 각 슬롯을 **6상태 소유권 FSM**(`READY_EMPTY` → `LOADING` → `FULL_WAIT` → `HANDOVER_LOCKED` → `ON_AMR` → `RETURNING_LOCKED`)으로 관리한다.
  * 한 슬롯이 만재되면 SO-101은 대기 없이 반대편 슬롯에 적재를 이어가며, 두 슬롯 모두 사용 불가 시 **`WAIT_AVAILABLE_SLOT`**(안전 홈 대기, `handover_wait_ms` 계측)로 전환한다. 또한 Dobot이 트레이 상공에 진입하는 구간은 **Corridor Mutex**로 SO-101 진입을 차단해 물리 충돌을 방지한다.

---

## 4. 엄격한 수정 경계 (Ownership & Do-Not-Touch)

**에이전트는 현재 작업 중인 파트의 소유 영역 밖 파일을 절대 임의로 수정하지 마라.**

| 영역 (경로) | 소유자 / 담당 에이전트 | 수정 권한 규칙 |
| :--- | :--- | :--- |
| `bearing_ws/src/bearing_workcell/` | **임나경 (파트 A / Codex)** | 컨베이어(Modbus TCP), D435i 비전, 캘리브레이션, SO-101 제어. 파트 A 작업 시 자유 수정. **파트 B 에이전트 수정 금지.** |
| `bearing_ws/src/bearing_logistics/` | **강주호 (파트 B / Antigravity)** | 별도 RPi 상태 머신/로거, Dobot 핸드오버, TurtleBot3 도킹. 파트 B 작업 시 자유 수정. **파트 A 에이전트 수정 금지.** |
| `mes_app/` | **강주호 (파트 B / Antigravity)** | 경량 MES(`FastAPI + PostgreSQL(Docker) + Vue.js`) 및 관제·진단 AI 에이전트. 파트 B 작업 시 자유 수정. **파트 A 에이전트 수정 금지.** |
| `bearing_ws/src/bearing_interfaces/` | **공동 (12/11 동결)** | **사용자의 명시적 승인 없이 임의 수정 금지.** (읽고 따르는 것이 원칙) |
| `bearing_ws/src/bearing_description/` | **공동** | URDF/STL/월드 수정 전 사용자 확인 필수. |
| `AGENTS.md`, `docs/` | **공동** | 팀 합의된 결정사항 반영 시에만 수정. (단, `docs/logs/`는 Append-Only 기록 허용) |

* 타 파트 코드에서 버그나 인터페이스 불일치를 발견하면 **직접 고치지 말고**, 원인·파일 경로·제안 수정안을 사용자에게 보고하라.

---

## 5. 인터페이스 계약 & 스키마 준수 규칙 (No Hallucination)

### 5.1 ROS 2 인터페이스 (별도 RPi 마스터 → 작업 셀 A / 물류 핸드오버 B)
* `/cell/inspect` (**Service**, RPi B → Jetson A): 입력 `trigger` → 출력 `part_type`, `verdict`, `glare_pixel_ratio`, `pick_x_m`, `pick_y_m`, `pick_z_m`, `step_ms`, `fail_code`
* `/cell/pick_place` (**Action**, RPi B → Jetson A: SO-101): 입력 `part_type`, `verdict`, `target_slot` (`SLOT_A`/`SLOT_B`/`NG_ZONE`), `pocket_idx` (`0~5`, `NG_ZONE`은 `-1`), `pick_x_m`, `pick_y_m`, `pick_z_m`, `pick_mode` → 출력 `success`, `place_err_mm`, `step_ms`, `fail_code`
* `/cell/handover_tray` (**Action**, RPi B → Dobot B): 입력 `command` (`LOAD_TO_AMR` / `RETURN_TO_SLOT`), `target_slot` → 출력 `success`, `step_ms`, `fail_code`
* `/mes/set_work_order` (**Service**, RPi 내 `mes_workorder_bridge` B → RPi 마스터 B): 입력 `target_part_type`, `tray_capacity`, `exp_tag`, `jig_ver`, `run_id` → 출력 `accepted`, `message` *(IT 노트북 FastAPI는 `rclpy` 없이 HTTP로만 통신)*
* **Stateless 작업 셀 원칙**: `target_slot`과 `pocket_idx` 결정 및 만재 카운트는 **파트 B(별도 RPi)가 단일 소유**한다. 파트 A 노드에 중복된 슬롯/카운트 상태를 만들지 마라.
* `bearing_interfaces` 패키지에 실제 `.srv`/`.action` 파일이 생성된 이후에는 반드시 해당 파일의 필드명과 타입을 그대로 따른다.

### 5.2 Modbus TCP 분리 구조 (컨베이어 서버 A `:5020` / 선택적 셀 미러 B `:5021`)
* **④ 컨베이어 RPi 서버 (파트 A, Port `5020`)**: 컨베이어 전용 **4-Phase Req/Ack** — `reg[0]` 명령(`0`=정지/해제, `1`=정지형 1스텝 공급 요청, `2`=정속[예약], RPi B만 쓰기) · `reg[1]` 피드백(`0`=IDLE, `1`=MOVING, `2`=FAULT, **`3`=DONE(완료 유지)**, 컨베이어 A만 쓰기).
* **③ 별도 RPi ↔ ⑤ TB3 Waffle Pi**: **ROS 2 단일 제어**(이중 진실 방지, ⑤ 내부 `twist_mux` 중재). 산업 HMI 관측용 인터록 플래그(`SLOT_A_FULL`, `SLOT_B_FULL`, `DOCKED`, `TRAY_LOADED`, `MOVING_NEXT`, `RETURN_DOCKED`, `ERROR`, `RECOVERING`)는 필요 시 **③ 별도 RPi 읽기 전용 미러 서버(`:5021`)**로 분리한다.

### 5.3 로그 스키마 고정 (`runs.csv` & `events.jsonl` — 단일 원본 SSOT)
* 로깅 파일 쓰기는 **파트 B 중앙 로거**가 전담한다. 파트 A 코드에 별도의 CSV/JSONL 파일 저장 로직을 중복 작성하지 마라.
* 경량 MES(`mes_app/`)의 **PostgreSQL(Docker)**은 Edge 로컬 원본(`runs.csv`·`events.jsonl`)을 비동기 **Store-and-Forward + 멱등 적재(`ON CONFLICT DO NOTHING`)**로 동기화하는 **중앙 저장소(Read/Analytics Model)**로 운영하며, RPi 제어 루프에서 DB로 직접 `INSERT`하거나 중복 로깅 파이프라인을 만들지 마라.
* **`runs.csv` 고정 15개 컬럼 (순서·이름 변경 금지)**:
  ```csv
  run_id,exp_tag,jig_ver,mode,record_type,part_type,verdict,total_ms,handover_wait_ms,recovery_ms,place_err_mm,dock_pos_err_mm,dock_yaw_err_deg,fail_code,timestamp
  ```
  * `record_type`은 반드시 `CYCLE`(단일 베어링) 또는 `BATCH`(트레이 배치 이송)로 분리한다.
* **`events.jsonl` 필수 키**: `timestamp`, `run_id`, `exp_tag`, `jig_ver`, `mode`, `state`, `event`, `step_ms`, `fail_code`, `meta` (가변 텔레메트리는 `meta` 객체 안에 기록)

### 5.4 `fail_code` 고정 6종 (임의 코드 신설 금지)
* `NONE`
* `VIS_GLARE_FAIL`
* `JIG_GRASP_FAIL`
* `CAL_MARKER_MISS`
* `DOCK_TOL_EXCEED`
* `COM_TIMEOUT`

---

## 6. 개발 환경 · 시뮬레이션 · 코딩 · 안전 규약

1. **개발 환경 버전 통일 (임의 혼용 금지)**
   * **OS / ROS 2 / Gazebo / Python**: **Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11.10.2 / Python 3.10**
   * **Gazebo Classic 11 전용 API만 사용**: `gazebo_ros`, `gazebo_ros2_control`, SDF 1.6~1.7 기준 플러그인만 사용한다. **Ignition / Gazebo Harmonic(`ros_gz`, `gz-sim`) 문법·플러그인 혼용을 금지한다.**
2. **단위 표준 엄수**
   * ROS 2 토픽·제어·URDF/SDF·Onshape `.stl` Export: **Meter(`m`), Radian(`rad`)**. (mm 단위 STL 사용 시 `<scale>0.001 0.001 0.001</scale>` 명시 필수)
   * 로그 지표(`runs.csv`, `events.jsonl`): 시간 **`ms`**, 위치 오차 **`mm`**, 각도 오차 **`deg`**.
3. **ROS 2 비동기 · 타임아웃 · `sim`/`real` 분리 규약**
   * **데드락 및 무한 대기 금지**: 모든 Service/Action 호출과 Modbus I/O에는 `config.yaml` 기반 타임아웃을 반드시 적용하고, 초과 시 즉시 `COM_TIMEOUT`으로 예외 처리한다. 콜백 내부에서 타 Service/Action을 호출할 때는 `MultiThreadedExecutor` + `ReentrantCallbackGroup` 패턴을 사용해 데드락을 방지한다.
   * **하드웨어 어댑터 분리**: 카메라·SO-101·Dobot·Modbus I/O는 `mode`(`sim`/`real`/`mock`)에 따라 교체 가능한 어댑터 계층 뒤로 분리하여, 상위 상태 머신 로직이 시뮬레이션과 실물에서 동일하게 동작하도록 유지한다.
4. **실물 로봇 안전 가드레일**
   * SO-101, Dobot, TurtleBot3의 최대 속도·가속도 제한값은 코드에 하드코딩하지 않고 `config.yaml`에서 로드한다.
   * `ERROR` 상태 진입 또는 Action Cancel 수신 시 진행 중인 모션을 즉시 중단하고 안전 정지(속도 `0` / 안전 자세)를 보장한다.
5. **Gazebo 물리 과부하 회피**
   * `<visual>`에는 Onshape `.stl`을 사용하고, `<collision>`은 `<box>`/`<cylinder>` 프리미티브로 단순화한다.
   * 고정 구조물(작업대 등)은 `<static>true</static>`, 베어링은 `<cylinder>`를 사용한다.
   * 소형 베어링(외경 17~22mm) 파지는 마찰 물리 집착을 피하고, 그리퍼 닫힘 시 **임시 Attach / 적재 시 Detach** 방식을 적용한다.
6. **경량 MES · 관제·진단 AI 에이전트 비개입 및 보안 가드레일**
   * **AI 에이전트 제어 개입 0% (Read-Only Tool만 허용)**: AI 에이전트는 읽기 전용 조회·진단·리포트 도구만 호출하며, 실시간 로봇 제어·좌표 생성·`OK/NG` 판정에 절대 개입하지 않는다.
   * **완전 비동기·비블로킹 분리 (IT/OT 격리)**: 노트북의 MES 백엔드·PostgreSQL 또는 AI 에이전트 API 장애·타임아웃 시에도 현장 OT(별도 RPi·Jetson·컨베이어·TB3)는 100% 독립 동작해야 하며, API 호출 실패 시 Rule-based 요약으로 즉시 폴백한다.
   * **비밀키·DB 데이터 보호**: LLM API 키 및 DB 접속 정보(`DATABASE_URL`)는 `.env`(환경변수)로만 주입하고 코드에 하드코딩하지 않는다. `.env`, `pgdata/`, `*.sql.gz`, `*.dump`, `*.sqlite*`, `node_modules/`, `dist/`는 `.gitignore`로 차단한다.
7. **설정값 하드코딩 · 의존성 · 로그 오염 · `.gitignore` · 줄바꿈(`LF`) · PR 관리**
   * IP, 포트, 슬롯 좌표 오프셋(`workspace_offsets_m`), 허용 오차(`dock_pos_tol_mm`, `dock_yaw_tol_deg`, `settle_ms`, `dock_max_retries`), 타임아웃 값은 공용 `config.yaml`에서 로드한다.
   * 새 외부 라이브러리 추가 전 반드시 사용자에게 확인하고 `requirements.txt` / `mes_app/backend/requirements.txt`(또는 `mes_app/frontend/package.json`)에 반영한다.
   * 개발·디버깅 실행 시 기본 `exp_tag`는 `dev_test`로, 저장 경로는 `logs/dev/`로 설정해 공식 `logs/exp/` 데이터를 오염시키지 마라.
   * **`.gitignore` 및 `LF` 줄바꿈 철저 관리**: ROS 2 빌드 산출물(`build/`, `install/`, `log/`), Python 캐시(`__pycache__/`, `.venv/`), MES 비밀키/DB 데이터/프론트 빌드(`.env`, `pgdata/`, `*.dump`, `*.sqlite*`, `node_modules/`, `dist/`), 임시 로그(`logs/dev/`), `노션 문서/` PDF, 로컬 OS/IDE 임시 파일이 Git에 추적되지 않도록 `.gitignore`를 유지·갱신한다. 외장 SSD(Windows ↔ Ubuntu) 왕복 작업 시 모든 텍스트 파일은 반드시 `LF` 줄바꿈(`.gitattributes` 준수)을 유지한다.
   * **PR 기반 머지 원칙**: `main` 브랜치에 직접 push하지 말고 본인 작업 브랜치(`feat/a-*`, `feat/b-*`)에서 작업 후 Pull Request(`.github/workflows/pr_guard.yml` 통과)로 통합한다.

---

## 7. 변경 근거 추적 및 포트폴리오 기록 규칙

추후 디버깅 추적과 포트폴리오 작성을 위해, 단순 오타/포맷 수정을 제외한 의미 있는 작업 완료 시 아래 두 로그를 **Append-Only(기존 내용 유지, 하단 추가)**로 갱신하라.
* **설계·파라미터·인터페이스·기구 기준 결정/변경 시** → `docs/logs/DECISION_LOG.md`에 `DEC-XXX` 항목으로 **배경 · 고려 대안 · 선택 근거**를 기록한다.
* **주요 기능 구현 · `fail_code`/버그 원인 해결 · 실험 전후 비교 시** → `docs/logs/EXPERIMENT_WORKLOG.md`에 **현상(근거) · 조치(이유) · 지표 변화(Before→After)**를 기록한다.

---

## 8. 작업 완료 전 필수 체크리스트 (모든 에이전트 공통)

작업을 마치고 사용자에게 보고하기 전에 반드시 아래를 확인하라.
1. `git status`와 `git diff --stat`을 확인해 **본인 담당 패키지 외의 파일(`bearing_interfaces`, 상대방 패키지 등)을 의도치 않게 수정하지 않았는지**, 그리고 **`.gitignore` 대상(빌드 산출물·캐시·`logs/dev/` 등)이 스테이징되지 않았는지** 점검했다.
2. 변경 사항이 `docs/03_인터페이스_및_로그스키마.md`의 인터페이스·`runs.csv` 컬럼·`fail_code` 6종과 일치한다.
3. 하드코딩된 임시 경로/테스트 값이 공식 설정(`config.yaml`, `logs/exp/`)을 덮어쓰지 않았다.
4. 의미 있는 설계 변경·버그 해결·실험이 있었다면 `docs/logs/DECISION_LOG.md` 또는 `docs/logs/EXPERIMENT_WORKLOG.md`에 근거와 결과를 기록했다.
5. 변경된 파일 목록과 실행/검증 방법을 간결하게 보고한다.
