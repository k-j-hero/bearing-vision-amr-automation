# 작업 · 트러블슈팅 · 개선 실험 이력 (EXPERIMENT_WORKLOG)

> **목적**: 매일 진행한 작업, 발생한 문제(`fail_code`), **무슨 근거로 무엇을 수정했는지**, 그리고 **수정 전후 정량 지표(Before → After)**를 시간순으로 누적 기록한다.  
> **포트폴리오 활용**: *"문제 해결(Troubleshooting) & 데이터 기반 성능 개선(Baseline vs imp1/imp2)"* 증빙 자료로 직접 활용한다.  
> **작성 원칙**: 사소한 오타 수정은 제외하고, **① 주요 기능 완성 ② 버그/오차 원인 규명 및 수정 ③ 파라미터·기구 변경 ④ 실험 지표 비교**가 발생할 때만 간결하게 추가(Append)한다.

---

## 기록 템플릿

```markdown
### [YYYY-MM-DD] [담당: A/B/공동] 작업 또는 개선 제목
- **태그 / 환경**: `mode=sim|real`, `exp_tag=...`, `jig_ver=...`, `run_id=...` (해당 시)
- **대상 영역**: 패키지 / 파일 / 기구명
- **현상 / 문제 (근거)**: 발생한 `fail_code`, 관찰된 수치 또는 제약 조건
- **조치 / 변경 내용 (이유)**: 무엇을 왜 그렇게 고쳤는지
- **결과 / 지표 변화 (Before → After)**:
  - 예: `place_err_mm`: `2.4mm` → `0.8mm` / `JIG_GRASP_FAIL`: `20%` → `0%`
- **관련 증빙**: 커밋 해시, 로그 파일 경로(`logs/exp/...`), 캡처/차트 경로
```

---

## 2026-12-10

### [2026-12-10] [담당: 공동(A/B)] 프로젝트 체계 수립, R&R·아키텍처·인터페이스·에이전트 협업 규칙 확정
- **태그 / 환경**: `Phase=기획/체계 수립`
- **대상 영역**: `AGENTS.md`, `docs/01~04`, `docs/logs/`
- **현상 / 문제 (근거)**: 2인 16일 초단기 일정에서 다중 로봇(SO-101, Dobot, TurtleBot3)·비전·RPi와 이기종 AI 에이전트(Antigravity, Codex)를 병렬 투입할 때 통합 충돌 및 로그 스키마 불일치 리스크 존재.
- **조치 / 변경 내용 (이유)**:
  - 작업 셀(임나경 A) vs 물류·시스템(강주호 B)으로 도메인 분리 및 RPi 중앙 집중 제어 확정 (`DEC-001`)
  - SO-101(베어링 적재) / Dobot(트레이 핸드오버) 분담 및 6구 2-Slot 교대 적재로 Blocking 제거 (`DEC-002`)
  - ROS 2 Service/Action 혼합, Modbus TCP 유지, `runs.csv` 15컬럼 및 `fail_code` 6종 선고정 (`DEC-003`)
  - 루트 `AGENTS.md` 및 추적 로그(`DECISION_LOG.md`, `EXPERIMENT_WORKLOG.md`) 체계 구축 (`DEC-004`)
  - 개발 환경 고정(`Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11.10.2`), 커스텀 핑거 팁 미사용·기본 그리퍼 유지(`DEC-005`), Gate 1~4 완료 기준 및 Plan B 확정
- **결과 / 지표 변화**: 기획·체계 수립 Phase 5단계(`docs/01~05`, `AGENTS.md`, 추적 로그) 전면 문서화 완료 (Gate 1 코드/STL 착수 준비 완료)
- **관련 증빙**: `AGENTS.md`, `docs/01_WBS_RACI_역할분담.md`, `docs/02_시스템_아키텍처_및_상태전이.md`, `docs/03_인터페이스_및_로그스키마.md`, `docs/04_형상관리_및_실험규칙.md`, `docs/05_Gate별_통합체크리스트.md`


---

## 2026-12-11

### [2026-12-11] [담당: 공동(A/B)] 4계층 아키텍처 고도화 사양 확정 및 SSOT 문서·PR Guard 일괄 반영
- **태그 / 환경**: `Phase=설계 고도화 (Gate 1 사전 확정)`
- **대상 영역**: `AGENTS.md`, `README.md`, `docs/00~05`, `docs/logs/DECISION_LOG.md`, `.gitignore`, `.gitattributes`, `.github/`
- **현상 / 문제 (근거)**: 기존 스펙은 셀 제어와 로그 스키마 중심으로 정의되어 있었으며, 현장 작업 지시·실시간 관제·전후 비교 시각화(MES), `fail_code` 기반 원인 요약(LLM 코파일럿), Physical AI의 국소 비교 경계, AMR 도킹 4단계 루프의 계약이 명문화되지 않았음.
- **조치 / 변경 내용 (이유)**:
  - `DEC-007` 수립 및 4계층 아키텍처(운영/관제 → 제어·조율 → 인지·계측 → 구동·기구)로 전체 SSOT 문서 일괄 정합화
  - `mes_app/`(`FastAPI + SQLite + Vue.js`, 파트 B 소유) 신설 및 SQLite Read-Model·LLM 제어 개입 0% 비블로킹 규약 명문화
  - SO-101 하이브리드 경계 확정: 고정 지그 Place는 100% IK/FK, 컨베이어 Pick만 Physical AI 국소 비교 트랙(필수 1단계: 정지형 `pai_pick_static` → 도전 2단계: 정속 이동 `pai_pick_moving`)
  - AMR 4단계 도킹 루프(`dock_approach_vel`, `dock_max_retries`, `dock_pos_tol_mm`, `dock_yaw_tol_deg`, `settle_ms`) 계약 추가
  - `.gitignore`, `.gitattributes`, `pr_guard.yml`, `CODEOWNERS`에 `mes_app/` 소유권 경계 및 `.env`·`*.sqlite*`·`node_modules/`·`dist/`·Vue/JS LF 검사 반영
- **결과 / 지표 변화**: 기존 `runs.csv` 15컬럼·`fail_code` 6종 하위 호환을 100% 유지하면서 4계층 고도화 사양 및 Plan B 방어선 문서화 완료
- **관련 증빙**: `DEC-007`, `AGENTS.md`, `docs/00~05`, `.github/workflows/pr_guard.yml`


### [2026-12-11] [담당: 강주호(B) / 공동 합의] 실공정 지속가능성 반영 — 중앙 MES DBMS `PostgreSQL(Docker)` 승격 및 Edge Store-and-Forward 복구 구조 확정
- **태그 / 환경**: `Phase=설계 고도화 (DEC-008)`
- **대상 영역**: `AGENTS.md`, `README.md`, `docs/00~05`, `docs/logs/DECISION_LOG.md`, `.gitignore`, `.github/`
- **현상 / 문제 (근거)**: 실공정 장기 가동(다중 라인 · 3~5년 품질 역추적 · 수억 행 규모) 기준에서 단일 SQLite는 동시 쓰기 락, 무중단 파티션 삭제(`Retention`), 장애 복구/확장성에 구조적 한계 존재.
- **조치 / 변경 내용 (이유)**:
  - 중앙 MES DBMS를 **PostgreSQL(Docker Compose)**로 승격하고, Edge(`runs.csv`·`events.jsonl` 로컬 버퍼) → 비동기 Store-and-Forward 멱등 적재(`ON CONFLICT DO NOTHING`) → Central PostgreSQL(`JSONB` + 월 단위 파티셔닝 기반) 2계층 구조 확정 (`DEC-008`)
  - DB/네트워크/컨테이너 장애 시에도 RPi 제어 루프 무중단 + 복구 후 유실 `0건`·중복 `0건` 동기화 및 원본 로그 기반 100% 재구축(Replay) 원칙 명문화
  - `.gitignore` 및 `pr_guard.yml`에 `pgdata/`, `*.dump`, `*.sql.gz` 등 DB 데이터 보호 규칙 추가
- **결과 / 지표 변화**: 단기 프로젝트 배포 편의성(`docker compose up -d`)과 실공정 장기 지속가능성·장애 복구력을 동시에 충족하는 아키텍처로 SSOT 정합화 완료
- **관련 증빙**: `DEC-008`, `AGENTS.md`, `docs/00~05`


### [2026-12-11] [담당: 공동(A/B)] Gate 1 인터페이스 상세 계약 동결 및 기술스택·통신프로토콜·LLM 선정 문서화 완료
- **태그 / 환경**: `Phase=Gate 1 문서화 완료 (DEC-009)`
- **대상 영역**: `AGENTS.md`, `README.md`, `docs/00~03`, `docs/06_기술스택_주요기능_및_통신프로토콜.md`, `docs/07_LLM모델선정_및_AI활용기록.md`, `docs/logs/DECISION_LOG.md`
- **현상 / 문제 (근거)**: SSAFY 로봇 트랙 5계층 기술 스택 점검표 및 Gate 1 동결 기준 대비 `D435i`/`YOLO`/`Conveyor reg[0]`/Voice 반영 시점, `RoboDK`·`rosbridge` 제외 근거, ROS 2 세부 필드·Modbus 번지·PostgreSQL DDL·LLM 모델 선정 평가표가 미정리 상태였음.
- **조치 / 변경 내용 (이유)**:
  - `docs/03`에 ROS 2 `.srv`/`.action` 4종 자료형, Modbus Holding Register(`reg[0]~reg[5]`)·Coil(`coil[0]~coil[7]`) 맵, PostgreSQL DDL(`work_orders`, `runs`, `events` `JSONB`+파티셔닝+`source_line_hash UNIQUE`), FastAPI REST/SSE API 7종, `config.yaml` 전체 키 완전 동결
  - `docs/06` 신규 작성: 5계층 기술 스택 점검표, 전체 스택 맵, 주요 기능 4대 카드, 역할 분담, 4대 시나리오 동작 흐름도, 통신 프로토콜 다이어그램, Gate 1 Onshape 기구 치수 정합 시트
  - `docs/07` 신규 작성: SSAFY GMS 프록시 기준 용도별(트랙 A/B) LLM 모델 선정 평가 계획표 및 AI 활용(프롬프트·결과·전후 비교) 누적 기록장
- **결과 / 지표 변화**: Gate 1 착수·병렬 개발 및 최종 발표 아티팩트 대응 문서화 패키지(`docs/00~07`) 완결
- **관련 증빙**: `DEC-009`, `docs/03_인터페이스_및_로그스키마.md`, `docs/06_기술스택_주요기능_및_통신프로토콜.md`, `docs/07_LLM모델선정_및_AI활용기록.md`


### [2026-12-11] [담당: 공동(A/B)] R&R 재정렬, 관제·진단 AI 에이전트 격상 및 ISA-95 5-노드 IT/OT 물리 배치 확정
- **태그 / 환경**: `Phase=Gate 1 최종 확정 (DEC-010)`
- **대상 영역**: `AGENTS.md`, `README.md`, `docs/00~07`, `docs/프로젝트_아키텍처_및_기능명세_발표자료.pdf`
- **현상 / 문제 (근거)**: Dobot(A)·컨베이어(B) 교차 소유로 인한 통합 마찰, 단일 RPi 자원 병목 우려, 백엔드 물리 위치 모호성 및 IT/OT 현장 분리 요구 제기.
- **조치 / 변경 내용 (이유)**:
  - R&R 재정렬: **Dobot 핸드오버 → 강주호(B)**, **컨베이어 Modbus TCP → 임나경(A)**, **기구 시뮬레이션 → 공동(A/B)** (`DEC-010`)
  - **ISA-95 5-노드 물리 배치 확정**: ①노트북(IT: FastAPI 단일 서버·PostgreSQL·AI 에이전트) + ②Jetson Orin Nano(OT AI: D435i·YOLO·SO-101, 지연 시 노트북 폴백 Plan B) + ③별도 RPi(OT 마스터·Edge 로거·Dobot USB) + ④컨베이어 RPi(Modbus `reg[0]`) + ⑤TB3 내장 RPi
  - `LLM 코파일럿`을 **Read-Only Tool-Calling 관제·진단 AI 에이전트(제어 개입 0%, `/api/agent/*`)**로 격상 및 발표 PDF(9장) 전면 갱신
- **결과 / 지표 변화**: 파트 A/B 물리 장비 1:1 분리 및 IT 서버 다운 시에도 현장 OT 100% 무중단·복구 0유실을 물리 실증할 수 있는 아키텍처 확정
- **관련 증빙**: `DEC-010`, `docs/06_기술스택_주요기능_및_통신프로토콜.md`, `docs/프로젝트_아키텍처_및_기능명세_발표자료.pdf`


### [2026-12-11] [담당: 공동(A/B)] 3축 원점 감사(SSOT · 하드웨어/물리 · 일정/PR Guard) 실시 및 치명 결함 10건 일괄 해결 + Gate 1 `bearing_interfaces` 동결
- **태그 / 환경**: `Phase=Gate 1 원점 감사 & 인터페이스 코드 동결 (DEC-011)`
- **대상 영역**: `AGENTS.md`, `docs/00~07`, `.github/workflows/pr_guard.yml`, `.gitignore`, `.env.example`, `requirements.txt`, `bearing_ws/src/bearing_interfaces/`, 9장 발표 PDF
- **현상 / 문제 (근거)**: 코딩 착수 직전 3개 독립 감사 축 실행 결과 `Nav2` 노트북 오프로드(IT/OT 모순), ③RPi→①노트북 적재 API 부재, FastAPI `rclpy` 결합, Modbus `:5020` SPOF, 이중 암 슬롯 Mutex 부재, PostgreSQL `events` 파티션 누락, Waffle Pi Z-높이/Dobot ARM64/측면 탭 탈락/TB3 하향 카메라 부재, `pr_guard.yml` 한글 경로 우회 버그, 12일 잔여 일정 과부하 등 10대 치명 결함 발견.
- **조치 / 변경 내용 (이유)**:
  - `DEC-011` 수립 및 치명 결함 10건 + 문서 교차 정합성 18건 전면 수정
  - Waffle Pi(`281×306mm`, LiDAR `185mm`) 기준 3D Z-높이(`Z_table=180mm`, `Z_amr_deck=200mm`, `Z_cam=+400mm`) 및 `90×125×18mm` 트레이(중앙 CoM T-핸들 `11mm` + U자형 포켓 홈) 수치 확정
  - `.github/workflows/pr_guard.yml`에 `-c core.quotepath=false`, Rename 양쪽 경로, 브랜치명 검증, ML 가중치(`*.pt`/`*.onnx`)·10MB 차단, UTF-8 BOM/`*.sql`/`*.cpp` 검사 추가
  - 실제 빌드 가능한 ROS 2 `bearing_ws/src/bearing_interfaces/` 패키지(`.srv`/`.action` 4종 + `config/config.yaml`) 및 `.env.example`, 노드별 `requirements` 파일 생성
- **결과 / 지표 변화**: Gate 1 코드 인터페이스(`bearing_interfaces`)·3D 기구 치수·네트워크/DB/안전 가드레일 완전 동결 (12/12 Mock E2E 즉시 착수 가능)
- **관련 증빙**: `DEC-011`, `bearing_ws/src/bearing_interfaces/`, `.github/workflows/pr_guard.yml`, `docs/프로젝트_아키텍처_및_기능명세_발표자료.pdf`


### [2026-12-11] [담당: 공동(A/B)] WBS 기반 전체 인터페이스(87종)·기능(72종) 정의 및 2차 3축 심층 감사 결함 일괄 보완 (`DEC-012`)
- **태그 / 환경**: `Phase=Gate 1 최종 무결성 검증 & docs/08 확정 (DEC-012)`
- **대상 영역**: `docs/08_전체_인터페이스_및_기능정의서.md`, `bearing_ws/src/bearing_interfaces/config/config.yaml`, `AGENTS.md`, `docs/00~07`, `requirements.txt`, `.env.example`, 9장 발표 PDF
- **현상 / 문제 (근거)**: WBS 작성 직전 전체 인터페이스·기능 명세에 대해 3개 독립 축(ICD/SSOT · ROS 2/하드웨어 장애모드 · MES/DB/WBS 준비도) 감사를 재실행한 결과, 마커-Dobot 중첩·SO-101 도달 불가(`403mm`)·Waffle Pi 작업대 충돌·`Z_cam=400mm` 시차 오차(`~26mm`)·Modbus 폴링 누락/교착·STD 4.2 복귀 도킹 충돌·`/cmd_vel` 경합·`TOOL-04` 부재·`API-11` SQL `NULL`/0나눗셈 크래시·`HW-05` 고아 인터페이스 등 중대 결함 포착.
- **조치 / 변경 내용 (이유)**:
  - 동결된 `.srv`/`.action` 4종은 100% 보존하면서 `config.yaml`과 `docs/00~08`, `AGENTS.md`, `requirements.txt`, `.env.example`을 `DEC-012` 기준으로 전수 동기화
  - 3D/2D 좌표 재설계(`Z_cam=+540mm`, `solvePnP` Ray-Plane, SO-101 전 포켓/픽/NG `≤219.5mm`, Dobot `+Y` L자 컷아웃) 및 Modbus 4-Phase(`reg[1]=3 DONE`), `NO_PART`, `twist_mux`, `/workcell/verify_place`, `/cell/operator_cmd`, `TOOL-04(query_runs_summary)`, `log_shipper` 멀티파일 커서+DLQ 확정
- **결과 / 지표 변화**: 총 87개 인터페이스 ↔ 72개 기능(`P0` 54 / `P1` 14 / `P2` 4) 고아 항목 `0건` 검증 완료, 물리 충돌·통신 교착·SQL 크래시 요인을 코딩 착수 전 전량 제거
- **관련 증빙**: `DEC-012`, `docs/08_전체_인터페이스_및_기능정의서.md`, `bearing_ws/src/bearing_interfaces/config/config.yaml`


### [2026-12-12] [담당: 강주호(B)] Gate 2 1일차 파트 B 핵심 모듈(`F-B05`, `F-B02`, `F-B01`, `F-B15b`) · 3D STL(`F-C06`) · 물류 URDF(`F-C03b`) 구현
- **태그 / 환경**: `Phase=Gate 2 Day 1 (branch: feat/b-day1-core)`
- **대상 영역**: `bearing_ws/src/bearing_logistics/`, `bearing_ws/src/bearing_description/` *(파트 B 승인 범위; `bearing_workcell/`·`bearing_interfaces/` 미수정)*
- **현상 / 문제 (근거)**: Gate 2(`12/12~15`) 1일차 목표에 따라 중앙 제어·로깅·도킹 중재 코어와 Onshape/Gazebo용 Waffle Pi 상단 데크(`Z=200mm`)·도킹 가이드 STL 및 URDF 구현 필요.
- **조치 / 변경 내용 (이유)**:
  - `bearing_logistics`(`ament_cmake`+`ament_cmake_python` 단일 패키지): `OperatorCmd.srv`, `PrecisionDock.action`, `config_loader.py`, `edge_logger.py`(15컬럼 CSV·즉시 `fsync`·NTP 검증), `slot_mutex.py`(6상태 FSM + `WAIT_AVAILABLE_SLOT` + `CorridorMutex`), `modbus_client.py`(4-Phase Req/Ack `0→1→3→0`), `cycle_fsm.py`(`NO_PART` + 3단계 예외 격리), `twist_mux_core.py`(`E-Stop > dock > nav`), ROS 2 실행 노드 2종(`orchestrator_node.py`, `twist_mux_node.py`) 및 `pytest` 단위 테스트 4종 작성
  - `bearing_description`: Meter 단위 바이너리 STL 2종(`waffle_pi_tray_deck_v1.stl` `148×112×71mm`, `docking_alignment_guide_v1.stl` `225×350×260mm`), `logistics_cell.urdf.xacro`(Gazebo Classic 11 전용·단순 collision), `laser_filters_waffle_pi.yaml`(4개 스탠드오프 마스킹) 작성
- **결과 / 지표 변화**: Windows 환경에서 코드·STL 바운딩박스·LF/BOM 정합성 검증 완료 → Ubuntu 22.04 전환 직후 `colcon build` 및 `pytest` 1차 실행 대기
- **관련 증빙**: 브랜치 `feat/b-day1-core`, `bearing_ws/src/bearing_logistics/test/`, `bearing_ws/src/bearing_description/meshes/`



### [2026-12-15] [담당: 강주호(B)] Gate 2 파트 B ROS 2 액션 노드 통합, Mock E2E 및 Gazebo Classic 11 ArUco 정밀 도킹 폐루프 검증
- **태그 / 환경**: `Phase=Gate 2 Part B 완료 (branch: feat/b-day2-core)`
- **대상 영역**: `bearing_ws/src/bearing_logistics/`, `bearing_ws/src/bearing_description/`(`models/`, `worlds/`, `CMakeLists.txt`), `docs/images/`, `.gitignore` *(파트 A `bearing_workcell/` 및 `bearing_interfaces/` 미수정)*
- **현상 / 문제 (근거)**:
  1. 2일차 순수 Python 코어를 ROS 2 Action/Node에 연결한 뒤 실제 Gazebo Classic 11 Waffle Pi(`640×480`, `0.007` 가우시안 노이즈) 환경에서 테스트한 결과, ① OpenCV 기본 `CORNER_REFINE_NONE`에서 각도 오차 `3.36°` 발생, ② `compressed_image_transport` 미설치 환경에서 `/camera/image_raw/compressed` 발행 `0건`, ③ 직진 접근 + `50ms` 3회 재시도 도킹 제어기가 `dx=318mm, dy=-85mm` 초기 오차에서 `144.70mm / 4.55°`(`DOCK_TOL_EXCEED`)로 실패, ④ `1.0m` 원거리에서 단일 미검출 프레임에 즉시 중단되는 현상 확인.
  2. 4노드 Mock E2E 중 E-Stop 주입 시 `BatchTransferFSM`의 `MOVING_NEXT` 대기/재주행 예외 처리 보강 필요 확인.
- **조치 / 변경 내용 (이유)**:
  - `dobot_handover_node.py`(`HandoverTray.action` · E-Stop 시 파지 유지 및 해제 시 알람만 해제), `precision_dock_node.py`(`PrecisionDock.action`), `orchestrator_node.py`(`Ros2BatchGateway` · 병렬 `_batch_loop` 연결) 및 `batch_fsm.py`(`abort()`, `nav_out` 재시도) 구현
  - `aruco_pose_core.py`(`CORNER_REFINE_SUBPIX` 활성화 + `target_dx_m` 차감) 및 `aruco_dock_detector_node.py`(압축/원본 `Image` 자동 분기 구독) 구현
  - `precision_dock_core.py`를 **Stanley 중앙선 곡선 추종 + EMA 노이즈 평활화 + Slew-rate 제한 + 연속 3프레임(`80%` 허용치) 진입 확인 + 후진 재정렬 + 일시 깜빡임(`1.0s`) 허용** 알고리즘으로 고도화
  - `bearing_description/`에 Gazebo 테스트용 `aruco_dock_marker`(ID 10, `80×80mm`, `Z=110mm`), `docking_test.world` 및 `gazebo_dock_demo.launch.py` 구성
- **결과 / 지표 변화**:
  - **단위 테스트 & 빌드**: `bearing_logistics` `pytest` **23/23 통과**, `colcon build` 0에러 통과
  - **4노드 Mock E2E**: 2-Slot 교대 적재(`handover_wait_ms` 계측) + `CYCLE`/`BATCH` 동시 로깅 + `ESTOP → CLEAR_ESTOP → CONFIRM_RECOVERY → START` 복구(`recovery_ms=37629`) 실측 확인
  - **Gazebo Classic 11 폐루프 도킹 (Before → After)**:
    - *Before*: `144.70mm / 4.55°` (`DOCK_TOL_EXCEED` 실패)
    - *After (6개 초기 위치·각도 전수 통과)*: 기본(`0.70m, +4.6°`) **`8.39mm / 0.34°`**, Case A(`0.80m, -10.3°`) **`9.29mm / 1.08°`**, Case B(`0.85m, +12.6°`) **`8.19mm / 0.01°`**, Case C 엇각(`0.80m, +8.6°`) **`7.00mm / 1.76°`**, Case D(`1.00m, -9.2°`) **`6.53mm / 0.83°` (`retries=1` 후진 재정렬 작동)**, Case E(`1.15m, +10.3°`) **`7.26mm / 0.79°`**
- **관련 증빙**: `bearing_ws/src/bearing_logistics/test/test_aruco_pose.py`, `test_precision_dock.py`, `bearing_ws/src/bearing_logistics/launch/gazebo_dock_demo.launch.py`
