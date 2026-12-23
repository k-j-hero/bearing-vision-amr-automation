# 08. 전체 인터페이스 및 기능 구현 현황 — As-Built (`2026-12-23`)

> **원본 명세서**: [`docs/08_전체_인터페이스_및_기능정의서.md`](../08_전체_인터페이스_및_기능정의서.md) (설계 기준 `87 ICD / 72 SRS`)  
> **목적**: 각 인터페이스·기능을 **실제 상태 4단계**로 솔직하게 분류해 포트폴리오·면접·인수인계 시 과장과 혼동을 원천 차단한다.

- ✅ **실물 완료 (`Real`)**: 실물 5-노드 `Take 4` / `demo_ng_clips` / MES 라이브에서 직접 검증
- 🧪 **시뮬·단위/단품 검증 (`Sim/Unit`)**: 코드·`pytest`·Gazebo·단품 실물에서 검증 완료 (단, `Take 4` 통합 경로에선 우회/미사용)
- ⚠️ **일부 축소/우회 (`Partial`)**: 일부 기능만 실물 적용 또는 상수/대체 경로 사용
- ❌ **미구현 (`Future Work`)**: 계획 대비 미구현 / 3순위 Plan B 분리

---

## 1. 핵심 인터페이스 구현 현황 (ICD 요약)

| 영역 | 인터페이스 / 프로토콜 | 상태 | 실제 비고 |
| :--- | :--- | :---: | :--- |
| **ROS 2 계약** | `/cell/inspect`, `/cell/pick_place`, `/cell/handover_tray`, `/mes/set_work_order`, `/amr/precision_dock` | 🧪 | `bearing_interfaces` 동결 유지(`268ea40`) · `pytest`·Gazebo 검증 완료. *단, `Take 4`는 TB3 온보드(`DOMAIN=99 LOCALHOST_ONLY=1`) 외 기기 간 DDS 미사용(SSH·Modbus·HTTP)* |
| **ROS 2 TB3 온보드** | `/odom`, `/cmd_vel`, `/camera/image_raw`, `/camera/camera_info`, `/amr/marker_pose`, `twist_mux` | ✅ | `today_imp1_20261222.py` + `aruco_dock_detector_node.py` + `twist_mux_node.py` 실물 구동 완료 |
| **LiDAR / Nav2** | `/scan`, `/scan_filtered`, `tb3_nav2_real.launch.py`, `nav2_waffle_pi.yaml` | 🧪/❌ | 런치·설정 파일만 작성됨. 실물 주행/도킹 로직에서 `/scan`·`Nav2`·`AMCL` **0줄** |
| **Modbus `:5020`** | `reg[0]` 명령 / `reg[1]` 피드백 (`IDLE·MOVING·FAULT·DONE`) | 🧪 | `12/21~22` `.135→.141:5020` 실물 단품 PASS(`10.90s`). **단, `Take 4`는 SSH `RealGpiodDriver` 가변 `mm` 폐루프 우회** |
| **Modbus `:5021`** | 읽기 전용 HMI 미러 | ❌ | Future Work |
| **IT↔OT HTTP / SSE** | `/api/health`, `/api/work-orders*`, `/api/operator-cmd`, `/api/ingest/{runs,events}`, `/api/telemetry/state`, `/api/status/{stream,current}`, `/api/runs*`, `/api/analytics/{experiments,compare}`, `/api/events`, `/api/resolutions`, `:8081 /bridge/*` | ✅ | `mes_app/backend/app/main.py` 구현 & 실물·단절 테스트(`kill -9 10/10`, `docker 8/8`) PASS |
| **AI 에이전트 API** | `/api/agent/{diagnose,health-brief,query,report}` + Read-Only Tool 5종 | ✅ | GMS 라이브 **`15/15 PASS`**, `fallback=0`, 제어 개입 `0%` |
| **UDP 릴레이** | `/tmp/udp_relay_5102.py` (5종 JSON → `.111`) | ✅ | `so101`·`inspect`·`dobot`·`conveyor`·`tb3` 비블로킹 단방향 중계 |
| **Edge SSOT 로그** | `runs.csv` (15컬럼), `events.jsonl` (10키) | ✅/⚠️ | 4/4 코호트 스키마 `100%` 일치. 단, **`place_err_mm=1.20` 하드코딩**, `glare_pixel_ratio`·통신 왕복 지연 미기록 |
| **PG16 테이블** | `work_orders`, `runs`, `events`(Range 파티션+`GIN`), `incident_resolutions` | ✅ | `MVCC` · `WAL` · `ON CONFLICT DO NOTHING` · `exFAT` Named Volume 완료 |
| **하드웨어 직결** | `Dobot`(`pydobotplus`, `/dev/dobot`), `SO-101`(`/dev/so101`), `D435i`(RGB), `Innomaker 720p`, `Conveyor gpiod` | ✅ | 전 장비 실물 완주 (`btn1/btn2` 물리 버튼 미사용) |

---

## 2. 서브시스템별 기능 구현 현황 (SRS 요약)

| 서브시스템 | ✅ 실물 완료 | 🧪 시뮬·단위만 | ❌ Future Work / 미사용 |
| :--- | :--- | :--- | :--- |
| **컨베이어 (`.141`)** | 가변 `mm` 2~3스텝 폐루프 정지(`≤1.0mm`) | `:5020` 고정 1스텝 4-Phase Req/Ack | 정속 구동, `reg[2]` 가변 거리 Modbus 확장, 물리 버튼(`btn1/btn2`) |
| **비전 (`D435i` + `Innomaker`)** | RGB 정지존(`u=982`) `od_mm`+`YOLOv8s-cls v3`+`tight_crop`+`NO_PART`, 12포켓 추적, 독립 평가(`n=200`, `n=120`) | `PatchCore`/`Multi-Arch` 오프라인 평가 | Depth 기반 파지, 손목 카메라, 동축/암시야 링 조명, 양면 촬영, NG 원본 사진 영구 저장(`image_path`) |
| **`SO-101`** | 2D 비전 오프셋(`dx, dy`), `12/12` 포켓, `NG_ZONE` 분리, `Jump(75mm)`, `trim_deadband`, `LEFT90` 엔코더 검증 | `pick_action.py`/`hil_action.py` ROS 2 액션 | **`PAI_STATIC` / `PAI_MOVING` (LeRobot/ACT)** |
| **중앙 제어 / 안전 (`.135`)** | Docker Humble ARM64, **`task-5659` 이후 양방향 90° 엔코더 인터록**, `udev`, `chrony`, UDP 릴레이 | `orchestrator_node.py`, 6상태 `slot_mutex`, 논리 `CorridorMutex`, `log_shipper` 데몬 | 실물 `2-Slot` 동시 교대 적재, 기기 간 통합 DDS, `.135` SPOF 이중화 |
| **`Dobot` (`.135`)** | `pydobotplus` 3점 티칭, `LOAD_TO_AMR`/`RETURN_TO_SLOT`, 극성 `180°`+커플드 보상, `RIGHT90` 가드 | Gazebo 흡착컵 `.dae` 시뮬 | — |
| **`TB3` (`.172`)** | `/odom` L자 왕복, `ArUco ID=10` 2-Stage 정밀 도킹(`2.24mm/0.05°`, `0.02°`), `lever_gain=0.0`, `twist_mux` | `Nav2/AMCL`/`laser_filters` 런치·YAML | 실물 `SLAM`/`AMCL`/`Nav2`, LiDAR `/scan` 회피, **`03a/03b` 챔퍼 물리 흡수** |
| **경량 MES / AI (`.105`)** | `FastAPI`+`PG16`+`Vue 3`+`SSE`, `Work Order`, `TB3 복귀 회수` 승인 가드, `Attention Score`/`Time Capsule`/`Living KB`/`Loss Pareto`, `API-14/15`, XSS-safe MD 뷰어, **브라우저 `TTS`**, Three.js 트윈 v2 | `offline_report.py` | `STT`, 단일 웹 관제 통합(`RoboDK+Gazebo` ↔ `MES+Three.js`), `image_path` 연동 |
| **기구 / 3D 출력** | `01_suction_tray_v2`, `02_waffle_pi_tray_deck_m3_v3`, `05`/`06` 슬롯 가이드 프레임, A4 실척 배치·주차매트 | — | 작업대 본체 출력, `04_dummy_608`(12개 출력 미사용), `03a/03b`(비접촉) |
