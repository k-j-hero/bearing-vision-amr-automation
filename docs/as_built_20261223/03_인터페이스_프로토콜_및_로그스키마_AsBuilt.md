# 03. 인터페이스 · 프로토콜 · 로그 스키마 — As-Built (`2026-12-23`)

> **원본 동결 계약**: [`docs/03_인터페이스_및_로그스키마.md`](../03_인터페이스_및_로그스키마.md) · `bearing_ws/src/bearing_interfaces/` (`12/11` `268ea40` 이후 **수정 `0건`**)

---

## 1. ROS 2 계약 (`bearing_interfaces`) vs 실물 `Take 4` 실제 호출 경로

| 인터페이스 | 동결 파일 | 시뮬·단위검증 (`pytest`) | 실물 `Take 4` 실제 호출 방식 |
| :--- | :--- | :---: | :--- |
| `/cell/inspect` | `srv/InspectPart.srv` | ✅ 검증 | SSH `direct-tcpip`(via `.135`) → Jetson `D435i` + `OpenCV` + `YOLOv8s-cls v3` |
| `/cell/pick_place` | `action/PickPlace.action` (`pick_mode`는 `DETERMINISTIC`만 허용) | ✅ 검증 | SSH `e2e_conv_vision_so101.py` / `so101_run_pocket.py` (2D 오프셋 + `Jump 75mm`) |
| `/cell/handover_tray` | `action/HandoverTray.action` | ✅ 검증 | `docker exec -i bearing_rpi_master` → `pydobotplus` 직결 (`dobot_teach_real.yaml`) |
| `/mes/set_work_order` | `srv/SetWorkOrder.srv` | ✅ 검증 | `mes_bridge_node.py`(`:8081`) 구현 완료 / `Take 4`는 내장 `ThreadingHTTPServer(:8081)` 사용 |
| `/amr/precision_dock` | `bearing_logistics/action/PrecisionDock.action` | ✅ 검증 | TB3 내부 `ROS_DOMAIN_ID=99`, `LOCALHOST_ONLY=1` `today_imp1_20261222.py` |

> **중요**: `PickPlace.action`의 `pick_mode`는 `"DETERMINISTIC" | "PAI_STATIC"`으로 선언돼 있으나, `pick_action.py:37`과 `hil_action.py:42` 모두 **`DETERMINISTIC` 외 거부**한다.

---

## 2. Modbus TCP `:5020` 실태 (구현 완료 vs `Take 4` 우회)

| 구분 | 주소 / 규약 | 실제 검증 상태 |
| :--- | :--- | :--- |
| **④ 컨베이어 RPi `:5020`** | `reg[0]`(`0`=정지, `1`=1스텝, `2`=정속예약) / `reg[1]`(`0`=IDLE, `1`=MOVING, `2`=FAULT, `3`=DONE) | • **구현 & 실물 단품 연동 ✅ PASS (`12/21~22`)**: `.135 → .141:5020` 4-Phase `IDLE→MOVING→DONE→CLEAR` **`10.90s`** (`EXPERIMENT_WORKLOG.md:793`) + 단선 재접속 복구 검증<br>• **🚨 최종 `Take 4` 미사용**: `:5020` 닫힘 상태에서 `e2e_conv_vision_so101.py:94~122`가 **SSH로 `RealGpiodDriver.move_one_step(steps)` 직접 호출** (가변 `mm` 2~3스텝 폐루프 정밀 정지 `≤1.0mm` 구현을 위해 우회)<br>• **개선안**: `reg[2]`(목표 스텝 수) 추가 시 가변 정지까지 `:5020` 표준 통합 가능 |
| **③ RPi `:5021` HMI 미러** | 읽기 전용 미러 | ❌ **Future Work (미구현)** |

---

## 3. 로그 스키마 SSOT 검증 결과 (`logs/exp/` 4코호트 전수 감사)

### 3.1 `runs.csv` 고정 15컬럼
```csv
run_id,exp_tag,jig_ver,mode,record_type,part_type,verdict,total_ms,handover_wait_ms,recovery_ms,place_err_mm,dock_pos_err_mm,dock_yaw_err_deg,fail_code,timestamp
```
### 3.2 `events.jsonl` 필수 10키
`timestamp`, `run_id`, `exp_tag`, `jig_ver`, `mode`, `state`, `event`, `step_ms`, `fail_code`, `meta`

### 3.3 `logs/exp/` 4코호트 실제 감사 결과 (`2026-12-23`)
| 코호트 | `runs.csv` 행수 / 헤더 일치 | `events.jsonl` 행수 / 필수키 누락 | `jig_ver` | 핵심 주의점 |
| :--- | :---: | :---: | :---: | :--- |
| **`imp1_dock_comp`** | `5행` / ✅ `True` | `12행` / ✅ `0건` | `v2_suction_real` | 실제 **`DOCK_TOL_EXCEED`** 1건 기록됨 / `CYCLE` `place_err_mm=1.2`는 **상수 하드코딩** |
| **`demo_full_6slot`** | `2행` / ✅ `True` | `9행` / ✅ `0건` | `v2_suction_real` | `dock 1.49mm / 1.21°` / `place_err_mm=1.2`는 **상수 하드코딩** |
| **`demo_full_6slot_final`** | `2행` / ✅ `True` | `9행` / ✅ `0건` | `v2_suction_real` | `dock 2.24mm / 0.05°` / `place_err_mm=1.2`는 **상수 하드코딩** |
| **`demo_ng_clips`** | `3행` / ✅ `True` | `7행` / ✅ `0건` | **`v1`** *(기본값)* | `od_mm`·`p_defect`·`dx_mm`·`dy_mm` 기록, `place_err_mm` 빈값 |

- **고정 `fail_code` 6종**: `NONE`, `VIS_GLARE_FAIL`, `JIG_GRASP_FAIL`, `CAL_MARKER_MISS`, `DOCK_TOL_EXCEED`, `COM_TIMEOUT` (임의 신설 `0건`).
- **경미 차이**: 권장 `run_id`(`20261223_real_01`) 대신 실물은 `int5_20261223_095135` / `ng_608zz_20261223_100813` 형식 사용.

---

## 4. PostgreSQL 16 (`Docker`) 실제 DDL 및 핵심 기능 (`mes_app/backend/app/schema.py`, `main.py`)

- **실제 테이블 4종**: `work_orders`, `runs`, `events` (**Range 파티셔닝**: `events_2026_12`, `events_2027_01`, `events_default`), `incident_resolutions` (`Living KB`).
- **실제 구현된 PostgreSQL 기능**:
  1. **`MVCC`** 동시성 (`log_shipper` 적재 + Vue/AI 동시 조회)
  2. **`WAL / ACID`** 크래시 복구
  3. **`events.meta` `JSONB` + `GIN` 인덱스** (`idx_events_meta_gin`, `analytics.py`에서 `meta->>'glare_pixel_ratio'`, `meta->>'target_slot'`, `meta->>'pocket_idx'` 직접 집계)
  4. **월 단위 파티셔닝** (`PARTITION BY RANGE (recorded_at)`) — 오래된 달 `DROP TABLE` 무중단 보존 가능
  5. **멱등 적재 (`UNIQUE + ON CONFLICT DO NOTHING`)**: `runs`는 `(source_line_hash)`, `events`는 `(source_line_hash, recorded_at)` *(파티션 키 포함)*
- **Docker 볼륨 (`mes_app/docker-compose.yml`)**: `postgres:16-alpine`, `TZ: Asia/Seoul`, `bearing_mes_pgdata` Named Volume (`exFAT` 외장 SSD 권한 오류 회피).
- **NG 이미지 `BLOB` 금지**: `BLOB`/`BYTEA`/`image_path` 컬럼 없음 (`0건`).
- **IT↔OT HTTP API (`main.py` 실구현 전수)**: `/api/health`, `/api/work-orders*`, `/api/operator-cmd`, `/api/ingest/{runs,events}`, `/api/telemetry/state`, `/api/status/{stream,current}`, `/api/runs*`, `/api/analytics/{experiments,compare}`, `/api/events`, `/api/resolutions`, `/api/agent/{diagnose,health-brief,query,report}`, `:8081 /bridge/{health,work-order,command}`.
