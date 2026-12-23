# 02. 시스템 아키텍처 및 실물 구동 구조 — As-Built (`2026-12-23`)

> **원본 설계 문서**: [`docs/02_시스템_아키텍처_및_상태전이.md`](../02_시스템_아키텍처_및_상태전이.md)  
> **핵심 원칙**: **IT/OT 완전 분리(ISA-95)**는 실물에서도 100% 유지하되, **시뮬·단위 검증의 이상적 ROS 2 DDS 단일망**과 **실물 `Take 4` 시연의 실제 통신 경로**를 투명하게 분리 기록한다.

---

## 1. ISA-95 5-노드 실물 물리 배치 (`192.168.110.x` + USB-C `192.168.55.1`)

| 계층 | 노드 | 실제 IP / 포트 | OS / 런타임 | 실물 역할 |
| :--- | :--- | :---: | :--- | :--- |
| **IT L3** | **① 노트북** | `.105:8000` | Windows/Ubuntu · 순수 Python | 경량 MES(`FastAPI`, `rclpy` 미사용) + `PG16(Docker)` + `Vue 3` + Read-Only AI + 3D 트윈 v2 *(꺼져도 OT 100% 무중단)* |
| **OT L2** | **② Jetson Orin Nano** | **`192.168.55.1`** *(USB-C)* | JetPack 6.x · 별도 `venv` | 상단 `D435i`(RGB) + `OpenCV`/`YOLOv8s-cls v3` + `SO-101` USB 직결 + `Innomaker 720p` *(내부망 미등록으로 RPi5 `.135`에 USB-C 직결)* |
| **OT L1** | **③ 별도 RPi5 (총사령탑)** | `.135:8081` | Debian 13 호스트 + **Docker `ros:humble-ros-base` ARM64** | `Dobot Magician` USB 직결(`/dev/dobot`), 중앙 로직·로거, `log_shipper`, `mes_bridge`, `chrony` 시각 마스터, UDP 릴레이(`/tmp/udp_relay_5102.py`) |
| **OT L1** | **④ 컨베이어 RPi5** | `.141` (`:5020`) | RP5 + `gpiod 1.6.3` | `17HS4401` 스텝모터(`CCW dir=1`). 단품 검증은 `:5020` Modbus TCP, `Take 4`는 SSH `RealGpiodDriver.move_one_step(steps)` |
| **OT L1** | **⑤ TB3 Waffle Pi 내장 RPi** | `.172` | Ubuntu 22.04 ARM64 · **`ROS_DOMAIN_ID=99`, `LOCALHOST_ONLY=1`** | `turtlebot3_bringup`(`/odom`), `camera_node`(`640×480`), `aruco_dock_detector_node.py`(`ID=10`), `twist_mux_node.py`, `today_imp1_20261222.py` |

*(참고: `③ RPi5 .135`는 IT 장애 시 OT 무중단을 지켜주는 대신, OT 내부의 단일 장애점(SPOF) — 실공장 확장 시 FSM/Dobot/브리지 이중화 또는 PLC 분리 필요.)*

---

## 2. 실물 `Take 4` 실제 제어·통신 구성도 (`run_real_5node_integrated_test.py`)

```mermaid
flowchart TB
    subgraph IT["IT Level 3 — ① 노트북 (.105)"]
        MES["FastAPI (:8000, rclpy 0줄) + Vue 3 + SSE + TTS"]
        PG["PostgreSQL 16 (Docker · Named Volume)"]
        AI["Read-Only AI 에이전트 (SSAFY GMS)"]
        MES <--> PG
        MES <--> AI
    end

    subgraph ORCH["실물 Take 4 오케스트레이터 (run_real_5node_integrated_test.py + 내장 :8081 브리지)"]
        CTRL["순차 제어 + 양방향 90° 엔코더 인터록 + live JSON/CSV"]
    end

    subgraph OT["OT Level 1~2 — 현장 4노드"]
        CONV["④ 컨베이어 RP5 (.141)<br/>RealGpiodDriver 가변 mm 폐루프<br/>(※ :5020 Modbus 별도 단품 PASS)"]
        JT["② Jetson (55.1, USB-C)<br/>D435i 정지존 u=982 + YOLOv8s-cls v3 + SO-101"]
        RPI["③ RPi5 (.135 Docker)<br/>Dobot Magician pydobotplus (/dev/dobot)"]
        TB3["⑤ TB3 (.172, DOMAIN=99 LOCALHOST_ONLY=1)<br/>/odom L자 왕복 + ArUco ID=10 2-Stage 도킹"]
    end

    MES <-->|"HTTP /api/ingest/* · /api/telemetry/state · :8081 /bridge/*"| CTRL
    CTRL -->|"SSH (e2e_conv_vision_so101.py)"| CONV
    CTRL -->|"SSH direct-tcpip (via .135)"| JT
    CTRL -->|"docker exec bearing_rpi_master"| RPI
    CTRL -->|"SSH + stdin GO_RETURN"| TB3
    RPI -.->|"UDP 5종 릴레이 :5102 → .111 통합관제"| VIZ["RoboDK + Gazebo 관제"]
```

### 왜 기기 간 DDS 대신 `SSH + HTTP + Modbus`로 완주했나?
1. **Jetson 내부망 미등록**: LAN Wi-Fi(`110.x`)에 붙지 못해 RPi5 `.135`에 **USB-C 별도 서브넷(`55.1`)**으로 물림 → 기본 DDS 멀티캐스트 통과 불가 → `.135` 경유 SSH `direct-tcpip` 터널 사용.
2. **컨베이어(`.141`)는 Modbus 전용(`DEC-069`)**: `cyclonedds_live_135.xml`에서 제외. *(단, `Take 4`에서 가변 `mm` 정밀 정지가 필요해 `:5020` 대신 `RealGpiodDriver`를 SSH로 직호출함.)*
3. **기기별 OS 이질성 + DDS 이슈**: RPi5(Debian 13 Docker) · Jetson(JetPack 6.x + 별도 `venv`). 시뮬에서도 DDS 참여자 번호 소진·8 MiB 버퍼 튜닝 이슈 반복(`EXPERIMENT_WORKLOG.md:190, 323`).
4. **TB3 도킹 제어 루프 격리**: `ROS_DOMAIN_ID=99`, `ROS_LOCALHOST_ONLY=1`로 Wi-Fi DDS 지터·외부 간섭 원천 차단.
5. **16일 마감 우선순위**: 실물 원테이크 완주를 먼저 잠그고, 전 기기 통합 DDS 및 `:5020 reg[2]` 확장은 Future Work로 분리.

---

## 3. 이중 로봇 충돌 방지 — 2계층 `Corridor Mutex` (`DEC-068`)

| 계층 | 구현 위치 | 실제 동작 |
| :--- | :--- | :--- |
| **논리 `CorridorMutex`** | `slot_mutex.py:258~298` · `orchestrator_node.py` | `threading.Lock()` 기반 락 (`SLOT_A/B` 진입 시 점유, `NG_ZONE` 생략). ROS 2 시뮬·`pytest 69/69` 검증 완료 |
| **실물 양방향 90° 엔코더 인터록** | `run_real_5node_integrated_test.py:869~1017` | `task-5659` 충돌 후 적용. **4개 지점 하드웨어 실측 검증, 실패 시 즉시 `ABORT`**:<br>• `BEFORE_SO101_OK/NG`: Dobot **`Y <= -140.0mm`** (`RIGHT90`) — 실패 `return 8`<br>• `park_so101_left90()`: 이동 후 **`pan <= 1120 ticks`** (`LEFT90`) — 실패 `return 6`<br>• `BEFORE_DOBOT_LOAD` / `BEFORE_DOBOT_RETURN`: SO-101 **`pan <= 1120 ticks`** 읽기 전용 재확인(`TOCTOU` 방어) — 실패 `return 6` |

*(실물에서는 `NG_ZONE` 진입 전에도 Dobot 우90°를 확인하도록 논리 락보다 보수적으로 잠금.)*

---

## 4. 실물 TB3 왕복 및 정밀 도킹 루프 (초기 4단계 대비 변경점)

```mermaid
flowchart LR
    S1["1. /odom 대칭 L자 복귀<br/>(+400mm → +90°)<br/>※ Nav2/AMCL/LiDAR 미사용"] --> S2["2. 전면 카메라 ArUco ID=10<br/>2-Stage 미세 보정<br/>(lever_gain=0.0 + 워터마크)"]
    S2 --> S3["3. settle_ms 안정화 대기<br/>※ 03a/03b 챔퍼 가이드 비접촉"]
    S3 -->|"허용 오차 내"| OK["RETURN_DOCKED<br/>(2.24mm / 0.05° · 0.02°)"]
    S3 -->|"오차 초과"| ERR["DOCK_TOL_EXCEED<br/>(imp1_dock_comp 1건 실측)"]
```

- **출항 (`Take 4`)**: `back_mm=550.0 → turn_deg=-90.0° → side_mm=400.0` (`/odom` 헤딩 홀드) → **MES `TB3 복귀 회수 (SLOT_A)` 수동 승인 대기(`TB3_WAITING_MES_RETURN`)**
- **복귀 도킹**: `+400mm → +90°` → `dock_two_stage()` (`today_imp1_20261222.py`) → **커플드 워터마크** 기반 Dobot 실시간 `(ΔX, ΔY, ΔR)` 보상 (`RETURN_TO_SLOT`)

---

## 5. `2-Slot` 교대 설계 vs 실물 `1-Slot` 실행

- **설계·시뮬(`slot_mutex.py`)**: 6상태 소유권 FSM (`READY_EMPTY → LOADING → FULL_WAIT → HANDOVER_LOCKED → ON_AMR → RETURNING_LOCKED`) + `WAIT_AVAILABLE_SLOT` 구현·테스트 완료.
- **실물(`logs/exp/`)**: **`SLOT_A` 단일 슬롯 `6/6` 원테이크** 완주. *(실측 타임스탬프 계산: 6구 적재 `T_fill_6 = 413.14초`, 물류 왕복 `T_logistics = 140.45초` → 2-Slot 교대 시 이론 절감 **`140.45초 (-25.4%)`**, 손익분기 `23.41초/개`, Corridor 제외한 최소 확실 이득 `106.98초 (-19.3%)`.)*
