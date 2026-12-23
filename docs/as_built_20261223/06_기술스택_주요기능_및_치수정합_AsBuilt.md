# 06. 기술 스택 · 주요 기능 · 실물 치수 정합 — As-Built (`2026-12-23`)

> **원본 명세 문서**: [`docs/06_기술스택_주요기능_및_통신프로토콜.md`](../06_기술스택_주요기능_및_통신프로토콜.md)

---

## 1. 기술 스택 실제 사용 점검표

| 계층 | 실제 사용 완료 (✅) | 설정/시뮬만 존재 (⚠️) | 미구현 / 제외 (❌) |
| :--- | :--- | :--- | :--- |
| **서비스 / IT** | `Vue 3`, `Vite`, `Axios`, `SSE`, `FastAPI`(순수 Python, `rclpy` 0줄), `PostgreSQL 16(Docker)`, `window.speechSynthesis`(TTS), `Three.js`(디지털 트윈 v2 Bright Studio), `SSAFY GMS` | — | `STT`, `rosbridge`, NG 이미지 `image_path` 영구 저장 |
| **이동·조작** | `Conveyor Belt`(`gpiod 1.6.3`), `SO-101`(2D 오프셋+티칭+`Jump 75mm`+`trim_deadband`), `Dobot Magician`(`pydobotplus` 직결), `TB3 Waffle Pi`(`/odom` L자 왕복 + `ArUco ID=10` 비전 도킹 + `twist_mux`) | `SLAM Toolbox`, `Nav2`, `AMCL`, `laser_filters`, `Modbus TCP :5020`(단품 PASS, `Take 4`는 SSH 직호출) | `LeRobot / ACT / PAI_STATIC / PAI_MOVING`, 실물 LiDAR `/scan` 주행, 컨베이어 정속 구동, `:5021` 미러 |
| **인지** | `Intel RealSense D435i`(RGB 전용, 정지존 `u=982`), `Innomaker 720p`(12포켓 추적), `OpenCV`(`solvePnP`, `cornerSubPix`), `PyTorch`, `YOLOv8s-cls v1~v3`, `PatchCore`(독립 평가), `Multi-Arch Probe`(독립 평가) | — | `D435i` Depth 기반 금속 파지, 손목 카메라 |
| **설계·시뮬** | `Onshape`, `3D Printing (Bambu)`, `STL/3MF`, `Gazebo Classic 11.10.2`, `URDF/Xacro`, `RViz2`, A4 실척 배치·주차매트 | `RoboDK+Gazebo` 통합관제 화면(별도 제작) | 작업대 본체 출력, `03a/03b` 챔퍼 물리 흡수 |
| **기반·통신** | `Ubuntu 22.04`, `Debian 13 + Docker(Humble ARM64)`, `JetPack 6.x`, `Python 3.10`, `HTTP REST/SSE`, `UDP JSON :5102`, `SSH(paramiko)`, `chrony`, `udev` | `CycloneDDS` 멀티노드 XML (실물 `Take 4`는 TB3 `LOCALHOST_ONLY=1` + SSH) | — |

---

## 2. 최종 확정 주요 기능 4대 축

1. **정지존 비전 규격·결함 검사 (`D435i` RGB + `OpenCV` + `YOLOv8s-cls v3`)**: `607ZZ`(OK) / `606·608ZZ`(이종 NG) / 표면결함 NG / `NO_PART` 판별 + `tight_crop_for_yolo()` + `Innomaker 720p` 상단 12포켓 추적.
2. **안전 인터록 기반 베어링 분류·핸드오버 (`SO-101` + `Dobot`)**: `SO-101` 동적 2D 비전 오프셋(`dx, dy`) + `NG_ZONE` 분리 투하 + `task-5659` 이후 **양방향 90° 엔코더 인터록**(`Dobot Y<=-140mm`, `SO-101 pan<=1120tk`).
3. **순수 비전 2-Stage AMR 정밀 도킹 (`TB3` + `ArUco ID=10`)**: `/odom` L자 왕복 후 `ArUco ID=10 (50mm)` + **`lever_gain=0.0`** + **커플드 워터마크** + Dobot 실시간 `(ΔX, ΔY, ΔR)` 보상 → **`2.24mm / 0.05°`** (`imp1_dock_comp` **`0.02°`**, 가이드 비접촉).
4. **2계층 영속 로깅 · 경량 MES · Read-Only AI 에이전트**: `runs.csv`(15컬럼)·`events.jsonl`(10키) → `PG16(Docker)` 멱등 적재 → `Vue 3` 관제·비교·**브라우저 TTS** + **SSAFY GMS Read-Only AI**(제어 개입 `0%`, 환각 `0%`, `SLA 15/15`, Track B 비용 `-86.7%`).

---

## 3. 실물 확정 기구 · 치수 · 보정 상수 (`DEC-068/069` 반영)

| 항목 | 실물 확정값 | 비고 |
| :--- | :--- | :--- |
| **베어링 물량 / 주력 규격** | `606ZZ(17.0)` / **`607ZZ(18.9, OK 주력)`** / `608ZZ(22.0)` — **각 20개 구매** | `04_dummy_608` **12개 출력 후 미사용** |
| **6구 트레이 (`01_suction_tray_v2`)** | `125×90×24mm`, 피치 **`35×54mm`** (`X=-35,0,+35 / Y=-27,+27`), 안착면 `11mm`, 반경 `+59.7mm` | 진공 흡착컵용으로 `docs/00` 대비 변경 |
| **TB3 상단 데크 (`02_waffle_pi_tray_deck_m3_v3`)** | `168×144×16mm`, `(±76, ±64mm)` 홀, 개구부 `128×93mm` (편측 여유 `1.5mm`), `Z_tray_seat=183.0mm` | `Dobot ΔZ +3.0mm` 실측 정합 |
| **작업대 / 트레이 슬롯 가이드** | 작업대 본체 미출력(실척 A4 매트 6장) + **슬롯 가이드(`05`/`06`) 신규 출력·사용** | `06`: `130×238×6.0mm`, `SLOT_A↔B` 피치 `140.000mm` |
| **도킹 코너 가이드 (`03a/03b`)** | `65×38×24mm` 대칭 쐐기 | 실물 사진상 바퀴와 여유 간격 → **비접촉(물리 흡수 미사용)** |
| **TB3 도킹 마커 (`ArUco ID=10`)** | `50×50mm` 300 DPI, 전면 카메라 `640×480`, `f=1299.3px`, `Z≈198.7mm` (`today_imp1_20261222.py` 최종 `TARGET_DX=198.69mm`, 구 `12/22` `n=20` 기준 `198.08mm`) | **레버암 `L≈270.5mm`** → `lever_gain=0.0` |
| **커플드 워터마크 (최종 `Take 4`)** | Dobot `[12.51, 210.50, 131.43]` ↔ ArUco `[198.69mm, -3.10mm, -1.19°]` | `tb3_to_dobot_yaw_deg = 180.0` 확정 |
| **SO-101 정지존 / `NG_ZONE` 티칭** | `u_pick=982.0, v_pick=328.5, open=2500` · `NG_APPROACH=[2974,1835,2434,2899,2013,2279]` · `NG_ZONE=[3010,2020,2452,2737,2013,2279]` | `wrist_roll=2013` 유지, `LEFT90 pan=1030 ≤ 1120` |
| **Dobot 대기 자세 / 엔코더 가드** | `RIGHT90`: `(0.0, -180.0, Z>=85.0)` · `Y <= -140.0mm` | `home() 40.6s`, 상/하차 `~16.4s` |
