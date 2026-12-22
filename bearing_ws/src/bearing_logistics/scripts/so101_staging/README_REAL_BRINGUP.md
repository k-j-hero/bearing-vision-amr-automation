# 실물 5-노드 Bringup 코드·설정 공유 번들 (`2026-12-22`)

> **파트 B 격리 스냅샷 안내**: 파트 A 소유 영역(`bearing_workcell/`, `bearing_interfaces/`, `bearing_description/`)과 Jetson `~/part-a-20261212/`는 일절 수정하지 않고, 실물 검증된 스테이징 코드·보정 JSON만 `bearing_logistics/` 하위에 모아 공유합니다.

## 1. 장비별 실물 코드·설정 위치

| 노드 | 원격 경로 | 리포지토리 미러 경로 (`bearing_ws/src/bearing_logistics/`) | 상태 |
| :--- | :--- | :--- | :--- |
| **② Jetson Orin Nano** (`192.168.55.1` via `135`) | `~/so101_staging/20261222/`<br>읽기전용 동결본: `~/so101_staging/20261222_FINAL_12POCKETS_PASS/` | `scripts/so101_staging/`<br>`config/so101_12pockets_ik_real.json`<br>`config/so101_teach_real.json`<br>`config/so101_my_follower_arm_calib.json`<br>`config/d435i_camera_config_real.json`<br>`config/d435i_belt_calib_real.json` | SO-101 **`12/12` 포켓 PASS**<br>D435i `EXP=100` 고정 + `0.12mm` 정지 검증<br>집게 중심·시차(`u_top_ref=1020, v_top_ref=339.5`) 실측 완료 *(재검증 대기)* |
| **③ 별도 Master RPi5** (`192.168.110.135`) | `~/bearing_ws/src/bearing_logistics/config/real_cell.yaml` | `config/real_cell_135_live.yaml`<br>`config/dobot_teach_real.yaml` | Dobot `SLOT_A/B ↔ TB3_DOCK` PASS<br>컨베이어(`141:5020`) 4-Phase PASS |
| **④ 컨베이어 RP5** (`192.168.110.141`) | `~/conveyor_staging/20261222/` | `scripts/conveyor_staging/` (`conveyor_driver.py`, `conveyor_modbus_server.py`, `conveyor_config.json`, `conveyor_calib.json`, `conv_speed_tuner.py`, `conv_step_ccw.py`, `start_modbus.sh` 등) | `49.7512 steps/mm`, `2,000 Hz`, `200mm(9,950 steps)` 탈조 0%, Modbus `:5020` 검증 완료 |
| **⑤ TB3 Waffle Pi** (`192.168.110.172`) | `~/bearing_tb3/` | `bearing_logistics/aruco_pose_core.py`, `scripts/aruco_dock_detector_node.py`, `bearing_logistics/precision_dock_core.py` (커밋 `9234f14` 기포함) | `imp1` 2-Stage 정밀 도킹 **`5/5 PASS`** (`err_ref mean=1.02mm`, `max=1.61mm`) |

## 2. 핵심 검증 파라미터 요약

* **SO-101 (`STS3215`, `/dev/so101`)**:
  * 영점: `2048.0` (EEPROM 6/6 일치, `P=16, D=32, I=0, DZ=(1,1)`).
  * 트레이 프레임: `yaw = +6.04° / +5.89°`, 직교도 **`90.10°`**, 스케일 `1.0263 / 1.0271`, `SLOT_B` 오프셋 `[+1.5, -1.5, 0.0]mm` (`B4` `+1.0mm +Y`).
  * 필수 안전 규칙: **`Jump(SAFE_Z = +75mm)` + 비례 속도 `SyncWrite(0x83, addr=42, 6B)` + 완전 정지 대기 + `trim_deadband` (`APPROACH max=24 tk`, `PLACE max=10 tk`)**.
  * 그리퍼: `grip_open_pick = 2460`(컨베이어 오픈 픽업), `grip_open_release = 2280`(트레이 최소 열림 릴리스), `grip_close = 2160`.
* **D435i RGB (`/dev/video6`, `/dev/v4l/by-id/...`, `1280×720@30fps`)**:
  * 수동 노출: `AE=1, EXP=100, GAIN=64, AWB=0, WB=4600K` (`sat250=0.78~0.85%`, 베어링 글레어 `0.00~0.08%`).
  * OpenCV 검출: 매트 블랙 벨트 `belt_poly` ROI + `threshold=75` + `RETR_CCOMP` 외경+상면 내경(홀) 이중 검출 (`0.230 mm/px`).
  * 컨베이어 2차 다항 보정 `mm(u)`: 잔차 최대 `0.34mm`, 2회 폐루프 정지 오차 **`+0.12 mm` (`±0.50 px`)**.
  * 닫힌 집게 끝 중심 실측(`grip_close=2164`): **`(u_jaw=1010, v_jaw=357.5)`**, 시차(`u_top-u_bot=+10, v_top-v_bot=-18`) 반영 **`u_top_ref=1020.0, v_top_ref=339.5`**.
* **컨베이어 RP5 (`17HS4401`, `gpiod 1.6.3`)**:
  * `CCW dir=1`, `MIN 90.6Hz`, `MAX ~6,180Hz`, 권장 `2,000Hz`, `49.7512 steps/mm`, `ratio=0.0000025`, `ramp=500`.

## 3. 빠른 실행 명령 (비밀번호는 환경변수로만 주입!)

```bash
# ④ 컨베이어 RP5 Modbus TCP :5020 서버
~/conveyor_staging/20261222/start_modbus.sh

# ② Jetson SO-101 12포켓 검증 실행 (예: SLOT_A_P0)
python3 ~/so101_staging/20261222/so101_run_pocket.py SLOT_A_P0 --speed 180 --acc 20 --pause 2.0

# ① 노트북에서 듀얼 카메라 정렬 뷰어 터널 (http://127.0.0.1:8088)
RPI_PASS=<pw> python3 bearing_ws/src/bearing_logistics/scripts/so101_staging/run_cam_preview_tunnel.py

# ① 노트북에서 컨베이어 + D435i + SO-101 2D 동적 픽업 연습 (--pick-only)
RP5_PASS=<pw> RPI_PASS=<pw> python3 bearing_ws/src/bearing_logistics/scripts/so101_staging/e2e_conv_vision_so101.py --pick-only --u-pick 1020.0 --v-pick 339.5
```
