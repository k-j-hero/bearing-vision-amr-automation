# 3D 실측 디지털 트윈 뷰어 (Three.js · Zero-Install)

> ROS 2 / Gazebo 없이 브라우저만으로 **실제 URDF · STL · DAE + 2026-12-22 실측 좌표**를 검증·시연하는 경량 3D 뷰어입니다.

## 실행 방법 (Windows / Ubuntu 공통, Node.js 필요)

1. *(최초 1회)* 공식 ROBOTIS Waffle Pi STL 다운로드 (Git 저장소 비대화 방지용 `logs/dev/` 저장):
   - **Windows PowerShell**: `.\bearing_ws\src\bearing_logistics\scripts\digital_twin\download_tb3_meshes.ps1`
   - **Ubuntu / Linux**: `bash bearing_ws/src/bearing_logistics/scripts/digital_twin/download_tb3_meshes.sh`
2. 로컬 정적 서버 실행:
   ```bash
   node bearing_ws/src/bearing_logistics/scripts/digital_twin/server.js
   ```
3. 브라우저 접속: `http://127.0.0.1:8787/`

## 반영된 실측 기준
- **Dobot Magician**: `dobot_teach_real.yaml` (플랜지 → 흡착컵 반경 `+59.7 mm` 보정 시 `SLOT_A↔B` 피치 `140.00 mm` 일치, `<up_axis>Z_UP</up_axis>` 이중 회전 및 내장 Blender 조명 `Light.002` 제거)
- **SO-101**: `so101_new_calib.urdf` + 13종 STL + `so101_12pockets_ik_real.json` `tray_frame` 기반 역산 월드 베이스(`[242.8, 169.7] mm`, Yaw `173.60°`)
- **TurtleBot3 Waffle Pi**: 공식 ROBOTIS STL 4종 + 2단 스태킹(LiDAR 위 추가 플레이트 + M3 황동 육각기둥) + `waffle_pi_tray_deck_m3_v3`(캐비티 바닥 `183.0 mm` = Dobot 실측 `+3.0 mm`, 바디 정중앙 `+4.2 mm`) + `ArUco ID=10` 마커(전방 카메라 `198.08 mm`, `Z=103 mm`)
- **도킹 가이드 (`03a`/`03b`)**: `package_bambu_print_pack.py` 기준 좌우 배치(`03a` `-Y`/`-184 mm`, `03b` `+Y`/`+184 mm`, 내벽 `±165 mm`)
- **카메라 역산**: `Innomaker 720p` (`H_cad_to_img` 분해, `22.2°`, `Z=634 mm`) · `D435i` (`smoke01.jpg` 투영 피팅, `36.2°`, `[354, -134, 433] mm`)
- **v2 고도화 (안전 인터록 · `NG_ZONE` · 계약 로그)**:
  - `Corridor Mutex` 공용 구역 박스 + 실시간 양방향 엔코더 인터록 판정(`SO-101 pan <= 1120`, `Dobot Y <= -140 mm`) + `Gazebo 구 HOME(+90°)` 주의 화살표
  - **`NG/606ZZ → NG_ZONE` 시연**: URDF 기반 추정 미리보기(미티칭 경고 명시) + 슬롯 카운트 미증가 + `CYCLE / NG / fail_code=NONE` 로그
  - **`NO_PART 스킵` 시연**: `UNKNOWN / NONE / NONE` 감지 시 로봇 미구동 및 `runs.csv` 미기록
  - **`충돌 재현 (인터록 비교)`**: `12/22 task-5659` 동시 진입 경고 재현 후 안전 복귀
  - 6상태 슬롯 소유권 FSM 카드 · 카운터 · 계약 로그 티커(`CYCLE`/`BATCH` `null` 규약) · 배속 조절(`0.5×/1×/2×`)
