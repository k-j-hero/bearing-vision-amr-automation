# 실물 투입 복붙용 1장 체크리스트 (2026-12-21 Sim-to-Real Bringup)

> **원칙**: 한 번에 다 연결하지 않는다. **단독 스모크(각 15분) → 구간 연결 → 통합 1배치(`baseline_real`)** 순서로 진행한다.
> **설정 파일**: 동결된 `bearing_interfaces/config/config.yaml`은 건드리지 말고, `real_cell_template.yaml`을 `real_cell.yaml`로 복사해 현장 실측값만 채운다.

---

## 0. 출력물 · 마커 사전 준비 (5분)
- [ ] **종이 마커 인쇄 (반드시 100% 실제 크기, 배율 자동맞춤 OFF, 무광 용지)**
  - `docs/bringup/markers/aruco_4x4_50_id0_50mm_300dpi.png` → 작업대 비간섭 코너 평면 부착 (`worktable_marker_frame` 원점)
  - `docs/bringup/markers/aruco_4x4_50_id10_50mm_300dpi.png` → L자 벽면에 **flush 밀착**, 마커 중심 높이 **`Z = 93 mm`** (Waffle Pi 카메라 광축)
  - *자가 검증*: 출력 후 **검정 사각형 변이 정확히 `50.0 mm`**인지 자로 확인!
- [ ] **3D 출력물 검수 (`bearing_ws/src/bearing_logistics/meshes/print_bambu/`)**
  - `suction_tray_v2`: 상판 `Ø24mm` 흡착면 매끄러움 확인, `608ZZ` 포켓 낙하 유격 확인
  - `waffle_pi_tray_deck_m3_v3`: 공식 홀 `(±76, ±64)` M3 육각기둥 가조립
- [ ] **안전 표시**: 작업대에 SO-101/Dobot 간섭 영역 마스킹 테이프 표시 + E-Stop 위치 공유

---

## 1. 5-노드 네트워크 · 시간 · udev 고정 (15분)
```bash
# 1) 설정 파일 생성 (IP/높이/Waypoint 실측값 입력)
cp bearing_ws/src/bearing_logistics/config/real_cell_template.yaml \
   bearing_ws/src/bearing_logistics/config/real_cell.yaml

# 2) 각 RPi(③/④/⑤) 및 Jetson(②)에 udev/chrony/cyclonedds 적용
sudo cp bearing_ws/src/bearing_logistics/config/network/99-bearing-ot.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/so101 /dev/dobot /dev/opencr

# 3) ③ 별도 RPi chrony 마스터
sudo cp bearing_ws/src/bearing_logistics/config/network/chrony_rpi_master.conf /etc/chrony/conf.d/
sudo systemctl restart chrony && chronyc tracking

# 4) 전 노드 공통 환경변수 (.bashrc 또는 런치 스크립트)
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/bearing_ws/src/bearing_logistics/config/network/cyclonedds.xml"

# 5) Jetson SSH 키 등록 (비밀번호 입력 생략용)
ssh-copy-id ssafy@192.168.55.1
```

---

## 2. 물리 배치 순서 (줄자질 X — 제약 큰 순서대로!)
1. **Dobot + 도킹된 Waffle Pi** 먼저 배치: 팔이 **Waffle Pi 상판 중심(`base_footprint - 64mm`)**까지 `r <= 270mm` 여유롭게 닿는지 확인
2. **`SLOT_A` / `SLOT_B`** 배치: Dobot + SO-101 **양쪽 다** 닿는지 확인
3. **컨베이어 픽존 + `NG_ZONE`** 배치: SO-101 도달·간섭 확인
4. **상단 D435i(1/4"-20 클램프 암, 높이 `45~65cm`) + 바닥 `ArUco ID=0`** 고정: 한 프레임에 4개 구역 모두 여백 `10%` 이상 + **USB 케이블 스트레인 릴리프(케이블타이)** + 조명 앞 A4 디퓨저
5. 실측값을 `real_cell.yaml`에 반영

---

## 3. 단독 스모크 테스트 (각 15분)

### ① TB3 카메라 캘리브레이션 + 50mm ArUco 정밀 도킹
```bash
# 카메라 캘리브레이션
ros2 run bearing_logistics tb3_cam_calibrate.py

# SLAM 맵 저장 후 Nav2 실행 (별도 터미널)
ros2 launch bearing_logistics tb3_nav2_real.launch.py map:=/path/to/cell_map.yaml
```
* 확인: `target_dx_m` 정차 시 `dock_pos_err_mm <= 10.0`, `dock_yaw_err_deg <= 3.0`

### ② Dobot Magician 석션 3점 티칭 (`/dev/dobot`)
```bash
ros2 run bearing_logistics dobot_teach_cli.py --port /dev/dobot
```
* `SLOT_A`, `SLOT_B`, `TB3` 3점 실측 저장 → `dobot_teach.yaml` 갱신 → 석션 펌프 진공 지연(`300~500ms`) 및 1회 왕복 확인

### ③ 컨베이어 RPi5 (`:5020`) + D435i + SO-101 (파트 A)
* 컨베이어 `reg[0]=1` → `reg[1]=3 (DONE)` 1스텝 공급 & `step_pulses` 확인
* 상단 D435i 실물 베어링(`608ZZ`/`607ZZ`/`606ZZ`) 촬영 → `sim-mark-v1.pt` 신뢰도 확인 *(낮으면 현장 캡처 재학습 또는 외경 Rule 폴백)*
* SO-101 저속(`0.25`) 영점 확인 + **컨베이어 상공 픽 높이 확인** *(수직-TCP IK `+15mm` 한계 유의)*

### ④ 경량 MES (노트북 IT Level 3)
```bash
cd mes_app && docker compose up -d
cd backend && env -u PYTHONPATH ~/.venvs/bearing-mes/bin/uvicorn app.main:app --host 0.0.0.0 --port 8000
```
* 확인: `curl http://127.0.0.1:8000/api/health` → `db_connected=true`, `gms_configured=true`

---

## 4. 통합 1배치 완주 → `baseline_real` 박제
```bash
ros2 launch bearing_logistics logistics.launch.py \
  mode:=real \
  config_path:=$PWD/bearing_ws/src/bearing_logistics/config/real_cell.yaml \
  dobot_teach_config_path:=$PWD/bearing_ws/src/bearing_logistics/config/dobot_teach.yaml \
  dock_marker_size_m:=0.05 \
  dock_target_dx_m:=0.10 \
  mes_api_url:=http://192.168.50.10:8000
```
* **성공 기준 (1순위 생존선)**:
  - `SLOT_A` 6구 → 도킹 → Dobot 석션 상차 → 하역(`CONFIRM_UNLOAD`) → 복귀 도킹 → 빈 트레이 원위치 반납
  - `runs.csv`(15컬럼, `CYCLE`/`BATCH` 분리) & `events.jsonl` 생성 + PostgreSQL 동기화
  - 확보 직후 `exp_tag="baseline_real"`, `log_dir="logs/exp"`로 1차 기준선 박제 → 이후 **한 번에 한 변수만** 개선해 `imp1` 비교 확보!

---

## 5. 내일 절대 하지 말 것 (시간 보호)
* `baseline_real` 확보 전 Physical AI 학습 금지
* MES UI/AI 에이전트 신규 기능 추가 금지
* 도킹 실패 시 소프트웨어 튜닝에 30분 이상 매달리지 말고 물리 정렬 가이드(`dock_guide_left/right_v1`)로 흡수
