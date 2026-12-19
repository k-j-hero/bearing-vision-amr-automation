# Read-Only 관제·진단 AI 에이전트 실전 테스트 시나리오 가이드

> [seed_agent_scenarios.py](seed_agent_scenarios.py)가 PostgreSQL(`work_orders`, `runs`, `events`, `incident_resolutions`)에 적재하는 4개 현장 시나리오와 MES UI/API 테스트 체크리스트입니다. (`logs/exp/` 공식 실험 파일은 건드리지 않습니다.)

---

## 1. 적재되는 시나리오 & 더미 데이터 요약

| 시나리오 (`exp_tag` · `jig_ver`) | 현장 상황 | 검증할 AI 에이전트 기능 |
| :--- | :--- | :--- |
| **시나리오 1: `demo_baseline` (`v0_raw`)** | • `VIS_GLARE_FAIL` **2회 반복**(`glare_pixel_ratio` 0.41, 0.36)<br>• `SLOT_A` 3번 포켓 안착 오차 집중(`2.95mm`)<br>• `606ZZ` 소형 혼입 1건 `NG_ZONE(-1)` 분리<br>• `DOCK_TOL_EXCEED` (`11.40mm / 3.45°`) + 2-Slot 대기 `3,850ms` | • **`diagnose`**: `recurring_count >= 2` 반복 재발 경보 + `Time Capsule` 직전 인과 + `Living KB` 과거 디퓨저 조치 힌트<br>• **`health-brief`**: 4구역 `Attention Score` 위험 순위(`tb3_docking`, `vision_light`) + `Loss Pareto` |
| **시나리오 2: `demo_imp1` (`v1_chamfer`)** | • 링조명 확산판 + 챔퍼 가이드 + 감속 도킹 적용<br>• `608ZZ` 12구(2배치) 무장애 완주 + `606ZZ` 1건 분리<br>• 도킹 `2.45mm / 0.65°`, 안착 `~0.72mm`, 대기 `0ms` | • **`compare` · `report`**: Baseline 대비 사이클 시간·안착 오차·도킹 오차·대기 감소율(%) 수치 무환각 비교 및 SOP 개정 권고 포함 마크다운 생성 |
| **시나리오 3: `demo_bottleneck` (`v1_chamfer`)** | • 도킹 오차가 장애 발생 전 **`2.6 -> 3.4 -> 4.9 -> 6.8 -> 8.1 -> 9.6mm`** 로 상승 드리프트<br>• `WAIT_AVAILABLE_SLOT` 4회(`~1.5s`씩) 발생 | • **`health-brief`**: `DOCK_TOL_EXCEED` 터지기 전 **선제 드리프트 경고** 및 `dobot_slot` 2-Slot 병목 + `amr_waypoints.dropoff_dwell_ms` 튜닝 `imp*` 제안 |
| **시나리오 4: `Living KB` (`incident_resolutions` 5건)** | • `VIS_GLARE_FAIL`, `DOCK_TOL_EXCEED`, `JIG_GRASP_FAIL`, `CAL_MARKER_MISS`, `COM_TIMEOUT` 5종 과거 현장 조치 & SOP 개정 초안 3건 | • **`diagnose` (`past_case_hint`)** · **`report` (`SOP 개정 권고`)** 반영 확인 |

---

## 2. 바로 테스트하는 방법

### Step 1. 더미 데이터 적재 / 초기화
```bash
cd mes_app/backend
~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --reset
```
*(테스트 후 정리하려면 `--clean-only`)*

### Step 2. MES 백엔드 실행 후 UI에서 확인
```bash
~/.venvs/bearing-mes/bin/uvicorn app.main:app --host 127.0.0.1 --port 8000
```
브라우저에서 `http://127.0.0.1:8000` 접속 후:
1. **Tab 1 (`실시간 E2E 관제 · 운전`)** → `현재 상태 즉시 진단` / `라인 병목·드리프트 분석` 클릭 → 4구역 `Attention Score`, `Loss Pareto`, `다음 imp* 개선 제안` 확인
2. **Tab 2 (`실험 KPI 비교 · 로그 분석`)**:
   * **DB 보유 실험 코호트 요약**에서 `demo_baseline` → **Baseline**, `demo_imp1` → **Target** 클릭
   * **AI 로그 질의** 추천 질문 테스트:
     * `"demo_baseline과 demo_imp1의 도킹 위치 오차와 2-Slot 대기 시간 변화를 수치로 비교해줘."`
     * `"demo_bottleneck 실험에서 도킹 오차 드리프트와 2-Slot 병목 원인이 뭐야?"`
   * **리포트 스튜디오** → `현재 비교 조건으로 리포트 생성` 클릭 → **KPI 변화 + 시간 손실 Pareto + 작업자 조치 기반 SOP 개정 권고** 마크다운 확인

### Step 3. 실시간 장애 + `Time Capsule` + `Living KB` + `이중 적재 인터록` 라이브 주입 테스트
MES 서버가 켜진 상태에서 아래 명령 중 하나를 실행하면 SSE 경보 배너가 즉시 뜨고 AI 자동 진단이 실행됩니다:
```bash
# 1) 유광 608ZZ 난반사 장애 + Time Capsule + Living KB 힌트
~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --inject-live glare

# 2) SLOT_B ON_AMR 상태에서 COM_TIMEOUT 발생 -> 이중 적재 인터록 & RESUME_RETURN 가이드 확인
~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --inject-live interlock

# 3) 도킹 오차 11.40mm 초과 (DOCK_TOL_EXCEED)
~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --inject-live dock

# 4) 정상 가동 상태로 복귀
~/.venvs/bearing-mes/bin/python scripts/seed_agent_scenarios.py --inject-live healthy
```
