# 파트 A · 흐림과 반사가 있는 연속 공정 시험

2026-12-13 · 임나경 · `feat/a-init` · `a8252cd` 기반 개발본 · `sim/dev_test`

**재시험 한 회차에서 18개 공급, 12개 적재, 6개 분리 후 두 슬롯 대기까지 확인했다.** 두 장 모두 흐릴 때는 피킹을 보류했다. 별도의 비상정지 후 지연 응답 시험은 16건 모두 실패해 전체 물류 연동은 보류한다.

[연속 공정 화면](../../../logs/dev/line-kFF8g7OJ/full2/review.html) · [지속 흐림 화면](../../../logs/dev/line-kFF8g7OJ/hold2/review.html) · [최초 중단 화면](../../../logs/dev/line-kFF8g7OJ/full/review.html) · [전체 시험 기록](../../../logs/dev/line-kFF8g7OJ/)

## 어디서 멈췄고 무엇을 고쳤나

[첫 회차](../../../logs/dev/line-kFF8g7OJ/full/timing-review.json)는 네 개를 처리한 다음 다섯 번째 부품에서 멈췄다. 반사가 사라진 영상은 정상이었지만 첫 판정 후 다음 영상을 기다리면서 총 514 ms가 걸렸다. 500 ms 목표를 초과해 `budget_expired`, 최종 응답은 `NONE / VIS_GLARE_FAIL`, 피킹 좌표는 0이었다. [지속 흐림 첫 시험](../../../logs/dev/line-kFF8g7OJ/hold/timing-review.json)은 417 ms에 좌표 0을 반환했다. 두 번째 영상 처리 기한이 지나 한 장만 판정했다. 두 장 모두 흐림을 판정했다는 증거가 없어 이 회차는 제외하고 재시험했다.

[카메라 수신](bearing_workcell/camera.py)과 [Jetson 검사](bearing_workcell/jetson.py)를 변경해 첫 영상을 분석하는 동안 들어온 새 노출도 사용할 수 있게 했다. [재시험 기록](../../../logs/dev/line-kFF8g7OJ/full2/timing-review.json)에서 같은 순번의 반사 조건은 두 번째 영상 대기·디코딩이 99.48 ms에서 24.25 ms로, 총 검사 시간이 514 ms에서 310 ms로 줄었다. 첫 영상 대기와 추론 시간도 달라졌으므로 전체 단축분을 수신 변경 하나의 효과로 해석할 수 없다.

| 공급 순서 | 최초 영상 | 첫 회차 | 재시험 | 제어기 목적지 |
|---|---|---:|---:|---|
| 1 | 608ZZ 표식과 흐림 | 449 ms | 322 ms | 분리 |
| 3 | 608ZZ 정상과 흐림 | 458 ms | 347 ms | A 첫 번째 칸 |
| 5 | 608ZZ 정상과 국소 반사 | 514 ms 보류 | 310 ms | A 두 번째 칸 |
| 10 | 608ZZ 표식과 흐림 | 미도달 | 389 ms | 분리 |

영상은 연속 공정 화면의 **Jetson 검사 근거**에서 2·4·6·11번을 선택해 확인한다. 목록 1번은 빈 벨트다. [23장 대조 결과](../../../logs/dev/line-kFF8g7OJ/full2/optical-audit.json)에서 재촬영한 요청은 예정한 네 건과 일치했다. 새로 촬영한 같은 시나리오이며 독립 결함 데이터에 대한 정확도 시험은 별도다.

## 공정 결과와 병목

- [공정 검증](../../../logs/dev/line-kFF8g7OJ/full2/team-audit.json)에서 608ZZ와 606ZZ 주문에 각각 6개씩 적재하고, 표식 4개와 표면은 정상이지만 규격이 다른 2개를 분리했다. 두 번째 주문의 표식 2개는 규격도 달랐다. [중앙 기록](../../../logs/dev/trial-20261213T043324732043Z/central/) 18행과 이벤트 149건을 대조했다. 동작 요청 18건이 완료됐고 두 슬롯이 차면 `WAIT_AVAILABLE_SLOT`에 들어갔다. 모의 위치 편차는 과정 중 최대 0.498 mm, 종료 시 최대 0.494 mm였다.
- 빈 벨트를 포함한 19회 Jetson 검사 시간은 중앙값 205 ms, 95백분위 351.2 ms, 최장 389 ms였다. 여기서 `step_ms`는 검사 서비스 내부 시간이다. 전체 네트워크 왕복 시간은 별도다.
- 공정 전체 265.979초 중 18개 부품의 팔 동작 201.155초(75.6%), 공급 44.928초(16.9%), 검사 4.260초(1.6%)였다. 나머지 15.636초에는 빈 벨트 확인, 준비와 통신, 시험 도구의 확인 작업이 포함된다. 팔 동작의 중앙값은 A 9.79초, B 11.22초, 분리 12.52초다. 다음 병목 분석은 분리 경로의 접근·파지·이동·해제 단계별 시간을 먼저 비교한다. 관절 속도와 가속도 한도는 유지한다.
- [지속 흐림 검증](../../../logs/dev/line-kFF8g7OJ/hold2/hold-audit.json)에서는 608ZZ 정상 한 개의 두 영상이 모두 흐렸다. [서로 다른 촬영 시각](../../../logs/dev/line-kFF8g7OJ/hold2/timing-review.json)에서 두 번 보류했고 395 ms에 `NONE / VIS_GLARE_FAIL`과 좌표 0을 반환했다. 오류 상태에서 3.042초간 57회 관찰한 결과 공급 요청·피드백은 0이었고 추가 액션과 팔 이동은 관측되지 않았다. [중앙 기록](../../../logs/dev/trial-20261213T043804951995Z/central/)의 `NG / VIS_GLARE_FAIL` 한 행은 검사 실패다. 불량 분리 실적으로 합산하지 않는다.

## 전체 물류 연동을 보류한 이유

[네 패키지 빌드](../../../logs/dev/line-kFF8g7OJ/checked/build.log)와 [자동 시험](../../../logs/dev/line-kFF8g7OJ/checked/results.log)에서 파트 A 503건, 파트 B 11건이 통과했다. 검사, 피킹, 트레이 인계, 작업 지시의 ROS 2 인터페이스 출력도 보관한 정의와 일치했다.

[별도 모의 시험](../../../logs/dev/line-kFF8g7OJ/checked/stop/checks.json)은 검사 또는 피킹 응답 직전에 비상정지를 발생시켰다. 16건 모두 정지 뒤에 주기 완료가 기록됐다. 늦은 피킹 요청 8건과 만재 이벤트 4건이 포함된다. 이 결과는 실물 팔의 움직임을 측정한 값이 아니다. 파트 B의 [주기 제어기](../bearing_logistics/bearing_logistics_py/cycle_fsm.py)에서 정지 이전에 시작한 응답을 정지 해제 뒤에도 무효로 처리하고, 동작 요청 및 카운트 갱신 전에 유효성을 확인하는 수정이 필요하다. 해당 변경과 복구 후 미확정 부품의 재공급 차단을 검증할 때까지 물류 시험과 실물 구동을 보류한다.

## 데이터가 이동한 경로

```mermaid
flowchart TD
    B["노트북의 팀 중앙 제어기 · 주문과 공급"] --> C["모의 컨베이어 한 단계 이송 후 정지"]
    C --> I["검사 요청 한 건"]
    G["Gazebo 상단 카메라 · PNG와 카메라 정보"] --> U["USB 네트워크 · ROS 2"]
    U --> J["실물 Jetson · 새 원본 보존 후 시험 효과 적용"]
    I --> J
    J --> V["마커 보정, 위치와 규격, 표면 검사"]
    V -->|흐림 또는 국소 반사| R{"새 노출에서 같은 부품과 위치를 재확인했나"}
    R -->|불확실 또는 기한 초과| H["보류 · 좌표 0 · 제어기 오류 상태 관찰"]
    R -->|확인| D["중앙 제어기 · 주문과 대조하고 목적지 지정"]
    V -->|판정 확정| D
    D --> K["실물 Jetson · 동작 요청 처리와 역기구학"]
    K --> S["노트북 · 관절 한도와 정기구학 확인 후 Gazebo 팔 구동"]
    S --> T["분리 또는 적재 위치 확인 · 두 트레이가 차면 대기"]
```

- [시험 카메라](tools/optical_line_camera.py)는 원본 크기 1280×720, 무손실 PNG, `sim/dev_test`에서만 동작한다. 빈 벨트를 0번으로 둔다. 첫 번째, 세 번째, 열 번째 공급의 첫 영상에 표준편차 1.8픽셀 흐림을 넣었다. 다섯 번째에서는 명목 정지점 근처에 흰 타원을 55% 혼합했다. 다른 촬영은 원본을 사용했다. 별도 시험은 첫 부품의 두 영상 모두 흐리게 했다. 정답이나 주문 정보는 영상 생성기에 전달하지 않았다.
- [이전 재촬영 기준](OPTICAL_RECAPTURE.md)을 유지했다. 첫 영상의 디코딩이 끝난 뒤 수신이 시작된 최신 영상과 카메라 정보 한 쌍을 활용한다. 분석 도중 새 쌍이 도착하면 추가 수신 대기를 줄인다. 이전 요청에서 넘어온 영상, 경계 전부터 수신 중이던 쌍, 촬영 시각 역전, 카메라 변경, 위치 불일치, 시간 부족은 허용하지 않는다. 약한 분류 후보를 재확인하는 경로는 순차 대기를 유지한다.
- 승인된 재촬영은 `alternate.png`가 최초 영상이고 `source.png`가 판정 영상이다. 보류 시 최초 영상을 `source.png`에 유지한다. 효과를 넣기 전 원본은 별도 `optical-*` 폴더의 `005-0.png`, `005-1.png`처럼 공급 번호와 재촬영 순서로 찾는다. [원본 대조](tools/audit_optical_line.py)는 시각·해시·카메라 정보·효과 재계산을 확인한다. 원본 파일 해시는 정확히 일치해야 하고 ARM과 x86의 영상 연산 반올림 차이만 채널당 1까지 허용한다.
- [공정 대조](tools/audit_team_hil.py)는 중앙 제어기의 기록과 검사·동작 응답, 목표 관절각과 모의 안착 위치를 대조한다. 재검산은 저장된 후보 점수를 사용한다. [보류 관찰](tools/verify_optical_hold.py)은 첫 오류부터 정해진 관찰이 끝날 때까지 정지나 재개를 강제하지 않는다. 시험 종료용 비상정지는 그 뒤에 보낸다.
- 실제 보드는 영상 검사와 모의 피킹 액션 및 역기구학을 맡았다. 중앙 제어기는 노트북에서 실행했다. 모의 집게는 임시 고정 조인트를 사용하며 시험 도구가 분리품을 한 개씩 치운다. 트레이 오차는 Gazebo 모델 좌표 기준이다. 실물 D435i 전송량, 실제 결함 검출률, 마찰 파지, 실물 컨베이어, 라즈베리파이와 두봇·TB3 이송은 이 시험 범위에 포함되지 않는다.

## 재현 순서

1. [연결과 종료 방법](HIL_RETEST.md#같은-시험을-실행하는-순서)에 따라 전용 SSH 소켓을 준비한다. 노트북의 각 터미널에서 저장소 루트로 이동해 `source .vscode/part-a.bash`, `export ROS_LOCALHOST_ONLY=1`을 실행한다. 빌드한 네 패키지와 전용 USB 네트워크를 사용한다. 실물 모터와 다른 제어기를 연결하지 않는다.
2. 노트북에서 아래 월드를 시작한다. 매회 비어 있는 새 월드, 새 영상 수신기와 검사 서비스로 시작한다.

```bash
ros2 launch bearing_workcell bench.launch.py gui:=false hil:=true tray:=reference native_inspection:=true route_fixture:=true route_feed:=true
```

3. Jetson의 `~/part-a-20261212`에서 `source jetson.bash`를 실행한다. 노트북의 `bearing_ws/src/bearing_workcell`에서 파이썬 패키지와 `tools/optical_line_camera.py`를 복사한 전용 시험 폴더를 `sim`에 둔다. 이번에는 `sim="$PWD/logs/dev/line-kFF8g7OJ/sim2"`였다. [실행 소스 해시](../../../logs/dev/line-kFF8g7OJ/source2.sha256)를 확인한다. 비전 서비스에만 시험 사본을 사용한다. 기본 설치본, 드라이버와 수신 버퍼는 유지한다.

```bash
PYTHONPATH="$sim:$PYTHONPATH" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  python -u "$sim/tools/optical_line_camera.py" --scenario transient \
  --warmup-roi logs/dev/inspect-20261212T101741041239Z/1797070683252096193/roi.png \
  --warmup-sha256 d4ce7d317c2c7fb19d5ec7214815e044c205f3a091bac3b1bac28815102000f6
```

예열에만 쓰는 이전 시뮬레이션 이미지가 없는 보드에서는 두 예열 인자를 함께 생략하고 첫 요청의 시간을 별도 기록한다.

4. 보드에서 `SIM ONLY /cell/inspect ready`를 확인하고 별도 노트북 터미널에서 `python -m bearing_workcell.hil --native`를 실행한다. `HIL camera relay active`가 표시될 때까지 기다린다. 전용 SSH 소켓이 있는 노트북 터미널에서 아래 공정 명령을 실행한다. 지속 흐림 시험은 앞 회차를 종료한 뒤 2~4단계에서 `transient`를 `persistent`로, `verify_team_hil.py`를 `verify_optical_hold.py`로 바꾼다.

```bash
tools=bearing_ws/src/bearing_workcell/tools
python "$tools/verify_team_hil.py" --jetson-plan-socket "$session_dir/master"
```

5. 시험 명령이 끝나면 송신기, 보드 서비스와 Gazebo를 각각 종료한다. `Trial evidence` 폴더를 `trial`로 두고 `Evidence`와 `Optical inputs` 폴더는 노트북 `logs/dev/` 아래의 새 회차 폴더에 복사해 각각 `board`, `optical`로 둔다. 두 시험은 해당 회차의 경로로 따로 확인한다. 마지막으로 시험용 SSH 연결을 닫는다.

```bash
# 연속 공정
python "$tools/audit_team_hil.py" "$trial" "$board"
python "$tools/audit_optical_line.py" --scenario transient "$board" "$optical"

# 지속 흐림 회차의 경로로 전환한 후
python "$tools/verify_optical_hold.py" --audit "$trial" "$board"
python "$tools/audit_optical_line.py" --scenario persistent "$board" "$optical"
```

중앙 기록은 각 `trial/central`의 `runs.csv`와 `events.jsonl`을 사용한다. 로컬 증빙 링크는 이 노트북에서만 열린다.
