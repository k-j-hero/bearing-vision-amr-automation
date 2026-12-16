# 파트 A 안착·배출·검사와 팀 제어기 재시험

2026-12-15 · 임나경 · `feat/a-init` · `sim/dev_test` · 일부 오류 주입은 `mock/dev_test`

**확인한 마지막 상태는 두 슬롯이 모두 찬 `WAIT_AVAILABLE_SLOT`이다.** [Gate 2](../../../docs/05_Gate별_통합체크리스트.md)의 실제 물류 연결과 복구가 남아 있다. 공식 실험 데이터는 생성하지 않았다. 아래 `logs/dev` 링크는 시험한 노트북의 로컬 근거다.

## 1. 한 사이클에서 확인한 것

노트북에서 Gazebo Classic이 정지형 벨트, 모의 부품, 탑뷰 영상과 SO-101을 구동한다. 팀 제어기가 Modbus 공급 완료 후 검사를 요청한다. USB 네트워크로 1280×720 무손실 PNG와 CameraInfo를 받은 실물 Jetson이 마커 보정, 외경 측정, 표면 검사와 경로 계산을 맡는다. 제어기가 규격·판정으로 목적지를 정하고, 피킹 액션은 노트북의 모의 팔에 명령한다. 중앙 로그는 팀 제어기만 기록한다.

| 확인 대상 | 결과와 근거 |
|---|---|
| 첫 시험 | [14번째 입력](../../../logs/dev/part-a-gate2-1215-UH5QH96p/batch-v1sgehjt/trial.log)에서 606ZZ 양품을 NG로 분류해 중단했다. [원본 판정](../../../logs/dev/part-a-gate2-1215-UH5QH96p/batch-v1sgehjt/board/logs/dev/inspect-20261215T082415431257Z/1797323267823927841/inspection.json)의 외경은 17.025 mm였고 표면 대비는 OK, 모델의 표식 점수는 0.596이었다. |
| 같은 입력 재검사 | 원통 보정에 성공한 606ZZ의 검출기 입력만 86×86에서 중앙 66×66으로 잘라 608ZZ와 비슷한 영상 크기로 맞췄다. 크기와 표면 대비, 반사, 미세 표식 검사는 원래 영상에서 유지했다. [저장 영상 재추론](../../../logs/dev/part-a-gate2-1215-UH5QH96p/crop-replay.json)에서 해당 입력의 정상 점수는 0.736이었고 앞선 13개와 빈 벨트 결과는 유지됐다. |
| 새 월드에서 연속 재시험 | [영상·경로·제어기 기록 대조](../../../logs/dev/part-a-gate2-1215-UH5QH96p/batch-wwbiphwq/audit.json) 결과 18회 중 608ZZ 6개와 606ZZ 6개 적재, 표식 4개와 규격 불일치 2개 배출. 빈 벨트 포함 검사 19회, 중앙값 198 ms, 최댓값 250 ms. 피킹 최장 12.673초. 마지막 적재 중심 편차는 최대 0.0134 mm로 고정 지그 모의 물리 좌표 기준이다. |
| 연속 배출 | 팀 제어기 시험에서는 배출 때마다 지그에서 부품을 제거한다. [별도 배출판 시험](../../../logs/dev/part-a-gate2-1215-UH5QH96p/rejects-final/trial.log)은 세 개를 치우지 않고 쌓임을 확인했다. 네 번째 거부 시 관절 이동 명령 0건, 현재 자세 유지 명령 1건이었다. |
| 정지와 복구 | [정지·취소 시험](../../../logs/dev/part-a-gate2-1215-UH5QH96p/gaz.log)에서 접근 중 관절 안정까지 각각 81.1 ms, 80.0 ms가 걸렸다. [빈 작업 셀 복구](../../../logs/dev/part-a-gate2-1215-UH5QH96p/idle-ln2wnrsw/central/events.jsonl)에서 정지 해제 후까지 ERROR를 유지했고 복구 확인 뒤 IDLE이 됐다. 중앙 제어기 기록은 557 ms다. |

### 별도 이동 트레이와 가상 인계

패키지 회귀 시험 두 개를 함께 실행하던 중 [첫 시험](../../../logs/dev/part-a-gate2-1215-UH5QH96p/moving.log)에서 세 번째 부품을 놓은 뒤 시간 제한으로 중단했다. 팔과 공급을 정지하고 새 월드에서 기존 시간 제한을 유지한 채 다른 시험을 분리했다. [Jetson 재시험 대조](../../../logs/dev/part-a-gate2-1215-UH5QH96p/batch-8fec4o0j/audit.json)에서 608ZZ 6개를 적재하고 가상 파지점을 이용해 고정 데크로 옮겼다. 피킹 최장 12.989초, 공급부터 가상 인계까지 123.802초였다. 중단과 동시 실행의 인과관계는 추가 대조가 필요하다.

포켓 상대 좌표 12회 중 반경 오차 최댓값은 0.533 mm였다. 여유 0.55 mm까지 0.017 mm만 남았다. 이때 광학 중심 추정 오차는 최대 0.967 mm여서 카메라만으로 0.55 mm 안착을 보증할 수 없다. [인계 뒤 60초](../../../logs/dev/part-a-gate2-1215-UH5QH96p/batch-8fec4o0j/hold.json) 동안 가상 데크 기준 트레이 중심 편차는 최대 0.004 mm였다. 0·5·15·30·60초의 여섯 포켓 내 부품 중심 편차는 반경 최대 0.078 mm, 높이 최대 0.010 mm였다. 출력 시험편, 실제 두봇과 주행하는 TB3는 이 시험에 포함되지 않았다.

## 2. 오판과 오동작 차단 기준

- **안착** · 고정 지그는 실제 트레이의 위치와 회전을 반영한다. 움직이는 지그는 포켓 링크에 대한 상대 위치를 한 번에 읽는다. Ø23 mm에서 608ZZ의 반경 여유는 0.55 mm, 607ZZ는 2.05 mm, 606ZZ는 3.0 mm다. 해제 직전에는 벽과 떨어져 있어야 하고 해제 후에는 접촉을 허용한다. 목표 중심 높이는 해제 전 1.5 mm 위, 후퇴 후 0 mm로 두고 모의 허용차 ±0.3 mm를 적용했다. [오류 주입](../../../logs/dev/part-a-gate2-1215-UH5QH96p/cross-checks.json)에서 608ZZ의 가로 1 mm와 높이 2.5 mm 이탈을 모두 거부했다.
- **배출판** · 실제로 남아 있는 부품의 위치로 빈 곳을 찾는다. 판 가장자리와 높이, 이전 부품의 이동을 확인한다. 판이 꽉 차면 `JIG_GRASP_FAIL`로 차단하고 자동 재개하지 않는다.
- **외경** · 17.9 mm와 20.4 mm 양 끝은 607ZZ에 속한다. 원본 해상도 개발 시험에서 경계까지의 거리가 원통 추정 0.10 mm, 타원 대체 추정 0.40 mm 이하면 피킹을 보류한다. 새 노출은 요청당 최대 한 번이다. 동일 위치와 규격, 표면, 초점과 측정 방식이 일치하고 외경 차이가 두 번의 허용폭 이내여야 한다. 여전히 불확실하면 좌표 0과 `VIS_GLARE_FAIL`을 돌려준다. 상세 이유는 개발 기록에서 구분한다.
- **검사 범위** · [경계 합성 시험](../../../logs/dev/part-a-gate2-1215-UH5QH96p/boundaries-after.json)은 자세와 표면 분류기를 대체해 외경 판단만 분리했다. 504장에서 오분류 53→0, 확정 235, 보류 269였다. 세 규격의 실측값으로 생성한 27장은 모두 확정했다. [정적 변형](../../../logs/dev/part-a-gate2-1215-UH5QH96p/crop-static.json) 132건과 [얇은 표식](../../../logs/dev/part-a-gate2-1215-UH5QH96p/crop-thin.json) 108건은 같은 원본에서 파생한 사례를 포함한다. 실물 D435i 검사 정확도 또는 독립 불량률로 해석할 수 없다.
- **트레이** · [출력 시험편과 간섭 분석](TEAM_TRAY.md)을 따른다. 팀 규격 손잡이 트레이의 안착면은 현재 지그보다 9.7 mm 높다. 실제 그리퍼 파지력, 출력 치수와 하중은 미검증이다.

기존 평가 세트 두 묶음의 각 60장에 대해 새 606ZZ 입력도 중복 검사에 포함했다. 세트 내부에서 동일 입력은 검출되지 않았다. 이전 재생 기록의 원본·입력 해시와는 각각 60장 모두 겹쳐 [첫 묶음](../../../logs/dev/part-a-gate2-1215-UH5QH96p/recheck-4L5scJfq.json)과 [두 번째 묶음](../../../logs/dev/part-a-gate2-1215-UH5QH96p/fresh-iy8iX29h.json)을 회귀 자료로만 사용한다. 과거 단위 시험이 만든 읽기 불가능한 예제 파일 38개는 비교에서 제외됐다. 새 독립 평가 세트는 별도로 필요하다.

## 3. 다음 통합 전 점검

1. 팀 제어기 담당자와 [지연 응답 16건](../../../logs/dev/part-a-gate2-1215-UH5QH96p/combined-stop.json)을 재현한다. 정지 뒤에는 이전 검사·피킹 응답이 추가 목표 전송, 완료 집계 또는 만재 전이를 유발하지 않아야 한다.
2. [물류와 작업 지시 오류 주입](../../../logs/dev/part-a-gate2-1215-UH5QH96p/cross-checks.json)에서 목적지 이동 실패가 최종 성공으로 기록되고 슬롯이 비워졌다. 작업 지시 변경 때 608ZZ와 607ZZ가 같은 슬롯에 쌓였다. [Modbus 대조](../../../logs/dev/part-a-gate2-1215-UH5QH96p/contracts.json)에서는 완료 신호가 남은 재연결 때 팀 클라이언트가 다음 공급을 시작했다. 담당자와 재시작 및 작업 지시 경계를 합의하고 다시 검증한다.
3. [복구 점검 도구](tools/check_recovery.py)는 새로 기동한 빈 모의 지그에서만 사용한다. 제어기의 최신 IDLE 상태, 두 슬롯, 비상정지 상태, 실제 관절 정지와 벨트 레지스터를 읽는다. 작업 도중 끊긴 배치에서는 부품의 실제 위치와 제어기 카운트를 먼저 대조한다. 도구는 정지를 해제하거나 팔을 움직이지 않는다.
4. 정지·이동 실패 검증이 통과한 다음 공용 월드에서 TB3 도킹, 두봇 상차, 운송과 빈 트레이 복귀를 검증한다. 개발용 광학 보류와 재촬영은 `sim/dev_test` 전용이다. 공식 프로필에서 사용할 기능과 동등성을 확인하고 팀 기준으로 `baseline_sim`을 새로 수집한다.

## 4. 재현

저장소 루트에서 [팀 제어기 연속 시험](UT01.md#팀-제어기-시험-재현-절차) 1단계로 환경을 불러오고 빌드한다. 아래 명령은 같은 터미널에서 실행한다. 고정 지그의 각 시험은 빈 월드에서 따로 시작한다. `check_recovery.py`에는 빈 셀에서 수행한 단일 복구 실행의 events 파일과 실행 ID가 필요하다.

```bash
pkg=bearing_ws/src/bearing_workcell
python -m pytest -q "$pkg/test/test_seating_limits.py" "$pkg/test/test_reject_plate.py" \
    "$pkg/test/test_route_retention.py" "$pkg/test/test_recovery.py" "$pkg/test/test_team_tray.py" \
    "$pkg/test/test_diameter_measurement.py" "$pkg/test/test_optical_recapture.py"
python "$pkg/tools/check_stop_race.py" "logs/dev/stop-$(date +%Y%m%dT%H%M%S)"
```

마지막 명령은 설치된 중앙 제어기에 지연 응답을 주입하는 모의 시험이다. 위 실패 조건이 남아 있으면 종료 코드 1을 반환한다. 고정 지그의 연속 배출판 시험은 `verify_pick_routes.py --motion rejects`로 실행한다. 이때 다른 제어기와 작업 클라이언트는 종료한 상태여야 한다.

## 5. 12월 15일 병합 제어기 재점검

`feat/a-init`의 `7032aae`에 들어온 `origin/main`은 `a6ce0d8`이다. [현재 재현 절차](UT01.md#팀-제어기-시험-재현-절차)는 고정 지그에 베어링 12개가 남는지 확인한다. 실물 Jetson은 검사와 피킹 경로 계산을 담당하고 노트북은 팀 제어기와 Gazebo를 실행한다. 카메라, 컨베이어, SO-101과 베어링은 모의 장치다. 거부품은 한 개씩 모의 배출판에서 제거한다.

### 연속 시험의 판정 기준

- 새 제어기는 첫 슬롯이 만재되면 자동 이송을 시작할 수 있다. 고정 지그 시험에서만 자식 프로세스의 물류 스레드를 시작 직후 대기시킨다. 자동 이송 대기를 확인하지 못하면 시작을 거부한다. 파트 B의 슬롯 관리, 검사와 동작 요청, 작업자 명령, 중앙 기록을 그대로 사용한다.
- `mixed.json`의 `controller_scope`는 `fixed_trays_cycle_only`다. 시작 1회, 재개 17회, 일시정지 18회와 각 주문의 처리 순서를 대조한다. `WAIT_AVAILABLE_SLOT`만으로는 만재를 확정할 수 없다. 마지막 정지 뒤 B가 제공한 두 슬롯이 모두 `FULL_WAIT`이고 각 6/6, OK 12개, NG 6개, 완료 이송 0회, 공용 통로 잠금 없음, 물류 상태 `WAIT_TRAY`를 확인한다. 적재한 12개의 실제 모의 위치도 대조한다.
- 진행 중 기록 149건에 오류가 없어야 한다. 종료 뒤에는 제어기의 `destroy_node`가 남기는 마지막 `BATCH_ABORT` 한 건만 별도로 검증한다. 같은 주문, `NODE_SHUTDOWN`, 빈 슬롯 참조, `WAIT_TRAY`, `COM_TIMEOUT`, 0 ms가 모두 일치해야 한다. 원본 150건은 그대로 보존한다. 실행 화면의 PASS 이후에도 [최종 대조](tools/audit_team_hil.py)에서 Jetson 영상과 서비스 응답, 18개 피킹 목표, 안착, 시간 기준을 확인해야 한다.
- [지속 흐림 시험](OPTICAL_LINE.md#재현-순서)은 검사 실패 직후부터 관찰을 시작한다. 관찰 종료 후에만 시험용 정지를 보낸다. 이때는 빈 물류 중단, 전역 비상정지, 노드 종료가 차례로 기록돼야 한다. [새 회차](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/batch-n677v5ur/audit.json)에서 608ZZ 재촬영 후 `focus_uncertain`으로 보류했고, 3.036초 동안 57회 관찰해 추가 공급과 피킹 요청이 없음을 확인했다. [원본 및 변형 화소 대조](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/batch-n677v5ur/optical.json)도 통과했다.

### 복구 도구 사용 범위

제어기가 실행 중이고 작업을 시작하지 않은 전용 `sim/dev_test` 회차에서만 사용한다. 빈 셀의 비상정지, 해제, 복구 확인 후에 새 빈 월드를 띄운다. 이전 피킹 서버는 종료한다. 중앙 제어기를 종료하면 종료 이벤트가 붙어 이 점검을 통과할 수 없다. [재현](#4-재현)에서 준비한 터미널을 사용한다. 제어기와 지그가 모두 노트북 로컬 ROS 망이면 아래 명령에서 `--usb-master`를 뺀다. 제어기가 USB 시험망에 있으면 노트북 USB 주소와 Jetson 주소로만 검색한다. `events`와 `run_id`에는 해당 회차 제어기의 중앙 로그 경로와 실행 ID를 넣는다.

```bash
python bearing_ws/src/bearing_workcell/tools/check_recovery.py "$events" --run-id "$run_id" --usb-master
```

실시간 점검은 `BATCH_ABORT → GLOBAL_ESTOP → ESTOP_CLEARED → RECOVERY_START → RECOVERY_DONE`의 순서와 정지 사유를 확인한다. 앞선 이송이나 피킹, 시간 역전, 중복·누락, 종료 이벤트가 있으면 거부한다. 이후 두 번의 새 상태 보고, 정지 해제 신호, 빈 모델 목록과 슬롯, 정지한 팔, 컨베이어 레지스터와 검사 중 로그 불변을 확인한다. 이 도구는 명령을 보내지 않는다. 작업 중단 뒤에는 현물과 제어기 기록을 대조하기 전 재개할 수 없다.

### 팀 제어기에서 다시 볼 항목

| 조건 | 병합본 관찰 결과 | 팀원과 확인할 통과 기준 |
|---|---|---|
| [검사·피킹 응답 지연 중 비상정지](tools/check_stop_race.py) | 16건 모두 정지 이후 완료 처리, 추가 피킹 목표 8건, 만재 전이 4건 | [주기 처리](../bearing_logistics/bearing_logistics_py/cycle_fsm.py)에서 정지 이전 응답을 폐기한다. 정지 해제 후에도 이전 주기의 목표 발행과 집계는 0이어야 한다. |
| [만재 후 PAUSE ALL](tools/check_batch_recovery.py) | 승인 후 첫 물류 실행에서 슬롯을 선점하고 모의 도킹을 요청했다. 5개 적재나 비상정지 대조군에서는 요청이 없었다. | [물류 루프](../bearing_logistics/scripts/orchestrator_node.py)에서 CYCLE만 정지할 때와 ALL을 정지할 때의 범위를 구분한다. 전체 일시정지 후에는 새 이송을 시작하지 않는다. |
| 복귀 도킹 또는 빈 트레이 내려놓기 실패 뒤 비상정지 | 두 경우 모두 완료 기록이 0건인데 상태의 `batches_done`은 1이었다. 슬롯은 각각 `ON_AMR`, `RETURNING_LOCKED`로 남았다. | [복귀 처리](../bearing_logistics/bearing_logistics_py/batch_fsm.py)에서 정상 복귀와 기록이 끝난 경우에만 성공을 반환한다. 중단 시 완료 수는 증가하지 않아야 한다. |

마지막 두 항목은 설치한 제어기와 모의 게이트웨이로 확인했다. 팀원이 같은 시험을 할 수 있도록 [오프라인 점검 도구](tools/check_batch_recovery.py)를 추가했다. 상태 메시지는 발행 직전 값이다. 실제 도킹이나 로봇 동작은 시험하지 않았다. 이 항목들과 팀의 통합 점검을 통과하기 전까지 두봇·TB3 전체 공정과 `baseline_sim`은 보류한다.

### 12월 16일 최종 재시험

[원본과 주입 결과 대조](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/batch-tnpntjju/optical.json)에서 요청 19건, 촬영 23장, 재촬영 4건을 확인했다. 첫 장에만 흐림 3회와 반사 1회를 적용했고 네 건 모두 새 촬영으로 판정을 마쳤다. [제어기와 영상·동작 대조](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/batch-tnpntjju/audit.json)에서는 12개 적재와 6개 배출이 일치했다. [세 회차와 별도 오류 주입 요약](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/combined-evidence.json)에서 정상 흐름의 성공과 중단 시의 실패를 함께 볼 수 있다. [전체 패키지 시험](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/results.log)은 별도 오류 주입 결과를 포함하지 않는다.

## 6. PR 검토 후 팀 제어기와 다시 확인하는 방법

### 장비 없이 정지와 복귀 재현

[팀 제어기 시험 준비](UT01.md#팀-제어기-시험-재현-절차) 1단계로 같은 소스의 네 패키지를 빌드하고 환경을 불러온다. 저장소 루트에서 두 시험을 각각 실행한다. ROS 노드, 실제 Jetson, Gazebo, 모터를 기동하지 않는다. 첫 명령이 실패하더라도 두 번째 시험은 독립적으로 실행할 수 있다.

```bash
pkg=bearing_ws/src/bearing_workcell
mkdir -p logs/dev
trial=$(mktemp -d logs/dev/controller-check-XXXXXXXX)
python "$pkg/tools/check_stop_race.py" "$trial/stop"
```

```bash
python "$pkg/tools/check_batch_recovery.py" "$trial/batch"
```

- `stop/checks.json`에는 검사·피킹, 양품·분리, 첫 포켓·마지막 포켓, 정지 유지·해제의 조합 16건을 기록한다.
- `batch/checks.json`에는 5개와 6개 적재 후 일시정지, 6개 적재 후 비상정지, 이송 전 도킹 실패, 복귀 도킹 실패, 빈 트레이 내려놓기 실패, 정상 복귀 7건을 기록한다. 각 조건에서 설치된 물류 반복문을 한 번만 실행한다.
- 각 도구는 한 건이라도 판정에 실패하면 종료 코드 1을 반환한다. 파일이 생성되지 않거나 건수가 다르면 실행 오류부터 확인한다. `main`의 `a6ce0d8`에서 첫 시험은 16건 모두 실패했고, 두 번째는 `PAUSE_6`, `HANDOVER_RETURN`, `RETURN_TO_SLOT`이 실패했다. 위 표의 통과 기준을 만족하는지 제어기 수정 뒤 같은 명령으로 확인한다.

### 새 연속 시험의 확인 항목

- 시험 프로그램은 작업 지시와 시작·재개 등 일반 요청을 보내기 직전에 제어기, 검사, 피킹 제공자를 다시 확인한다. 중복·누락이 보이면 시험을 중단한다. 비상정지 요청에는 이 검사를 적용하지 않는다. 실행 중 두 번째 제어기를 띄우지 않는다.
- 고정 트레이에 적재한 부품은 다음 부품을 처리한 뒤와 분리품을 제거한 뒤에도 다시 확인한다. 모의 고정판 위치와 회전이 바뀌면 중단한다. 포켓 지름 23 mm에서 수평 허용 반경은 608ZZ 0.55 mm, 607ZZ 2.05 mm, 606ZZ 3.00 mm다. 높이 편차는 ±0.30 mm 이내여야 한다. 기존 3차원 거리 상한 3 mm도 유지한다. 분리판에는 포켓 규칙을 적용하지 않는다.
- 팀 제어기 회차를 종료하고 `audit_team_hil.py`의 결과에서 `controller_scope=fixed_trays_cycle_only`, `shutdown_observed=true`, `retention_evidence=fixed_pocket_xyz`를 모두 확인한다. 새 회차의 부품별 변위는 `mixed.json`의 `cycles[].seated_delta_mm`, `final_seated_delta_mm`과 배출 직후의 `fixture_unload` 기록에 남는다. `legacy_norm_only`인 과거 자료에는 거리만 있어 방향별 오차를 확정할 수 없다.
