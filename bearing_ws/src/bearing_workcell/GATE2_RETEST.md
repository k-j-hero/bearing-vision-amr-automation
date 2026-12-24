# 파트 A 안착·배출·검사와 팀 제어기 재시험

2026-12-17 · 임나경 · `feat/a-init` · `sim/dev_test` · 일부 오류 주입은 `mock/dev_test`

**고정 지그의 종료 상태는 두 슬롯이 모두 찬 `WAIT_AVAILABLE_SLOT`이다.** 자동 물류의 판정 기준은 [중앙 제어기 연동](#중앙-제어기-연동)을 따른다. [Gate 2](../../../docs/05_Gate별_통합체크리스트.md)의 실제 물류 연결과 복구가 남아 있다. 공식 실험 데이터는 생성하지 않았다. 아래 `logs/dev` 링크는 시험한 노트북의 로컬 근거다.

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

### 12월 16일 기준 제어기 관찰 결과

| 조건 | 병합본 관찰 결과 | 팀원과 확인할 통과 기준 |
|---|---|---|
| [검사·피킹 응답 지연 중 비상정지](tools/check_stop_race.py) | 16건 모두 정지 이후 완료 처리, 추가 피킹 목표 8건, 만재 전이 4건 | [주기 처리](../bearing_logistics/bearing_logistics_py/cycle_fsm.py)에서 정지 이전 응답을 폐기한다. 정지 해제 후에도 이전 주기의 목표 발행과 집계는 0이어야 한다. |
| [만재 후 PAUSE ALL](tools/check_batch_recovery.py) | 승인 후 첫 물류 실행에서 슬롯을 선점하고 모의 도킹을 요청했다. 5개 적재나 비상정지 대조군에서는 요청이 없었다. | [물류 루프](../bearing_logistics/scripts/orchestrator_node.py)에서 CYCLE만 정지할 때와 ALL을 정지할 때의 범위를 구분한다. 전체 일시정지 후에는 새 이송을 시작하지 않는다. |
| 복귀 도킹 또는 빈 트레이 내려놓기 실패 뒤 비상정지 | 두 경우 모두 완료 기록이 0건인데 상태의 `batches_done`은 1이었다. 슬롯은 각각 `ON_AMR`, `RETURNING_LOCKED`로 남았다. | [복귀 처리](../bearing_logistics/bearing_logistics_py/batch_fsm.py)에서 정상 복귀와 기록이 끝난 경우에만 성공을 반환한다. 중단 시 완료 수는 증가하지 않아야 한다. |

마지막 두 항목은 설치한 제어기와 모의 게이트웨이로 확인했다. 팀원이 같은 시험을 할 수 있도록 [오프라인 점검 도구](tools/check_batch_recovery.py)를 추가했다. 상태 메시지는 발행 직전 값이다. 실제 도킹이나 로봇 동작은 시험하지 않았다. 이 항목들과 팀의 통합 점검을 통과하기 전까지 두봇·TB3 전체 공정과 `baseline_sim`은 보류한다.

### 12월 16일 최종 재시험

[원본과 주입 결과 대조](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/batch-tnpntjju/optical.json)에서 요청 19건, 촬영 23장, 재촬영 4건을 확인했다. 첫 장에만 흐림 3회와 반사 1회를 적용했고 네 건 모두 새 촬영으로 판정을 마쳤다. [제어기와 영상·동작 대조](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/batch-tnpntjju/audit.json)에서는 12개 적재와 6개 배출이 일치했다. [세 회차와 별도 오류 주입 요약](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/combined-evidence.json)에서 정상 흐름의 성공과 중단 시의 실패를 함께 볼 수 있다. [전체 패키지 시험](../../../logs/dev/part-a-ctrl-replay-5aqFMRjA/results.log)은 별도 오류 주입 결과를 포함하지 않는다.

## 6. PR 검토 후 팀 제어기와 다시 확인하는 방법

### 12월 17일 PR #5 반영

- `3e9f679`에서 아래 두 도구의 기존 16조건과 7조건이 모두 통과했다. B는 `PAUSE ALL`로 새 공급과 새 물류를, `PAUSE CYCLE`과 `PAUSE BATCH`로 각각 해당 작업의 시작을 막는다. 이미 진행 중인 동작의 긴급 중단은 `ESTOP`으로 구분한다.
- [파트 A 고정 지그](UT01.md#팀-제어기-시험-재현-절차)는 `START ALL` 1회, `PAUSE CYCLE` 18회, `RESUME CYCLE` 17회를 확인한다. 새 `mixed.json`의 `resume_target`은 `CYCLE`이다. 이전 형식의 기록은 모든 재개 명령이 `ALL`일 때만 오프라인에서 대조한다. 별도 모의 이송은 각 트레이를 시작하기 전에 B의 물류 일시정지 여부를 확인한다.
- **남은 확인 범위** · 아래 16조건은 정지 유지와 해제까지만 다룬다. 응답이 오기 전에 복구까지 승인하거나 피킹이 공용 통로를 기다리는 조건은 별도 시험이다. 복귀 실패가 확정된 뒤 중단하는 조건과 복귀 요청의 성공 응답이 정지 후 도착하는 조건도 구분한다.
- **주문 기록** · 고정 지그의 별도 모의 이송은 만재 이벤트의 주문 번호를 사용한다. B의 자동 이송 검증에서는 적재 도중 규격 변경 시 같은 트레이로 다른 규격을 지시하는지, 만재 직후와 상차 후 주문 변경 시 첫 트레이의 `BATCH` 행이 원래 `run_id`와 규격을 유지하는지 직접 대조한다.

### 장비 없이 정지와 복귀 재현

[팀 제어기 시험 준비](UT01.md#팀-제어기-시험-재현-절차) 1단계로 같은 소스의 다섯 패키지를 빌드하고 환경을 불러온다. 저장소 루트에서 두 시험을 각각 실행한다. ROS 노드, 실제 Jetson, Gazebo, 모터를 기동하지 않는다. 첫 명령이 실패하더라도 두 번째 시험은 독립적으로 실행할 수 있다.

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

## 중앙 제어기 연동

파트 B의 별도 라즈베리파이가 작업 지시, 슬롯과 포켓, 적재 수, 통로, 이송, 정지와 복구, 중앙 기록을 관리한다. 파트 A의 컨베이어는 공급 명령을 받고, Jetson은 검사 결과와 피킹 실행 결과를 돌려준다. 파트 A가 다음 포켓을 계산하거나 다른 슬롯으로 대체하지 않는다.

- **자동 이송 시험**에서는 포켓·슬롯 선택과 물류 실행을 B에 맡긴다. 각 피킹 요청 수신 직후 `PAUSE CYCLE`로 다음 공급을 막고 현재 동작을 확인한다. 같은 주문 안에서는 확인 후 `RESUME CYCLE`로 재개한다. 다음 주문은 이전 트레이가 돌아온 뒤 요청한다. 두 주문 모두 같은 슬롯을 재사용할 수 있어 이 시험으로 두 슬롯 교대를 입증할 수 없다. 이미 시작한 작업이 끝나고 B의 `IDLE`, `WAIT_TRAY`, 양쪽 `READY_EMPTY`, 통로 해제와 완료 수를 확인한다. [검증 함수](tools/audit_auto_orders.py)의 `require_order_boundary(master, folder)`는 노트북에서 구동한 B 제어기와 해당 회차의 중앙 로그를 읽는다. 조건이 맞지 않으면 다음 시험 주문을 보내지 않는다. 부분 적재 상태에서 바꾸려면 기존 주문을 마치거나 담당자가 잔여 부품과 B 상태를 대조해야 한다. 이 함수는 MES의 주문 접수 정책을 변경하지 않는다.
- **고정 지그 시험**에서만 B의 자동 물류가 격리됐음을 확인한 뒤 한쪽이 만재이고 반대쪽이 비어 있을 때 두 번째 주문을 보낸다. 별도 모의 이송 결과를 자동 이송의 주문 귀속 근거로 사용하지 않는다.
- **검사 도중 정지**를 관찰하면 [Jetson 모의 서비스](bearing_workcell/jetson.py)는 기존 검사 결과를 무효화한다. 정지 해제 뒤에도 그 요청은 `UNKNOWN`, `NONE`, 좌표 0, `COM_TIMEOUT`으로 응답한다. 영상 진단의 `error`로 원인을 구분한다. 이미 보낸 응답은 회수할 수 없다. 모의 팔의 중단 상태는 해제 명령만으로 초기화되지 않는다.
- **다른 규격이 남은 경우** [Gazebo 피킹](bearing_workcell/route_action.py)은 지시받은 트레이의 현재 모델과 자세를 확인해 동작 전에 중단한다. 계약에 따라 `JIG_GRASP_FAIL`을 반환하며 세부 사유는 모의 팔 진단에 남는다. 같은 규격의 다른 주문은 피킹 요청에서 구별할 수 없다. 실제 장비에는 Gazebo 모델 조회가 없으므로 별도 실물 확인이 필요하다.

자동 이송이 끝난 `sim/dev_test` 회차에서 B의 원본 두 파일을 함께 읽는다. 아래 명령에서 `central_dir`은 해당 회차의 `events.jsonl`과 `runs.csv`가 들어 있는 폴더다.

```bash
python bearing_ws/src/bearing_workcell/tools/audit_auto_orders.py "$central_dir"
```

주문별 첫 적재 지시부터 만재, 반환 완료, 배치 행까지 대조한다. 주문이 섞였거나 정지·오류·미완료 기록이 있으면 종료 코드 1로 검토를 요청한다. 이 결과만으로 복구를 승인하지 않는다. 정상 종료 시 마지막에 기록되는 빈 물류의 `NODE_SHUTDOWN`은 따로 구분한다.

### Jetson 없이 자동 이송 주문 두 건 재현하기

[팀 제어기 시험 준비](UT01.md#팀-제어기-시험-재현-절차) 1단계로 다섯 패키지를 빌드한다. 두 터미널에서 같은 저장소 루트와 설치 환경을 사용한다. 각 터미널에서 아래 환경을 적용한다. 다른 시뮬레이터나 제어기는 함께 실행하지 않는다. 모의 표식용 가중치와 같은 폴더의 `SHA256SUMS`가 필요하다.

```bash
source bearing_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
pkg=bearing_ws/src/bearing_workcell
```

첫 터미널에서 새 빈 월드를 열고 벨트 준비를 기다린다.

```bash
ros2 launch bearing_workcell bench.launch.py mode:=sim gui:=false hil:=true \
  native_inspection:=true tray:=reference route_fixture:=true route_feed:=true belt_camera:=true
```

혼합 공급(`route_feed:=true`)은 기본값 `spawn_seed:=auto`로 월드를 시작할 때마다 시드 하나를 뽑는다. 베어링마다 X와 Y를 각각 독립 균등분포로 뽑는다. 한 회차의 구역별 개수는 다를 수 있다. 같은 순번을 재시도하면 위치가 유지된다.

시작 로그의 `spawn_seed` 또는 시험 폴더 `local.json`의 같은 키를 확인한다. 첫 터미널에서 새 월드를 띄울 때 `spawn_seed:=1218`처럼 기록된 숫자를 넘기면 같은 순번의 투입 좌표가 재현된다. 이후 물리 동작과 카메라 관측에는 차이가 생길 수 있다. 기준점 고정 시험은 `spawn_seed:=-1`을 사용한다. 혼합 공급을 끄면 기존 고정 위치를 유지한다.

- [모의 작업대](config/bench.yaml)의 `spawn_half_range_m`은 벨트를 가로로 보았을 때 폭 방향 X ±15 mm, 진행 방향 Y ±8 mm다. 수작업 투입을 가정한 값이다. 개방 상태의 게이트는 기존 회전축에서 배출부 쪽으로 돌리고 중심을 벨트 위 12 mm에 둔다. 실물에서는 개방 가능 여부와 고정벽 간격을 확인해야 한다.
- 벨트 이동량은 유지한다. 투입 편차 `dx_mm`, `dy_mm`와 정지점의 중심선 기준 위치 편차 `nominal_delta_mm`, 예상 정지점 대비 이송 오차 `transport_error_mm`를 구분한다. 이송 오차와 검출 좌표 대비 실제 물체 중심 오차는 각각 기존 3 mm 한계를 적용한다. 투입 예정 좌표를 영상 분류기나 피킹 목표에 주입하지 않는다.
- 이 자동 시험의 기본 검사 입력은 컨베이어 옆 모의 D435i다. 작업대 기준 (330, −160, 350) mm에서 정지점을 향한다. `gui:=true`로 배치를 볼 수 있다. `/camera/color/image_raw`는 작업 환경을 확인하는 탑뷰다. 기존 TF 이름과 공용 좌표는 그대로 둔다.

#### D435i 검사에서 SO-101까지

1. `/belt_inspection/belt_color/image_raw/compressed`의 1920×1080 무손실 PNG와 같은 시각의 `camera_info`만 사용한다. 두 토픽의 유일한 발행자가 `/belt_inspection/belt_rgb`인지 확인한다. 영상이 끊기거나 프레임이 맞지 않으면 파지 좌표를 주지 않는다. 탑뷰로 자동 전환하지 않는다.
2. 매 검사마다 같은 영상의 ArUco 네 변으로 자세를 추정한다. 모의 마커 두께에 따른 옆면 시차를 보정한다. 원본 윤곽에서 외경을 재고 규격별 두께의 중간 평면에 중심 광선을 투영해 작업대 기준 X·Y를 구한다. Z는 벨트 높이와 규격별 두께의 합이다. 깊이 센서는 사용하지 않는다.
3. 상면을 44mm 정사각형에 펴고 내경 안쪽과 외경 바깥을 배경으로 가린다. 기존 모의 표식용 YOLO와 OpenCV 검사로 표면을 판정한다. 원본, 보정 영상과 영상별 판정은 `logs/dev/inspect-*`에 남긴다.
4. `/cell/inspect` 결과를 받은 팀 제어기가 주문 규격과 목적지를 결정한다. 시험기는 검사 기록과 `/cell/pick_place` 목표의 X·Y·Z가 같은지 확인한다. Gazebo 모델 위치는 시험 검증과 가상 결합에만 사용한다.

이 경로는 파트 A의 `sim/dev_test` 노트북 전용이다. 과거 탑뷰 방식은 `--inspection-camera overhead`로 명시한 경우에만 사용한다. 실물·Jetson 경로와 공동 카메라 명세를 변경하지 않는다.

두 번째 터미널에서는 노트북 GPU에서 동작하는 프로젝트의 PyTorch·Ultralytics 환경으로 [자동 시험](tools/verify_auto_line.py)을 실행한다. 이 시험은 매 동작마다 다음 공급을 잠시 보류하고 실제 지시와 안착을 대조하므로 연속 생산 속도의 기준으로 쓰지 않는다.

```bash
python -u "$pkg/tools/verify_auto_line.py" --inspection-camera d435i --weights logs/dev/models/sim-mark-v1.pt
```

노트북 단독 시험기는 실행 중인 모의 컨베이어에서 시드를 읽어 검사 범위를 맞춘다. Jetson 연동 시험에서는 아래 절차대로 별도 검사 프로세스에 `BEARING_SIM_RANDOM_ENTRY=1`을 적용한다.

시작할 때 출력한 `Automatic simulation` 뒤의 폴더를 `trial`에 지정한다. 종료 후에는 원본을 수정하지 않고 재검증할 수 있다.

```bash
python "$pkg/tools/audit_auto_orders.py" "$trial/central" --trial "$trial/local.json"
```

- 빈 벨트 1회 뒤 두 주문에서 각각 9개를 검사한다. 주문마다 6개 적재, 표식 2개와 규격 불일치 1개 분리, 모의 반환 1회가 필요하다. 두 번째 주문은 이전 주문의 반환과 상태·기록 대조가 끝나야 요청한다. [주문 요청](tools/auto_test_operator.py)은 이 로컬 시험에서만 사용한다. 다른 클라이언트가 보낸 주문은 차단하지 않는다.
- `--trial`은 같은 회차의 원본 영상 폴더도 사용한다. PNG 해시와 저장한 최종 검사 결과를 확인하고, 좌표와 난반사 비율은 서비스의 `float32` 변환 후 대조한다. 동작 ID, 포켓과 분리 위치, 응답 시간, 안착 오차, B 집계를 확인한다. 다른 규격의 양품은 검사 `OK`와 분리 `NG`가 함께 정상일 수 있다.
- 정지를 관찰한 검사는 응답 확정 전까지 폐기한다. 저장과 디버그 표시는 확정된 결과를 기다린다. `discarded=true`면 원본과 원인은 보존하고 이전 좌표와 양품 표시를 숨긴다. B의 완료 기록과 현장 상태가 다르면 자동 재개하지 말고 담당자가 이전 요청, 실제 부품과 트레이 위치, 양쪽 슬롯, 완료 수를 대조한다.
- 두봇과 정밀 도킹은 모의 노드이고 주행은 성공 응답을 모사한다. Jetson을 연결하면 새 버전으로 다시 빌드하고 [고정 트레이 시험](UT01.md#팀-제어기-시험-재현-절차)에서 USB 영상 송수신, 추론 지연, 정지 중 응답·진단 일치부터 확인한다. 이 로컬 자동 시험을 실물에 연결하지 않는다.

### 실물 Jetson에서 모의 D435i 영상 검사하기

실물 장치는 Jetson Orin Nano 한 대다. 노트북에서 Gazebo와 팀 제어기를 실행한다. SO-101의 파지는 가상 결합과 분리로 처리한다. 두봇과 TB3는 모의 노드로 인계·도킹을 처리하고 주행은 성공 응답을 보낸다. 실제 구동기와 다른 제어기는 연결하지 않는다. 이 절차는 `sim/dev_test` 전용이다.

1. [USB 세션](HIL_RETEST.md#같은-시험을-실행하는-순서)에서 `session_dir/master`를 열고 양쪽의 공용 설정과 인터페이스, `logs/dev/models/sim-mark-v1.pt`와 `SHA256SUMS`를 대조한다. 기존 Jetson 작업 공간을 보존하려면 `~/part-a-20261212` 아래 새 `logs/dev/<회차>/bearing_ws/src/`에 노트북과 같은 `bearing_workcell`과 `bearing_workcell_interfaces` 두 디렉터리를 준비한다. 공용 `bearing_interfaces`는 기존 설치본에서 읽는다. 두 장치에서 `overlay`는 `logs/dev/<회차>` 형태의 같은 상대 경로로 지정한다. 회차 이름에는 영문, 숫자, 밑줄, 하이픈만 쓴다. Jetson에서 해당 회차를 빌드한다.

   ```bash
   cd ~/part-a-20261212
   source /opt/ros/humble/setup.bash
   source bearing_ws/install/local_setup.bash
   (cd "${overlay:?}/bearing_ws" && colcon build --symlink-install --packages-select bearing_workcell_interfaces bearing_workcell --cmake-args -DBUILD_TESTING=OFF)
   ```

2. 노트북에서는 각 터미널에서 위의 로컬 환경을 설정한다. Gazebo를 새로 열고 제어기가 활성화될 때까지 기다린다. 시드를 1219로 바꾸면 다른 위치를 재현한다.

   ```bash
   ros2 launch bearing_workcell bench.launch.py mode:=sim gui:=false hil:=true \
     native_inspection:=true tray:=reference route_fixture:=true route_feed:=true \
     belt_camera:=true spawn_seed:=auto
   ```

3. Jetson에서 전용 터미널에 검사 서비스를 띄운다. 이번 시험은 기존 모의 정사 보정 영상 한 장을 `--warmup-roi`, 해당 파일의 SHA-256을 `--warmup-sha256`으로 추가해 예열했다. 예열을 생략하면 첫 검사 지연이 달라질 수 있다.

   ```bash
   cd ~/part-a-20261212
   source jetson.bash
   source "${overlay:?}/bearing_ws/install/local_setup.bash"
   ros2 interface show bearing_workcell_interfaces/srv/VerifyPlace
   BEARING_SIM_RANDOM_ENTRY=1 python -u -m bearing_workcell.jetson --belt --serve-sim --record
   ```

4. 보드에 `/cell/inspect ready`가 표시되면 노트북 두 번째 터미널에서 `python -u -m bearing_workcell.hil --belt`를 실행한다. `1920x1080 png + CameraInfo`를 확인한다. 노트북의 세 번째 터미널에서 `remote_evidence`에 Jetson의 이번 `Evidence` 경로를 지정한다. `session_dir`는 로그인한 노트북 터미널의 경로다.

   ```bash
   BEARING_SIM_RANDOM_ENTRY=1 python -u "$pkg/tools/verify_auto_jetson.py" \
     --control-socket "${session_dir:?}/master" --overlay "${overlay:?}" --evidence "${remote_evidence:?}"
   ```

5. 노트북의 `Automatic simulation` 경로를 `trial`에 넣고 위의 `audit_auto_orders.py` 명령으로 대조한다. 시험기는 Jetson 검사 기록을 새 폴더에 복사하고 원본 해시와 검사 응답, 피킹 목표, 단계 완료, 안착과 중앙 집계를 확인한다. 새 회차마다 빈 월드와 새 보드 기록이 필요하다. 종료 시 영상 송신기, Gazebo, 보드 검사를 차례로 종료한 뒤 시험 소켓을 닫는다. 회귀 시험은 별도로 실행한다. 같은 ROS 도메인에서 동시 실행하면 CycloneDDS 참가자 번호가 부족할 수 있다.

영상은 연속 전송하고 추론은 검사 요청 시 새 프레임에서 수행한다. 빈 벨트 한 번과 베어링 18개가 기준이다. 보드에서 `/cell/inspect`와 `/cell/pick_place`, 역기구학을 수행하고 노트북이 경로와 Gazebo 상태를 대조한다. 검사 시간은 서비스 내부의 `step_ms`다. 전체 USB 왕복 시간과 구별한다. 이 시험의 좌표는 모의 RGB와 규격별 두께로 산출한다. 실제 깊이 측정, 금속 결함 검출률, 실물 로봇의 안착 정밀도는 별도 시험이 필요하다.

### TB3 도킹과 자동 주문 기록 재점검

[팀 도킹 데모](../bearing_logistics/launch/gazebo_dock_demo.launch.py)를 별도로 재현하려면 작업 셀 시뮬레이터를 닫고 로컬 전용 터미널 두 개를 사용한다. 두 터미널에서 위 팀 환경과 Waffle Pi가 설치된 워크스페이스를 불러온다. 아래 `TB3_WS`는 해당 워크스페이스의 루트다. 별도 장치의 모터에 연결하지 않는다.

```bash
source "$TB3_WS/install/local_setup.bash"
export TURTLEBOT3_MODEL=waffle_pi ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><General><MaxMessageSize>4096 B</MaxMessageSize><FragmentSize>1200 B</FragmentSize></General></Domain></CycloneDDS>'
```

첫 터미널에서 팀 데모를 실행한다. 이 설정은 두 도킹 터미널에만 적용한다. 작업 셀과 USB 영상 중계 환경은 그대로 둔다.

```bash
ros2 launch bearing_logistics gazebo_dock_demo.launch.py gui:=false
```

두 번째 터미널에서 `/amr/marker_pose`가 갱신되는지 확인한 뒤 도킹을 요청한다. 복귀 명령은 월드를 새로 열고 `HANDOVER_LOAD`를 `HANDOVER_RETURN`으로 변경해 같은 초기 자세에서 시험한다.

```bash
timeout 5s ros2 topic echo /amr/marker_pose --once &&
  timeout -s INT 44s ros2 action send_goal /amr/precision_dock \
    bearing_logistics/action/PrecisionDock '{station_id: HANDOVER_LOAD}' --feedback
```

- CLI 종료 코드만으로 판단하지 않는다. 최종 액션 상태, `success`, `fail_code`, 도킹 위치·각도와 경과 시간을 [팀 설정](../bearing_interfaces/config/config.yaml)에 대조한다. 같은 위치에서 연달아 요청하면 두 번째 요청은 이미 정렬된 자세에서 시작한다.
- 12월 18일 기본 설정에서 영상 관찰자는 마커를 검출했지만 팀 검출기의 위치 발행이 없었고 도킹 시간이 초과됐다. 위 임시 설정으로 3초 동안 위치 메시지 88개를 확인했다. 새 월드 3회 중 2회는 7.25mm와 6.09mm로 통과했고 1회는 15.20mm로 실패했다. 마지막 정렬 구간에서 관측값 갱신이 멈췄다. 영상 콜백 수와 마커 시각을 함께 확인한다. 패킷 손실의 단일 원인과 상시 설정은 미확정이다.
- 자동 주문의 `--trial` 검증은 18개 입력, 각 피킹의 일시정지와 재개 범위, 안착 좌표, 두 차례의 목적지 순서, 상차·반환 도킹 허용치, 마지막 유휴 종료를 대조한다. B의 상차 도킹 오차는 `DOCKED_FOR_LOAD`에, 복귀 도킹 오차는 `BATCH` 행에 있다. 정상 종료에서 발생하는 마지막 유휴 `BATCH_ABORT`의 사유는 `NODE_SHUTDOWN`이다.

### 실패한 반환 기록 읽기

완료되지 않은 기록도 `audit_auto_orders.py "$central_dir"`로 확인한다. 검증기는 실패한 회차를 승인하지 않으며 중앙 이벤트에서 먼저 기록한 주문·이벤트·실패 코드를 표시한다. 12월 18일 연동 첫 회차는 두 번째 트레이의 `FAULT_RETURN_DOCK_ERROR`에서 `DOCK_TOL_EXCEED`가 먼저 기록됐다. 이후 시험을 중단하면서 생긴 `BATCH_ABORT`, `GLOBAL_ESTOP`의 `COM_TIMEOUT`과 구별해야 한다. 완료된 `BATCH`는 한 건이었다.

- 파트 B의 [도킹 제어기](../bearing_logistics/bearing_logistics_py/precision_dock_core.py)는 정렬을 마치고 안정화 확인으로 들어간다. 이 단계에서 평활한 위치·각도 중 하나가 허용치를 넘으면 바로 실패를 반환한다. 첫 회차의 마지막 위치는 6.96mm, 각도는 3.21°였다. 허용치는 10mm, 3°다.
- 재시험에서는 별도 관찰자가 `/odom`, `/amr/marker_pose`, `/cmd_vel`을 함께 기록했다. 첫 복귀 도킹의 마지막 이동 명령 뒤 0.15~0.95초에 주행거리계 각도 변화폭은 0.012°, 마커 각도 변화폭은 6.73°였다. 같은 구간에 0이 아닌 속도 명령은 없었다. 변화폭은 최대·최소 차이며 최종 각도 오차와 다르다.
- [마커 검출기](../bearing_logistics/scripts/aruco_dock_detector_node.py)의 영상 시각과 [각도 추정](../bearing_logistics/bearing_logistics_py/aruco_pose_core.py), 정지 직전 속도와 안정화 구간의 원본·평활 각도를 대조한다. 첫 실패의 직접 원인은 미확정이다. 재정렬 여부는 B 담당자와 함께 검토할 항목이다. A는 좌표나 허용값을 보정해 성공으로 바꾸지 않는다.
- 재시험의 도킹 연결은 실험용 중계로 팀의 두 Gazebo 월드를 분리했다. 위 노트북 자동 시험 명령은 모의 이송을 재현하며, 바로 위 도킹 명령은 Waffle Pi의 독립 동작을 재현한다. 이 두 명령만으로 Jetson과 두 월드의 동시 실행이 재현되지는 않는다.
- 같은 초기 자세와 허용치로 다시 실행했을 때 도킹 네 건은 모두 성공했다. 두 번째 상차에서 정렬을 한 번 재시도했다. 실물 Jetson을 포함한 두 회차 중 한 회차만 끝까지 성공했다.
- 도킹 데모 종료 신호 뒤 [정밀 도킹](../bearing_logistics/scripts/precision_dock_node.py)과 [속도 중재](../bearing_logistics/scripts/twist_mux_node.py)에서 종료된 ROS 컨텍스트에 정지 속도를 발행하려 했다. [마커 검출기](../bearing_logistics/scripts/aruco_dock_detector_node.py)에서는 중복 종료가 기록됐다. 세 노드는 종료 코드 1이었다. 정지 명령을 발행하는 시점과 컨텍스트 종료 순서, 중복 종료 방지를 B 담당자에게 검토 요청한다.
