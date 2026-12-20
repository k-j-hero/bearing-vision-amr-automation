# Jetson 첫 검사와 ROS 연속 공정

2026-12-14 · 임나경 · `feat/a-init` · 기준 `36b85f3` · `sim/dev_test`

[부품별 사진과 시간 비교](../../../logs/dev/service14-rw7bALOf/report.html) · [첫 요청 8회](../../../logs/dev/service14-rw7bALOf/startup.json) · [ROS 왕복 60건](../../../logs/dev/service14-rw7bALOf/rpc1/audit-2.json) · [공정 분석](../../../logs/dev/service14-rw7bALOf/line.json)

노트북에서 Gazebo Classic 11과 팀의 중앙 제어기를 실행했다. 실물 Jetson Orin Nano가 모의 D435i 영상의 판정, 피킹 액션과 역기구학 계산을 담당했다. 검증용 원본·모델·모든 `logs/dev` 링크는 시험 장비에 있다. 팀 규격 F-A09의 목표는 검사 서비스 내부 `step_ms < 500`이다. ROS 통신 제한은 별도 3,000 ms다.

## 1. 준비 시간과 첫 검사 분리

지난 [30분 시험](JETSON_RAW_SOAK.md)의 최장 491.72 ms는 첫 1분의 최댓값이다. 분 단위 집계에서 첫 번째 요청의 시간을 복원할 수 없어 새 프로세스 8개에서 첫 요청과 이후 요청을 분리했다.

- A는 기존 검은 입력으로 모델을 준비한다. B는 같은 스레드에서 [이전 정상 베어링 사진의 검사 영역](UT01.md)을 한 번 더 판정한다. 파일 해시, PNG 형식과 모델이 후보를 실제로 내는지 확인하고 점수를 비운다. 이 준비는 요청 수에 넣지 않는다. 검증 중 들어오는 카메라 프레임도 예열에 사용하지 않는다.
- 기존 Jetson 검사 서비스의 선택적 예열 경로를 원본 영상 작업자에도 연결했다. 새 서비스 인스턴스마다 한 번 실행한다. 매 검사마다 모델을 다시 읽지 않는다. 예열용 입력이 없는 기본 실행은 기존 경로를 유지한다.
- Jetson 내부의 송신 프로세스가 Gazebo 원본 네 장을 1280×720 RGB8, 15 Hz로 반복 발행한다. 각 프로세스에서 1 Hz로 여섯 번씩 새 영상과 카메라 정보 쌍을 요구했다. A-B-B-A / B-A-A-B 순서이며 매회 모델을 다시 불러왔다. 정상 608ZZ에 대한 지연 시험으로 불량 검출 정확도를 평가할 수 없다.

| 중앙값 | A 기본 | B 예열 추가 |
|---|---:|---:|
| 작업자 준비 시간 | 6,397.49 ms | 6,584.23 ms |
| 첫 요청 4건 | 383.48 ms | 247.55 ms |
| 첫 요청 중 영상 대기와 디코딩 | 91.73 ms | 92.11 ms |
| 첫 요청 중 기하 측정과 추론 | 291.0 ms | 156.5 ms |
| 이후 요청 20건 | 209.32 ms | 212.34 ms |

첫 요청은 135.93 ms(35.4%) 단축됐다. 작업자 준비 시간은 186.75 ms 늘어났다. 제품을 공급하기 전에 예열을 끝낼 때 유리하며, 프로세스 실행부터 첫 응답까지 빨라졌다는 근거는 없다. 이후 응답은 비슷했다.

검사 48건은 모두 정상이었지만 212,992바이트 기본 수신 상한과 소형 단편 프로필에서 A 355/360쌍, B 353/360쌍을 수신했다. 검사하지 않은 시각의 손실도 포함한다. 8 MiB 상한을 썼던 장시간 시험과 구분한다. 이번에는 수신 상한과 팀 QoS를 변경하지 않았다.

## 2. 실제 ROS 서비스

노트북의 정지형 컨베이어가 모의 608ZZ를 공급한 뒤 위치를 유지했다. Gazebo 영상과 카메라 정보는 전용 USB 네트워크의 무손실 PNG 경로를 이용했다. 실물 Jetson에서 `/cell/inspect`를 조건마다 새로 띄워 1 Hz로 30회씩 호출했다. 두 조건 60건 모두 정상 판정이었다. 저장된 원본, 시각, 해시, 검사 영역, 판정과 응답 시간을 다시 대조했다. 재검산은 당시 모델 후보를 재사용한다.

| 구간 | 기본 | 예열 추가 |
|---|---:|---:|
| 첫 서비스 내부 시간 | 280 ms | 228 ms |
| 첫 영상 대기·디코딩 등 | 32.64 ms | 113.24 ms |
| 첫 기하 측정·추론 | 246 ms | 114 ms |
| 첫 왕복 | 289.30 ms | 242.80 ms |
| 이후 29회 왕복 중앙값 | 188.10 ms | 184.06 ms |
| 이후 29회 왕복 95백분위 | 209.44 ms | 201.51 ms |

왕복은 노트북 단조 시계로 요청 직전부터 응답 수신까지 측정했다. 서비스 탐색 시간은 제외했다. 양쪽 장비의 시계가 약 5초 차이 나므로 장비 간 시각을 직접 빼지 않았다. 서비스 내부의 영상 대기 시간에는 송신자 확인과 작업자 배정도 들어간다. 왕복과 내부 시간의 차이에는 ROS 처리와 스케줄링이 포함된다. 각 조건의 첫 호출은 한 건이므로 서비스 단축 폭을 일반화하지 않는다.

## 3. 팀 제어기와 실물 Jetson 연속 공정

[제어기와 검사 결과 대조](../../../logs/dev/service14-rw7bALOf/team-audit.json) · [광학 효과 원본 대조](../../../logs/dev/service14-rw7bALOf/optical-audit.json) · [중앙 기록](../../../logs/dev/trial-20261214T105040958314Z/central/) · [지속 흐림 보류](../../../logs/dev/service14-rw7bALOf/hold-audit.json)

1. 새 Gazebo 월드에서 빈 벨트를 확인했다. Jetson이 `UNKNOWN / NONE`으로 165 ms에 응답했다. 이 요청은 피킹 18회 집계에서 제외했다.
2. 팀 제어기가 모의 Modbus로 한 개씩 공급하고 정지 후 검사를 요청했다. Jetson에서 촬영 시각과 카메라 정보를 맞추고 ArUco 보정, 외경 측정, 표면 판정, 필요시 재촬영을 수행했다. 공급 1·3·10번의 일시적인 흐림과 5번의 반사에서만 재촬영했다. 19개 요청에서 23장의 촬영 기록을 확인했다.
3. 제어기가 주문 규격과 판정을 대조했다. 608ZZ와 606ZZ 주문에 각 6개를 채웠다. 표식 불량 4개와 외관이 정상인 다른 규격 2개를 분리해 총 18회였다. 첫 제품은 재촬영을 포함한 342 ms, 빈 벨트 포함 검사 19건의 중앙값은 208 ms, 95백분위는 360.1 ms, 최장은 397 ms였다. 모두 목표 안이다.
4. Jetson이 피킹 액션과 경로 계산을 수행하고 노트북에서 관절 한도와 정기구학을 대조해 Gazebo 팔을 움직였다. 팀 제어기의 18개 사이클과 이벤트 149건, 두 슬롯의 12개 목적지 및 분리 구역을 대조했다. 마지막 상태는 두 슬롯이 가득 찬 `WAIT_AVAILABLE_SLOT`이다. 부품은 시험 도구로 매번 준비했고 분리품도 치웠다. 각 회차 사이에는 시험용 정지가 들어간다.
5. 별도 새 월드에서 첫 제품의 두 노출에 모두 흐림을 넣었다. 439 ms에 `VIS_GLARE_FAIL`, 판정 `NONE`, 피킹 좌표 0을 반환했다. 제어기가 오류 상태로 전환했고 3.03초간 관찰한 57개 표본에서 추가 공급과 피킹이 없었다. 이는 검사 실패 보류 시험이다. 별도 파트 B 비상정지 후 지연 응답 문제는 해결 여부를 확인하지 않았다.

실물 모터나 D435i는 사용하지 않았다. 가상 부품을 임시로 결합하는 지그이며 적재 오차는 Gazebo 모델 좌표 기준이다. 두봇·TB3 물류와 실물 결함 성능은 범위 밖이다. Jetson의 기본 설치본은 유지했다. 검사에만 현재 파트 A 코드의 시험 사본을 사용했다. 보드의 설치된 역기구학 코드는 반경 0.080~0.240 m를 직접 검사하며, 노트북은 같은 수치를 `hardware.yaml`에서 읽는다. 공유 설정과 작업대 설정의 해시가 일치했고 각 경로의 모델 해시와 정기구학 오차를 검증했다.

## 4. 병목과 다음 시험

[동일 순서의 이전 시험과 비교](../../../logs/dev/service14-rw7bALOf/motion.json) · [회차별 시간 분해](tools/analyze_service_line.py)

| 제어기 사이클 안의 구간 | 평균 | 시간 비중 |
|---|---:|---:|
| 공급 | 2,499.4 ms | 17.72% |
| 검사 서비스 | 234.4 ms | 1.66% |
| 피킹·배치 액션 | 11,294.4 ms | 80.09% |
| 나머지 제어·전송·기록 등 | 73.8 ms | 0.52% |
| 한 개 전체 | 14,101.9 ms | 100% |

18회 중앙 기록 합계는 253.835초, 시험 전체는 272.694초다. 나머지 18.859초에는 초기 준비와 회차 사이의 정리 등이 들어간다. 제어기에서 본 검사 시작부터 완료까지의 평균은 251.1 ms다. 서비스 내부 처리와 겹쳐서 표에 별도로 더하지 않았다. 팔의 경로 계산 평균 65.1 ms와 그 요청 왕복 68.5 ms도 액션에 포함된다.

- **처리량** · 팔의 접근 2.083초, 파지와 들어 올리기 1.015초, 이동과 하강 3.725초, 해제와 복귀 4.281초다. 나머지 0.189초에는 계획과 확인이 포함된다. 해제 이후 퇴피 자세로 돌아가는 동작만 2.892초다. 액션은 A 슬롯 9.967초, B 슬롯 11.346초, 분리 구역 12.570초 순으로 길었다. 이번 시험의 분리 비율은 6/18로 고정했다.
- **시야와 속도의 관계** · 기존 단축 퇴피와 비교해 시야 확보 자세에서 액션 평균이 644 ms 늘었고 접근 구간은 603 ms 늘었다. 실행 시점과 검증 계산도 달라 자세 변경의 단독 효과로 확정할 수 없다. 다음에는 손목과 집게의 화면 밖 여유를 유지하면서 다음 접근 위치에 가까운 퇴피 후보를 비교한다. 동일 입력 순서와 지그에서 시야·접촉·정지·안착을 함께 재검증한다.
- **검사 지연** · 단일 촬영 14건 평균 199.6 ms, 재촬영 4건 평균 356.3 ms였다. 재촬영 쪽은 영상 대기·디코딩 등이 약 95 ms, 기하 측정·추론이 약 54 ms 더 길었다. 프레임 누락이 길게 이어지거나 실제 조명 변화가 있으면 응답 여유가 줄어들 수 있다. 재촬영을 생략해 처리량을 높이지 않는다.
- **원본 수신** · 예열은 첫 검사 시간을 줄였다. 기본 수신 상한의 손실은 남아 있다. [이전 8 MiB 시험](JETSON_RAW_SOAK.md)은 보드 내부 재생 결과이므로 실물 D435i를 연결하면 프레임 번호·수신 시각·카메라 정보 동기화부터 다시 확인한다.

[별도 복사본의 자동 시험](../../../logs/dev/service14-rw7bALOf/results.log)에서 파트 A 614건, 파트 B 11건이 통과했다. CTest 실행 항목 두 개는 제외했다.

## 5. 재현 순서

1. [환경과 ROS 패키지](README.md#복원한-노트북에서-다시-빌드하고-점검할-때)를 준비한다. 노트북에서 `source .vscode/part-a.bash` 후 저장소 루트에서 `export PYTHONPATH="$PWD/bearing_ws/src/bearing_workcell:$PWD/bearing_ws/src/bearing_workcell/tools:$PYTHONPATH"`를 실행한다. 이 노트북의 `.vscode`와 각 장비의 로그, 가중치, 예열 사진은 Git에 없다.
2. [보드 준비](JETSON_RAW_SOAK.md#재현과-판정)와 같은 구조로 현재 파트 A 소스와 도구를 별도 시험 폴더에 복사하고 `camera_local.xml`도 포함한다. Jetson의 `~/part-a-20261212`에서 `source jetson.bash` 후 아래처럼 **새 출력 폴더**에 재생한다. 보드 전용 실행 파일의 해시는 [시험 당시 목록](../../../logs/dev/service14-rw7bALOf/source.sha256)에 있다. 6초 실행을 30분 시험으로 집계하지 않는다.

```bash
run=logs/dev/service14-rw7bALOf
export PYTHONPATH="$PWD/$run/pack:$PYTHONPATH" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
out="$run/repeat-$(date +%s)"
mkdir "$out" || exit 1
for name in 1a 2b 3b 4a 5b 6a 7a 8b; do
  opts=()
  if [[ "$name" == *b ]]; then
    opts=(--warmup-roi logs/dev/inspect-20261212T101741041239Z/1797070683252096193/roi.png --warmup-sha256 d4ce7d317c2c7fb19d5ec7214815e044c205f3a091bac3b1bac28815102000f6)
  fi
  bash "$run/pack/camera_local.bash" python -u "$run/pack/soak_camera.py" \
    logs/dev/load-20261212-171922/frames --startup "${opts[@]}" \
    >"$out/$name.log" 2>"$out/$name.stderr" || break
done
```

3. 결과를 노트북 `logs/dev` 아래 새 폴더로 복사한다. 저장소 루트에서 `tools=bearing_ws/src/bearing_workcell/tools`를 지정하고 `python "$tools/audit_startup.py" "$out" "$out.json"`으로 검증한다. `out`은 복사한 경로로 바꾼다. 전체 검사 이미지가 재사용되더라도 각 요청은 갱신된 촬영 시각을 가져야 한다.
4. [전용 USB 연결 준비](HIL_RETEST.md#같은-시험을-실행하는-순서) 후 단일 608ZZ 시험을 진행한다. 노트북의 두 터미널에서 1단계 환경을 설정하고 아래 명령을 각각 실행한다. 이때 다른 제어기와 실물 구동기는 연결하지 않는다.

```bash
# 첫 번째 터미널
ros2 launch bearing_workcell bench.launch.py gui:=false hil:=true native_inspection:=true
```

```bash
# Jetson에서 2단계 환경을 불러온 뒤 실행
python -m bearing_workcell.jetson --native --serve-sim --record
# 보드에서 /cell/inspect ready가 뜨면 노트북 두 번째 터미널에서 실행
python -m bearing_workcell.hil --native
```

   릴레이가 1280×720 PNG 수신을 확인하면 노트북의 세 번째 터미널에서 1단계 환경을 설정하고 모의 부품을 한 번만 공급한다.

```bash
python - <<'PY'
from pymodbus.client import ModbusTcpClient
from bearing_workcell.check import feed
from bearing_workcell.settings import CFG, LOCAL, PORT, local_only, timeout
local_only()
if LOCAL != 'localhost' or CFG['system']['mode'] != 'sim' or CFG['system']['exp_tag'] != 'dev_test':
    raise RuntimeError('Use the isolated simulation')
client = ModbusTcpClient(LOCAL, port=PORT, timeout=timeout('modbus_io'), retries=0)
try:
    if not client.connect():
        raise RuntimeError('Check the local simulator')
    print(feed(client))
finally:
    client.close()
PY
```

   노트북의 세 번째 터미널에서 `python -m bearing_workcell.latency --one-hz`를 실행해 30건을 저장한다. 송신기와 서비스를 종료하고 보드 시작 명령에 2단계의 예열 옵션 두 개를 더해 서비스를 다시 시작한다. 송신기를 다시 켜고 같은 부품을 추가 공급 없이 검사한다. [당시 실행 코드](../../../logs/dev/service14-rw7bALOf/run.py)는 전용 SSH 연결을 사용하는 로컬 시험 자료다. 검토 후 검사 도구는 서비스 제공자와 타입을 대조하며, 서비스 내부 시간이 한 번이라도 500 ms 이상이면 결과를 저장하고 실패로 종료한다.

5. 단일 부품 시험을 종료한 후 [연속 시험](OPTICAL_LINE.md#재현-순서)으로 넘어간다. 이번 연속 회차에서 `verify_team_hil.py`에 `--clear-park`를 추가했다. 지속 흐림 회차는 별도의 빈 월드에서 실행했다. 광학 시험의 0번 요청은 빈 벨트이므로 사전 서비스 호출을 넣지 않는다.
6. 기존 공정 및 광학 검증 명령 후 `python "$tools/analyze_service_line.py" "$trial" "$board" "$out/line.json"`으로 분해한다. 입력값은 해당 회차의 시험 경로, Jetson 검사 경로, 새 보고서를 쓸 기존 개발 폴더다. 중앙 기록은 읽기만 한다.
