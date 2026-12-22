# 2026-12-22 파트 A 현장 인계

**중앙 Pi와 젯슨의 USB 통신, 탑뷰 위치 검출, A1 모의 완료까지 확인했다. 실물 공급·파지·이송·안착은 남아 있다.** 최종 목표는 중앙 제어기에서 공정을 진행하는 것이다. 단독 교시 도구는 진단용이다.

## 다른 노트북에서 시작하기

저장소 루트에서 아래 명령으로 현재 상태와 원격 브랜치를 확인한다. 이전 노트북의 Ubuntu_setting 폴더는 필요 없다. 미커밋 작업이 있는 경우 먼저 별도로 보존한다.

```bash
git status --short
git fetch origin
git switch feat/a-v3-field-validation
git pull --ff-only origin feat/a-v3-field-validation
cd bearing_ws/src/bearing_workcell
bash so101_field/selftest.sh
cd field_handoff/20261222
sha256sum -c SHA256SUMS
python3 measurements/compare-direction.py measurements/dir-pan-cw.json measurements/dir-pan-ccw.json shoulder_pan
```

단독 소프트웨어 시험은 Python 3.10, NumPy, OpenCV와 프로젝트 의존성이 설치된 환경에서 86건 통과했다. 방향 비교는 pan −114틱, lift −18틱이 관측됐다. 영점과 반시계 기록을 직접 비교하면 여러 관절이 함께 움직인 표본으로 판정된다.

ROS 2 Humble과 이 브랜치로 빌드한 bearing_interfaces 및 bearing_workcell이 있는 환경에서는 다음 명령도 실행할 수 있다. 저장소 루트부터 시작한다. 시험에는 PyModbus 3.6.9 환경을 사용했다. 장치 제어 포트를 열지 않는다.

```bash
source /opt/ros/humble/setup.bash
source bearing_ws/install/local_setup.bash
source .venv/bin/activate
cd bearing_ws/src/bearing_workcell
export PYTHONPATH="$PWD:$PWD/so101_field:${PYTHONPATH:-}"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider test/test_field_*.py
cd field_handoff/20261222
result_dir=$(mktemp -d)
python3 approach/check-start.py "$result_dir/screen.csv"
diff -u approach/approach-screen.csv "$result_dir/screen.csv"
```

현장 노트북에서 통합 시험 579건 통과, 폐기 예정 API 경고 2건이 있었다. 오래된 설치본이 남아 있으면 현재 소스에서 다시 빌드한다. 시험 당시 소스의 설정 파일을 먼저 찾도록 임시 ament 인덱스를 사용했다.

## 현재 연결과 다음 작업

1. 중앙 Pi의 Wi-Fi는 192.168.110.135, USB는 192.168.55.100이다. 젯슨 USB는 192.168.55.1이다. 노트북에서 SSH 접속할 때 중앙 Pi를 경유한다. 계정과 호스트 키를 각 장비에서 확인한다. USB 데이터 통신에는 노트북이 필요 없다.
2. [통신 설정과 오류 재현](network/README.md)을 따른다. USB 시각 동기화는 임시다. 재부팅 후 두 보드 시차 50ms 미만을 확인한다. 기본 운영 설정에는 아직 젯슨 USB 피어가 없다.
3. 컨베이어 Pi 192.168.110.141의 5020 서버 기동과 중앙의 PyModbus 인자 호환성을 함께 확인한다. MES 노트북은 현장 설정 192.168.110.105와 8000 수신 여부를 확인한다. 두 포트 모두 마지막 검사에서 접속이 거부됐다.
4. [중앙 시험 결과](evidence/usb-wifi-belt96-master.txt)와 [젯슨 검출 결과](evidence/usb-wifi-belt96-jetson.txt)를 대조한다. 중앙의 모의 공급 1회와 실제 탑뷰 3장으로 SLOT_A 인덱스 0을 확인했다. 품종과 양품 판정 및 높이는 가정값이다. 실물 제어기에서의 초기 상태, 정지 수단, 경로와 파지 검증, 배포 설정이 남아 있다.

## 보관 자료를 사용할 때

- `measurements/`에 실측한 첫 회전축 (176, 165) mm, 장착 높이 0, 도면 방향 180도, 영점, 방향과 시작 자세가 있다. 계산용 모델 원점은 회전축과 다르다. 가림을 해소한 시작 자세는 `ik-approach-start-clear.json`이다. `approach/`의 수직 10·15mm 접근과 손목 고정 35mm 비교는 모델 계산이다. 실물 목표로 사용할 수 없다.
- `calibration/`은 해당 팔의 과거 기록과 보정 복원 도구다. 요청값, 복원 후 모터 판독, 재연결 후 젯슨 파일이 일치했다. `restore_calibration.py`는 실제 장치에 쓴다. 인계 확인에 실행하지 않는다. 저장소 단독 시험의 기존 data/current.json과 현장 장비별 사본을 섞지 않는다.
- `a1/`에 금속 베어링 기준 사진 두 장, `manual/`에 12칸 빈 트레이와 미승인 회색 부품 사진이 있다. 회색 부품 사진은 금속 베어링 검증에 사용할 수 없다. 경로 파일 A1.json은 현장에 없었다. review와 maps는 미완료 상태의 기록이다.
- `standalone/`은 별도 젯슨 시험 폴더를 호출하는 기존 노트북 실행기의 이식본이다. 이전 SSH 세션 경로를 제거했다. 이전에 호스트 키를 확인한 환경에서 `BEARING_SSH_JUMP=ssafy@192.168.110.135 bash standalone/a1.sh check`로 저장 경로만 검사한다. 젯슨 시험 폴더를 옮겼으면 경로부터 대조한다. 중앙 제어기와 동시에 실행하지 않는다. 수동 공급 12칸 반복은 [단독 실험 설명](../../so101_field/README.md)을 참고한다.
- 전체 이력은 [공통 실험 기록](../../../../../docs/logs/EXPERIMENT_WORKLOG.md)의 20261221-NET01, 20261221-CLK01, 20261221-BELT01, 20261222-ARM01과 [의사결정 기록](../../../../../docs/logs/DECISION_LOG.md)의 DEC-077~080에서 확인한다.
