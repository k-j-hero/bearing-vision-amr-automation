# D435i 실물 표본 수집과 독립 평가

[카메라 점검](FIELD_CAMERA.md)과 [실측 보정](FIELD_CALIBRATION.md) 후 진행한다. 이 절차의 입력은 정지한 벨트를 찍은 새 원본이다. 로봇과 컨베이어를 움직이거나 공용 설정을 수정하지 않는다. 개발 자료는 저장소 루트의 `logs/dev/` 아래에만 기록한다. 현재 실물 표본, 검토한 가중치와 실측 성능은 없다.

## 장비 인수 전 학습·평가 연습

노트북에서 아래 한 명령으로 원본과 마커 생성, 영상 자르기, 표본 분리, YOLO11n 1회 학습, 검증·시험 묶음 평가, OpenCV 병행 판정, 실물 승인 차단을 확인한다. 외부 파일을 받지 않는다. `--device cpu`로 GPU 없이도 확인할 수 있다.

```bash
# 저장소 또는 공유본 루트에서 실행
bash bearing_ws/src/bearing_workcell/tools/field-python -m bearing_workcell.field_rehearsal --device 0
```

마지막에 출력되는 `logs/dev/vision_rehearsal-…/summary.json`에서 표본 목록, 학습 결과, 평가표 경로를 확인한다. 별도 `rehearsal_dataset-…`에 저장한 가중치는 클래스 이름에 `REHEARSAL_`이 붙어 있다. 파일명을 바꿔도 실물 검출기는 로드할 수 없다. 실물 실행기는 평가표의 `source`와 보정 자료, 학습 자료 및 모델의 해시를 대조한다.

12월 19일 CPU와 노트북 RTX 4050에서 시드 1219로 각각 18장씩 실행했다. 학습, 검증, 최종 시험에 각 6장을 썼다. 두 실행 모두 시험에서 제품 5건은 보류, 빈 벨트 1건은 정상으로 분류했고 클래스별 AP50은 0이었다. 이는 미학습 수준의 모델에서 보류 및 배포 차단을 확인한 결과다. 실제 베어링 성능은 따로 측정한다.

## 1. 개체와 촬영 회차를 나누고 원본 확보

- 실측 규격과 결함 여부를 확인한 개체에 고유 번호를 붙인다. 같은 개체의 방향과 조명을 여러 번 바꿔도 번호를 유지한다. 빈 벨트에는 촬영 구간별 번호를 준다.
- 학습용 `train`, 조정용 `val`, 최종 확인용 `test`로 개체와 촬영 회차를 **촬영 전에** 분리한다. 세 묶음에 정상 3규격, 더미, 결함, 빈 벨트를 모두 넣는다. 반사·노출·위치·회전 조건을 각 묶음에 분산한다. 실측 외경 오차 산출에는 최종 확인에 쓰지 않는 별도 표본을 쓴다.
- 벨트와 로봇 동작을 정지하고 카메라를 사용하는 다른 프로세스를 종료한다. 아래 명령은 한 번에 한 장을 찍는다. Jetson에서는 팀의 Python 환경을 활성화한 저장소 루트에서 같은 모듈을 실행한다. 노트북에서 필요한 환경이 준비된 경우 다음 명령을 쓴다.

```bash
# 저장소 또는 공유본 루트에서 실행
runner=bearing_ws/src/bearing_workcell/tools/field-python
read -r -p '보정값을 반영한 real/dev_test 설정 사본 경로 ' site_config
read -r -p 'D435i 일련번호 ' serial
read -r -p '실측 보정 결과 JSON 경로 ' survey
read -r -p '촬영 회차 ' session
read -r -p '개체 번호 ' piece
bash "$runner" -m bearing_workcell.field_dataset --config "$site_config" capture \
    --serial "$serial" --survey "$survey" --session "$session" --piece "$piece"
```

출력된 `specimen-…` 폴더에 원본 `source.png`, 벨트 정지점 중심의 44 mm 검사 영역 `roi.png`, 촬영 시각·기기·보정·해시·개체 정보를 담은 `frame.json`이 생긴다. 촬영과 재검사 때 일련번호, 광학 프레임, 해상도, 내부 행렬, 왜곡 모델과 계수, 기준 마커 위치를 대조한다. 마커 이동량과 측정 불확실성 합이 1.5 mm 이상이거나 검사 영역이 잘리면 보정과 설치 위치를 다시 확인한다. 마커와 카메라가 함께 움직이는 경우를 잡으려면 독립 검증점도 다시 확인해야 한다.

## 2. 사람이 검토한 표본 목록 만들기

촬영한 표본 폴더를 묶음별로 공백을 두고 입력한다. 명령은 `roi.png`의 윤곽으로 상자 후보를 계산해 `logs/dev/annotations-…/manifest.json`에 기록한다. 모든 `label`이 비어 있으므로 원본과 대조해 직접 채우고 상자를 검토한다. 윤곽이 보이지 않아 빈 상자가 나온 부품은 상자를 직접 보정하거나 재촬영한다. `NG`는 `part_type`을 추가한다. 생성된 `piece`, `session`, `frame_sha256`은 유지한다.

```bash
read -ra train -p '학습용 표본 폴더 목록 > '
read -ra val -p '검증용 표본 폴더 목록 > '
read -ra test -p '시험용 표본 폴더 목록 > '
bash "$runner" -m bearing_workcell.field_dataset --config "$site_config" draft \
    --train "${train[@]}" --val "${val[@]}" --test "${test[@]}"
```

`logs/dev/` 아래에 JSON 배열을 만든다. 아래는 형식 예시 세 줄이다. 실제 촬영 경로와 사람이 검토한 값으로 채운다. 이 예시만으로는 세 묶음의 필수 표본을 충족하지 못한다.

```json
[
  {"sample":"logs/dev/specimen-EXAMPLE1","split":"train","label":"608ZZ","box":[0.5,0.5,0.48,0.47]},
  {"sample":"logs/dev/specimen-EXAMPLE2","split":"val","label":"NG","part_type":"607ZZ","box":[0.5,0.5,0.45,0.45]},
  {"sample":"logs/dev/specimen-EXAMPLE3","split":"test","label":"EMPTY","box":[]}
]
```

- `box`는 **roi.png에서 베어링 전체**를 감싼 사각형의 중심 x·y와 폭·높이를 너비와 높이로 각각 나눈 값이다. 흠집만 표시하지 않는다. 한 영역에 부품 한 개만 표시한다.
- 모델의 클래스 순서는 `608ZZ`, `606ZZ`, `607ZZ`, `DUMMY_608`, `NG`다. 결함 표본은 `NG`로 표시하고 실측한 원래 규격을 `part_type`에 따로 기록한다. 빈 벨트 `EMPTY`는 상자가 없는 음성 표본이다. 육안으로 확정할 수 없는 표본은 별도 검토한다.
- 서로 다른 묶음에 같은 개체나 촬영 회차가 있거나 같은 개체의 규격 또는 판정이 바뀌면 중단한다. 서로 다른 보정본 및 합성 자료의 혼합, 동일 노출, 동일 픽셀의 원본이나 검사 영역 중복, 파일 변경, 원본을 다시 자른 결과와의 불일치도 중단한다. 다른 이름을 붙인 같은 개체나 근접한 연속 프레임까지 자동으로 찾아내지는 못한다.
- 다른 컴퓨터에서 준비할 때는 세 파일을 모두 보존하고 저장소 루트 기준 상대 경로를 쓴다. 외부 업로드, 자동 라벨링과 Roboflow 동기화는 실행하지 않는다.

## 3. 자료 확인과 학습

```bash
read -r -p '검토한 표본 목록 JSON 경로 ' manifest
bash "$runner" -m bearing_workcell.field_dataset --config "$site_config" prepare "$manifest"
```

출력된 폴더의 `dataset.json`에서 표본 출처, 보정 기록 해시, 묶음별 클래스 수를 확인한다. `samples.json`, `data.yaml`, `images/`, `labels/`에서 정답과 검사 영역, 결함 종류를 검토한다. 프로그램이 확인하는 최소 요건으로 평가 표본의 충분성을 보장할 수 없다.

```bash
read -r -p '학습 반복 횟수 ' epochs
read -r -p '난수 시드 ' seed
bash "$runner" -m bearing_workcell.field_dataset --config "$site_config" train "$manifest" \
    --epochs "$epochs" --seed "$seed" --device 0
```

기존 Ultralytics와 GPU 0을 사용한다. YOLO11n을 128픽셀 입력으로 사전 학습 가중치 없이 학습한다. 학습 때 자료를 다시 검사해 새 폴더를 만든다. `training.json`에 표본 목록 및 메타데이터 해시, 가중치 경로와 SHA-256을 기록한다. 최종 평가 전에 검증 자료로만 모델과 외경 오차 한계를 확정한다. 가중치를 저장소에 추가하지 않는다. 엔진 변환이나 실물 서비스 배포는 별도 단계다.

## 4. 검토한 가중치로 평가

외경 측정은 별도 검증 표본의 실제 외경과 영상 추정 외경을 mm 단위로 짝지어 비교한다. 규격·조명·위치별 오차와 측정 도구의 불확실성을 반영한 양의 오차 한계를 먼저 합의한다. 판정 경계와 측정 외경의 차이가 이 한계 이내면 파지를 보류한다.

```bash
read -r -p '검토한 fit/weights/best.pt 경로 ' weights
read -r -p '검토한 가중치 SHA-256 ' checksum
read -r -p '독립 측정한 외경 오차 한계 mm ' od_mm
bash "$runner" -m bearing_workcell.field_dataset --config "$site_config" score "$manifest" \
    --weights "$weights" --checksum "$checksum" --od-uncertainty-mm "$od_mm" --require-pass
```

학습 폴더와 `training.json`을 유지한다. 학습 때와 표본 목록, 촬영 정보, 가중치 해시가 일치해야 한다. 시뮬레이션용 모델과 클래스 순서가 다른 모델은 사용하지 않는다. 검출 결과가 한 개이고 신뢰도 0.55 이상이며 OpenCV가 측정한 중심과 외경이 맞아야 파지 후보가 된다. 빈 벨트는 두 방법 모두 부품을 찾지 못한 경우에만 인정한다. 결함은 검출기로 판정하고 원래 규격은 외경으로 판별한다. 외경이 같은 더미와 608ZZ의 결함은 외경만으로 구분할 수 없어 오분류를 따로 확인한다.

| 산출물 | 확인 항목 |
|---|---|
| `test.json`의 `failed_checks` | 실물 기준에 미달한 항목 목록. `--require-pass`는 미달 시 기록을 보존하고 종료 코드 2를 반환한다. 빈 목록이어도 현장 검토·승인은 별도로 필요하다. |
| `source`, `survey_sha256`, `manifest_sha256`, `samples_sha256`, `observations_sha256` | `d435i` 표본만 실물 검토 대상이다. 보정 JSON의 내용과 표본 목록, 표본 메타데이터, 관측 기록을 대조한다. 촬영 출처가 없는 이전 표본은 `unverified`로 표시되어 실물 승인이 차단된다. |
| `test.json`의 `val_ap50`과 `ap50` | 각각 검증 묶음과 최종 묶음의 클래스별 AP50. F-C08의 클래스별 검증 기준은 0.90 이상 |
| `similar_confusion_rate` | 실제 606·607·608 계열 전체 중 다른 금속 규격으로 판정한 비율. 실제 규격이 확인된 NG 포함. F-C08 기준 3% 미만. 더미 포함 수치는 `wrong_size_rate` |
| `bearing_accuracy` | 빈 벨트를 제외한 규격·결함 판별 정확도. 보류, 빈 벨트로 놓친 경우와 결함 바탕 규격 오류를 오답 처리. F-A09 기준 95% 이상. `accuracy`는 빈 벨트 포함 |
| `confusion`, `hold`, `empty_false_detections` | 최종 묶음의 혼동표와 보류 건수, 빈 벨트 오인식 건수. 빈 벨트 오인식은 0건이어야 한다 |
| `ng_missed_as_ok`, `ng_wrong_size` | 결함을 정상으로 보낸 건수와 결함을 찾았지만 원래 규격을 잘못 판정한 건수 |
| `observations.json` | 최종 표본별 경로·정답·판정·외경·보류 사유. 원본과 대조해 실패 원인을 분류한다 |

최종 결과를 보고 모델이나 임계값을 바꾸면 별도 독립 평가 묶음을 새로 확보한다. 위 평가는 저장 영상 재처리다. Jetson 추론 120 ms 미만, 전체 판정 500 ms 미만, ROS 응답 3초 이내 및 연속 촬영 누락은 실물에서 별도로 검증해야 한다.
