# 1. 베어링 불량 검사 (Jetson + YOLO)

**한 줄 설명** · D435i 사진에서 OpenCV로 크기를 재고, YOLO로 표면 불량을 찾아 OK/NG를 정한다. 젯슨 Orin Nano에서 실행한다.

**AI를 쓴 이유** · 단순 명암 비교(OpenCV BlackHat)는 각인과 이음새를 불량으로 착각했다. AUC가 0.41~0.46으로 찍는 것과 비슷했다. 크기는 규칙으로 정확히 잴 수 있어 AI를 쓰지 않았다.

## 처리 순서

1. 컨베이어가 멈추면 D435i로 촬영한다.
2. OpenCV로 외경을 잰다. 607ZZ가 아니면 NG다.
3. 베어링만 112 px로 잘라 224 px로 키운다.
4. YOLOv8s-cls가 불량 확률을 낸다. 기준값 이상이면 NG다.
5. 결과를 ROS 2 `/cell/inspect`로 보낸다.

## 데이터

| 구분 | 수량 |
|---|---|
| 정상 607ZZ | 실물 40장 (20개, 앞뒤) |
| 불량 607ZZ | 실물 16장 (네임펜 표시, 8개) |
| 합성 불량 | 정상 사진 위에 점, 선, 테두리 흠을 그려 넣음 |

사진이 42도 기울어져 있어 통째로 돌리면 그림자와 반사가 어색해진다. 그래서 사진은 그대로 두고 금속 고리 안쪽에만 불량을 그렸다.

## 모델 비교 (학습에 쓰지 않은 실물 26장, 2-Fold)

| 모델 | AUC | 정확도 (기준 0.50) | 시간 |
|---|---|---|---|
| **YOLOv8s-cls (채택)** | **0.969** | **92.3%** | **3.0 ms** |
| YOLO11s-cls | 0.875 | 76.9% | 3.7 ms |
| YOLOv8n-cls | 0.806 | 69.2% | 2.4 ms |
| YOLO11n-cls | 0.594 | 65.4% | 3.7 ms |

시간은 노트북 RTX 4050 기준이다. 처음에는 YOLO11n이 나을 것으로 예상했지만 실측은 반대였다.

## 개선 과정

| 버전 | 문제 | 조치 | 결과 |
|---|---|---|---|
| v1 | 안쪽 고리에 있는 표시 2건을 놓침 | 합성 불량이 안쪽 고리에도 생기도록 수정 | 14/16 → 15/16 (v2) |
| v2 | 카메라 잡음을 불량으로 착각. 깨끗한 제품의 불량 확률이 0.13~0.997로 흔들림 | 정상과 불량 모두에 실제 수준의 잡음을 넣어 재학습 | 정상 판정 2/5 → 10/10 (v3) |

젯슨 모델 추론만 재면 평균 17.09 ms, 촬영과 통신을 포함한 왕복은 평균 115.3 ms였다.

## 실물 화면

608ZZ는 크기가 달라서, 표시가 있는 607ZZ는 불량 확률이 높아서 NG가 됐다 (12/23, 젯슨 판정 그대로).

![608ZZ NG](captures/result_608_ng.jpg)
![607ZZ 불량 NG](captures/result_607_defect_ng.jpg)

### 12/23 실물 분류 시험

| 부품 | 외경 | 불량 확률 | 판정 | 이유 |
|---|---|---|---|---|
| 608ZZ | 22.19 mm | 0.117 | NG | 규격이 큼 |
| 606ZZ | 17.25 mm | 0.019 | NG | 규격이 작음 |
| 607ZZ (표시 있음) | 19.00 mm | 1.000 | NG | 표면 불량 |

세 개 모두 SO-101이 NG 구역으로 옮겼다. 출처: `logs/exp/demo_ng_clips/`, 작업 로그 2026-12-23 파트 B.

## 코드 캡처

![추론](captures/code_vision_inference.png)
![잡음 증강](captures/code_vision_noise_augment.png)
![학습](captures/code_vision_training.png)

## 출처

- 코드: `bearing_logistics/scripts/so101_staging/` 의 `d435i_inspect_service.py`, `train_v3_noise_robust.py`, `synth_defect_generator.py`, `benchmark_tight_models.py`
- 수치: `docs/logs/EXPERIMENT_WORKLOG.md` 「2026-12-22 오후 · D435i 2단계 비전 검사」
- 결정 근거: `docs/logs/DECISION_LOG.md` DEC-065~067
