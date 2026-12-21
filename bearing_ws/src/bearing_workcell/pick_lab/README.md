# SO-101 베어링 피킹 학습 실험

Isaac Lab의 PhysX 환경에서 정지한 벨트 위의 606ZZ·607ZZ·608ZZ를 집어 올린다. SO-101 관절, 양쪽 손끝, 베어링 몸체 사이의 접촉을 시뮬레이션한다. 공장 전체의 이송·대기·처리량은 공정 시뮬레이션에서 평가하고, 이 실험의 분모는 작업대에서 시도한 피킹 횟수다. 한 번의 시도는 최대 4초다. 배치 동작은 기존 기구학 제어의 담당 범위다.

## GPU 실험 결과

한 번 학습한 가중치를 고정하고 서로 겹치지 않는 두 시드 집합에서 평가했다. 첫 18개와 추가 12개 시작 조건을 세 정책에 동일하게 적용하여 총 90번 피킹을 시행했다.

| 제어 방식 | 첫 평가 18개 | 추가 평가 12개 | 606ZZ | 607ZZ | 608ZZ | 전체 성공 |
|---|---:|---:|---:|---:|---:|---:|
| 기구학 기준 제어 | 12/18 | 8/12 | 0/10 | 10/10 | 10/10 | 20/30 (66.7%) |
| 모방학습(BC) | 13/18 | 11/12 | 4/10 | 10/10 | 10/10 | 24/30 (80.0%) |
| 모방학습 후 PPO | 14/18 | 11/12 | 5/10 | 10/10 | 10/10 | 25/30 (83.3%) |

모든 차이는 가장 작은 606ZZ에서 나왔다. 기구학에서 BC로 바꾸면 네 조건이, BC에서 PPO로 바꾸면 한 조건이 실패에서 성공으로 바뀌었다. 반대로 성공이 실패로 바뀐 조건은 없었다. 606ZZ 기준 제어는 평균 최대 상승 높이 33 mm 이상을 달성했지만 10회 모두 안정 유지 조건을 채우기 전에 시간이 끝났다. PPO 추가 이득을 관측한 것은 한 번 학습한 정책의 한 조건이며, 추가 12개 조건에서는 BC와 동률이었다. [결합 집계](reference/combined_summary.csv) · [동일 조건별 성공 전환 횟수](reference/combined_paired.csv)

![세 제어 방식의 성공 횟수와 606ZZ 첫 평가 시도의 연속 유지 시간](reference/picking.png)

시연 18개에서 14개를 학습에 사용했다(606ZZ 2개, 607ZZ 6개, 608ZZ 6개). BC 35 epoch 이후 PPO를 1,920 전이 동안 학습했다. PPO 학습 구간에서 끝난 탐색 에피소드는 성공 0/6이었고, 평가에서는 탐색 잡음을 끈 정책을 사용했다. RTX 5080에서 학습을 포함한 첫 실행은 484.2초, 저장한 정책을 다시 불러 평가한 추가 실행은 204.5초가 걸렸다. [첫 평가 원시 결과](reference/evaluation.csv) · [추가 평가 원시 결과](reference/holdout/evaluation.csv)

## 데이터와 평가

| 단계 | 입력 | 출력 |
|---|---|---|
| 기준 제어·시연 | URDF 관절 범위, 베어링 규격과 ±5 mm 시작 위치 | 목표 위치를 역기구학으로 풀어 접근·하강·닫기·상승할 때의 관측과 관절 목표. 실패한 시도도 별도 기록 |
| 모방학습(BC) | 물리 시뮬레이션에서 성공한 시연 | 시연의 관절 목표를 예측하는 정책 `bc.pt` |
| 강화학습(PPO) | BC 정책과 PhysX에서 새로 얻은 관측·보상 | BC에서 출발한 정책 `ppo.pt`. 보상에는 접근 거리, 양측 접촉, 상승 높이, 유지 성공과 낙하가 반영됨 |
| 비교 | 학습과 겹치지 않는 시드, 같은 규격과 시작 위치 | `evaluation.csv`에 시도별 성공·실패, 상승 높이, 유지 시간, 20 ms 제어 스텝 수 기록. `paired.csv`에는 같은 초기 조건에서 성공·실패가 바뀐 횟수 기록 |

3D 모델은 환경·접촉 계산에 쓰인다. **모방학습 데이터는 시연 때 얻은 상태와 행동**이다. 관측에는 관절 위치·속도, 물체 및 손끝 위치, 규격과 진행 시간이 포함된다. 학습된 제어기는 베어링을 직접 순간이동시키지 않고 여섯 관절의 목표값을 보낸다.

성공하려면 베어링이 원래 높이보다 20 mm 이상 올라가고 두 그리퍼 링크 각각과 베어링 사이의 합력이 0.01 N을 초과하며, 베어링의 선속도가 25 mm/s 미만이어야 한다. 이 조건을 20 ms 간격으로 15회 연속 관측하면 유지 시간 0.30초로 판정한다. 매 정책에 같은 시험 조건을 제공했는지는 시드·환경 번호·규격·초기 XY 값으로 대조한다. 매 환경의 첫 시도만 채점한다. 시뮬레이터가 제공하는 물체 위치와 규격을 쓰므로 실물 성능은 별도의 관측기와 캘리브레이션으로 측정해야 한다.

## 실행

팀 저장소의 `bearing_ws/src/bearing_workcell`에서 실행한다. 검증한 환경은 Windows, RTX 5080, Isaac Sim 6.0.1 RC.7, Isaac Lab 3.0.0 소스 커밋 `ffff603eafc6b74264a5261cc0183d6a65390d78`, Python 3.12.13, PyTorch 2.11.0+cu128이다. 팀 ROS 2/Gazebo 공정과 별도 Python 환경을 사용한다. [Isaac Lab 소스](https://github.com/isaac-sim/IsaacLab/tree/ffff603eafc6b74264a5261cc0183d6a65390d78)

Isaac Lab과 PhysX가 설치된 환경에서 아래 명령으로 같은 조건의 실험을 생성한다. 새 출력 폴더를 지정한다.

```shell
python -m pick_lab.train --device cuda:0 --num-envs 6 --demo-batches 3 --bc-epochs 35 --ppo-updates 5 --rollout-steps 64 --eval-batches 3 --seed 7321 --output pick_lab/runs/train01
```

Windows 바이너리 설치에서는 `run_windows.ps1`가 Isaac Sim의 Python과 PhysX headless 설정을 사용한다. `-IsaacSim`과 `-IsaacLab`에 설치·체크아웃 경로를 지정한다. 필요한 Python 패키지를 별도 디렉터리에 설치한 경우 `-PythonDependencies`로 해당 경로를 전달할 수 있다. 아래 예는 기존 인수인계 자료의 `reference/bc.pt`와 `reference/ppo.pt`를 사용하는 명령이다. Git 복제본에서 처음 실행했다면 앞 단계의 학습 출력 경로에 생성된 두 파일을 지정한다.

```powershell
$trial = @('--phase','eval','--num-envs','6','--eval-batches','2','--seed','20261',
           '--bc-checkpoint','pick_lab/reference/bc.pt',
           '--ppo-checkpoint','pick_lab/reference/ppo.pt','--output','pick_lab/runs/eval01')
.\pick_lab\run_windows.ps1 -IsaacSim $env:ISAACSIM_PATH -IsaacLab $env:ISAACLAB_PATH -TrainArgs $trial
```

PyTorch와 NumPy가 있는 일반 Python에서 `python -m unittest pick_lab.test_learning`으로 성공 시연 선별, 자동 재시작 시 첫 시도만 채점하는 조건, 정책 저장·불러오기를 검증한다. 실제 피킹 성공률은 GPU 평가에서 산출한다.

## 모델 출처

`so101/`에는 SO-101 원본 URDF와 이를 변환한 USD 모델을 담았다. 손끝의 원래 접촉면은 평평한 면과 끝단을 나타내는 단순 충돌체로 근사한다. 셀의 베어링은 가운데 구멍을 유지하는 24개 볼록 구간으로 생성한다. USD 변환 당시 참조한 원본 메시의 커밋과 해시는 [원본 파일 명세](so101/provenance.json), 라이선스는 [Apache 2.0](so101/LICENSE)에서 확인할 수 있다. [원본 SO-101 모델](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101)
