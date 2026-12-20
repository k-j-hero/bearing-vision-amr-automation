# Jetson Orin Nano Edge AI 구성 보관함 (`jetson_edge/`)

> 실물 Jetson Orin Nano (`192.168.55.1`, `~/part-a-20261212`)의 실행 스크립트·환경 스냅샷·모델 체크섬을 Git에 함께 보관하는 폴더입니다.
> 파트 A 원본 패키지(`bearing_ws/src/bearing_workcell/`) 및 동결 인터페이스(`bearing_interfaces/`)는 수정하지 않습니다.

## 1. 하드웨어 · 런타임 스펙 ([DEVICE_INFO.txt](DEVICE_INFO.txt))
* **기기 / L4T**: Jetson Orin Nano (`aarch64`, L4T `R36.4.4`, Kernel `5.15.148-tegra`)
* **OS / ROS / Python**: Ubuntu 22.04 / ROS 2 Humble / Python `3.10.12`
* **PyTorch / CUDA**: `torch 2.5.0a0+872d972e41.nv24.08`, `cuda=True (Orin)`, `tensorrt 10.3.0`, `ultralytics 8.3.161`
* **USB-C RNDIS 네트워크**: Jetson `192.168.55.1` (`l4tbr0`) ↔ 노트북 `192.168.55.100`

## 2. 보관 파일 목록
| 파일 | 용도 |
| :--- | :--- |
| `jetson.bash` | ROS 2 Humble + `bearing_ws` + `.venv-vision` + CycloneDDS 환경 활성화 |
| `vision.bash` | 오프라인 YOLO/CUDA 라이브러리 경로 및 `.venv-vision` 격리 설정 |
| `models/SHA256SUMS` | `sim-mark-v1.pt` / `yolo11n-coco.pt` 무결성 검증용 SHA-256 매니페스트 |
| `setup/install-ros.sh` | ROS 2 Humble ARM64 오프라인 설치 스크립트 |
| `setup/install-local.sh` | Jetson 로컬 패키지 설치 스크립트 |
| `setup/packages-only.sh` | 의존 패키지 목록 설치 스크립트 |
| `setup/vision_requirements.txt` | `.venv-vision` 전체 `pip freeze` 스냅샷 |
| `DEVICE_INFO.txt` | L4T / CUDA / 디스크 / 네트워크 실측 스냅샷 |

> **모델 가중치(`.pt`) 미포함 사유**: 저장소 `.gitignore` 및 `.github/workflows/pr_guard.yml` 정책에 따라 `*.pt` / `*.onnx` / `*.engine` 바이너리와 `.venv-vision/`, `logs/`, `build/`, `install/`은 Git에 포함하지 않습니다. 가중치는 Jetson `~/part-a-20261212/models/` 또는 팀 외장 SSD에서 복원 후 `sha256sum -c models/SHA256SUMS`로 검증하세요.

## 3. 실물 Jetson GPU HIL 실행 방법 (Gazebo ↔ Jetson)
1. **Jetson (`192.168.55.1`)**:
   ```bash
   cd ~/part-a-20261212
   source jetson.bash
   python -m bearing_workcell.jetson --serve-sim --record
   ```
2. **노트북 (`192.168.55.100`)**:
   ```bash
   # 터미널 1: USB-C CycloneDDS 중계 브리지
   python3 bearing_ws/src/bearing_logistics/scripts/jetson_hil_bridge.py

   # 터미널 2: 단일 Gazebo 풀 공정 + Jetson 추론 연동
   ros2 launch bearing_logistics gazebo_full_process_demo.launch.py \
     gui:=true auto_start:=true use_jetson_inspect:=true
   ```
*(비밀번호·API 키 등 자격증명은 이 폴더와 Git에 절대 저장하지 않습니다.)*
