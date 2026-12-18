#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

if [[ ! -d "$HOME/.venvs/bearing-mes" ]]; then
  echo "Missing ~/.venvs/bearing-mes. Run uv venv setup first." >&2
  exit 1
fi

if [[ ! -f "mes_app/frontend/dist/index.html" ]]; then
  echo "[run_dev_e2e] Building Vue frontend dist/..."
  (cd mes_app/frontend && npm run build)
fi

if command -v docker >/dev/null 2>&1; then
  if docker ps >/dev/null 2>&1; then
    docker compose -f mes_app/docker-compose.yml up -d
  else
    sudo docker compose -f mes_app/docker-compose.yml up -d
  fi
fi

# ROS 2 setup scripts may reference unset env vars cleanly only with nounset off temporarily.
set +u
source /opt/ros/humble/setup.bash
source bearing_ws/install/setup.bash
set -u

export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export PYTHONNOUSERSITE=1

SESSION_LOG="logs/dev/e2e_session_$(date +%Y%m%d_%H%M%S)"
TMP_CFG="/tmp/bearing_mes_e2e_cfg_$$.yaml"
python3 - <<PY
import yaml
cfg = yaml.safe_load(open("bearing_ws/src/bearing_interfaces/config/config.yaml", encoding="utf-8"))
cfg["system"]["mode"] = "mock"
cfg["system"]["exp_tag"] = "dev_test"
cfg["system"]["log_dir"] = "$SESSION_LOG"
cfg["network"]["mes_api_url"] = "http://127.0.0.1:8000"
cfg["network"]["rpi_bridge_url"] = "http://127.0.0.1:8081"
yaml.safe_dump(cfg, open("$TMP_CFG", "w", encoding="utf-8"), sort_keys=False)
PY

mkdir -p "$SESSION_LOG"
PIDS=()
NAMES=(mes_api twist_mux dobot_handover precision_dock orchestrator mes_bridge log_shipper)
LOGS=(
  /tmp/bearing_mes_api.log
  /tmp/bearing_mes_mux.log
  /tmp/bearing_mes_dobot.log
  /tmp/bearing_mes_dock.log
  /tmp/bearing_mes_orch.log
  /tmp/bearing_mes_bridge.log
  /tmp/bearing_mes_shipper.log
)
cleanup() {
  echo ""
  echo "[run_dev_e2e] Shutting down all MES & OT processes..."
  for p in "${PIDS[@]}"; do
    kill "$p" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  rm -f "$TMP_CFG"
}
trap cleanup EXIT INT TERM

(
  cd mes_app/backend
  env -u PYTHONPATH \
    DATABASE_URL="postgresql+asyncpg://bearing:bearing_dev_pw@127.0.0.1:5432/bearing_mes" \
    RPI_BRIDGE_URL="http://127.0.0.1:8081" \
    "$HOME/.venvs/bearing-mes/bin/uvicorn" app.main:app --host 127.0.0.1 --port 8000
) > /tmp/bearing_mes_api.log 2>&1 &
PIDS+=($!)

ros2 run bearing_logistics twist_mux_node.py --ros-args -p config_path:="$TMP_CFG" > /tmp/bearing_mes_mux.log 2>&1 &
PIDS+=($!)
ros2 run bearing_logistics dobot_handover_node.py --ros-args -p mode:=mock -p config_path:="$TMP_CFG" > /tmp/bearing_mes_dobot.log 2>&1 &
PIDS+=($!)
ros2 run bearing_logistics precision_dock_node.py --ros-args -p mode:=mock -p config_path:="$TMP_CFG" > /tmp/bearing_mes_dock.log 2>&1 &
PIDS+=($!)
ros2 run bearing_logistics orchestrator_node.py --ros-args -p mode:=mock -p mock_step_delay_ms:=350 -p config_path:="$TMP_CFG" > /tmp/bearing_mes_orch.log 2>&1 &
PIDS+=($!)
ros2 run bearing_logistics mes_bridge_node.py --ros-args -p config_path:="$TMP_CFG" -p bind_host:=127.0.0.1 -p bind_port:=8081 -p mes_api_url:=http://127.0.0.1:8000 > /tmp/bearing_mes_bridge.log 2>&1 &
PIDS+=($!)
ros2 run bearing_logistics log_shipper_node.py --config "$TMP_CFG" --poll-interval-s 0.8 > /tmp/bearing_mes_shipper.log 2>&1 &
PIDS+=($!)

sleep 2
for i in "${!PIDS[@]}"; do
  if ! kill -0 "${PIDS[$i]}" 2>/dev/null; then
    echo "[ERROR] ${NAMES[$i]} 프로세스가 종료되었습니다. 로그(${LOGS[$i]}):" >&2
    cat "${LOGS[$i]}" >&2 || true
    exit 1
  fi
done

echo "=================================================================="
echo "  MES + OT E2E 스택이 정상 실행 중입니다! (7/7 프로세스 활성)"
echo "  브라우저 열기: http://127.0.0.1:8000"
echo "  세션 Edge 로그: $SESSION_LOG"
echo "  노드 로그: /tmp/bearing_mes_*.log (종료: Ctrl+C)"
echo "=================================================================="
wait
