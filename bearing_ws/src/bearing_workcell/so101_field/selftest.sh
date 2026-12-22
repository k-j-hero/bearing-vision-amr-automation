#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
export PYTHONDONTWRITEBYTECODE=1
python3 -m unittest -v test_lab test_contact test_sequence check_vision test_live test_preflight test_startup test_a1
printf '\n실물 장치를 열지 않고 12개 포켓 모의 검사를 마쳤습니다.\n'
