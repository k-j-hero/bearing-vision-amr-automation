#!/usr/bin/env bash
# 대본·노트 → PPT → 파일 검사 → 미리보기 이미지. 결과는 out/에만 쓴다.
set -euo pipefail
cd "$(dirname "$0")"
PPTX_SKILL="${PPTX_SKILL:-$(find -L "$HOME/.claude/skills" -type f -path '*/pptx/scripts/apply_theme.js' 2>/dev/null | head -1 | sed 's#/scripts/apply_theme.js##')}"
[ -n "$PPTX_SKILL" ] || { echo "pptx 스킬을 찾지 못했다. PPTX_SKILL=폴더 경로 를 지정한다."; exit 1; }
export PPTX_SKILL NODE_PATH="$PWD/node_modules"
[ -d node_modules ] || npm ci --silent
[ -n "${VIDEO_DIR:-}" ] || [ -d videos ] || { echo "영상이 없다. python3 extract_videos.py 발표_v5_10분.pptx 를 먼저 실행한다."; exit 1; }
mkdir -p out
python3 make_script.py
OUT=out/deck.pptx node build_deck.js
python3 "$PPTX_SKILL/scripts/office/validate.py" out/deck.pptx
FONTCONFIG_FILE="$PWD/fonts.conf" python3 "$PPTX_SKILL/scripts/office/soffice.py" --headless --convert-to pdf --outdir out out/deck.pptx >/dev/null 2>&1
rm -f out/slide-*.jpg; pdftoppm -jpeg -r 90 out/deck.pdf out/slide
echo "완료: out/deck.pptx, out/slide-*.jpg, 발표_대본_v5_연습용.docx"
