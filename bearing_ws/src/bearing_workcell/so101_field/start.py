"""Ubuntu startup. Without --run this stops before any goal command."""

import argparse
import json
import sys
import time
from pathlib import Path


def diagnose(folder, reason=None):
    from preflight import run

    report = run(folder, online=True)
    if reason is not None:
        report.block("startup", str(reason) or type(reason).__name__)
    code = report.finish()
    try:
        from field_config import DEV_DIR

        DEV_DIR.mkdir(parents=True, exist_ok=True)
        out = DEV_DIR / ("so101-check-" + str(time.time_ns()) + ".json")
        with out.open("x", encoding="utf8") as f:
            json.dump(report.rows, f, indent=2, ensure_ascii=False)
        print("진단 저장", out)
    except (OSError, ImportError, ValueError) as e:
        print("진단 파일 저장 실패", e, file=sys.stderr)
    return code


def main(default_offline=False, argv=None):
    ap = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    ap.add_argument(
        "folder", type=Path, nargs="?", default=Path(__file__).resolve().parent / "cell"
    )
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--inspect", action="store_true", help="independent device checks")
    mode.add_argument(
        "--rehearse", action="store_true", help="check up to first write without moving"
    )
    mode.add_argument("--run", action="store_true", help="physical motion after local confirmation")
    args = ap.parse_args(argv)
    folder = args.folder.resolve()
    offline = default_offline and not any((args.run, args.inspect, args.rehearse))
    print("현장 폴더", folder)
    if args.inspect:
        return diagnose(folder)
    try:
        import automatic

        loaded = automatic.load_cell(folder)
    except Exception as exc:
        if offline:
            print("설정 검사 실패", exc, file=sys.stderr)
            return 2
        print("자동 운전 준비 미완료. 연결 상태와 누락 자료를 확인합니다.")
        if not (folder / "cell.json").is_file():
            print("기존 현장 폴더가 있으면 python3 start.py /경로/cell 로 지정하세요.")
        diagnose(folder, exc)
        return 2
    if offline:
        print("12개 경로와 설정 검사 완료. 장치 확인은 미실시.")
        return 0
    try:
        print("모터 명령 전 실제 시작 조건 검사 중", flush=True)
        automatic.session(folder, loaded, run=args.run)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print("중단", str(exc) or type(exc).__name__, file=sys.stderr)
        if args.run:
            print("마지막 목표와 토크가 유지될 수 있습니다.", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
