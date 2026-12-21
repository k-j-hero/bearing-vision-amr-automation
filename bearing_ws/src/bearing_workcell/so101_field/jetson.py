"""Read Jetson GPIO status over one verified SSH session. Never control a motor."""

import argparse
import json
import os
import select
import shlex
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from pathlib import Path

from field_config import JETSON_IP
from jetson_reader import config_candidates
from relay import PermitLine

HOST = "ssafy@" + JETSON_IP
VENV = "/home/ssafy/part-a-20261212/.venv-vision/bin/python"
TTL = 0.12


def command(mode, line=None):
    script = Path(__file__).with_name("jetson_reader.py").read_text(encoding="utf8")
    args = [mode]
    if line:
        args.extend([line.chip, str(line.offset), str(line.active_level)])
    remote = (
        "py="
        + shlex.quote(VENV)
        + '; test -x "$py" || py=/usr/bin/python3; exec "$py" -B -u -c '
        + shlex.quote(script)
        + " "
        + shlex.join(args)
    )
    return [
        "ssh",
        "-T",
        "-oBatchMode=yes",
        "-oStrictHostKeyChecking=yes",
        "-oForwardAgent=no",
        "-oClearAllForwardings=yes",
        "-oConnectTimeout=4",
        HOST,
        remote,
    ]


def receive(proc, deadline):
    data = b""
    while len(data) < 32:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([proc.stdout], [], [], remaining)[0]:
            raise TimeoutError("Jetson 방호 신호 지연")
        b = os.read(proc.stdout.fileno(), 1)
        if not b or proc.poll() is not None:
            raise ConnectionError("Jetson 방호 연결 종료")
        if b == b"\n":
            if data == b"STOP":
                raise ValueError("Jetson 방호 입력 비활성 또는 감시 지연")
            return data
        data += b
    raise ValueError("Jetson 응답 형식 오류")


@contextmanager
def monitor(line):
    proc = subprocess.Popen(
        command("monitor", line), stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0
    )
    done = threading.Event()
    available = threading.Event()
    last = 0.0
    fault = []
    thread = None

    def poll():
        nonlocal last
        seq = 0
        try:
            while not done.is_set():
                seq += 1
                token = str(seq).encode()
                start = time.monotonic()
                if last and start - last >= TTL:
                    raise TimeoutError("Jetson 상태 만료")
                proc.stdin.write(token + b"\n")
                if receive(proc, start + TTL) != b"OK " + token:
                    raise ValueError("Jetson 응답 순서 오류")
                now = time.monotonic()
                if now - start >= TTL or (last and now - last >= TTL):
                    raise TimeoutError("Jetson 상태 만료")
                last = start
                available.set()
                if done.wait(0.015):
                    return
        except Exception as e:
            fault.append(str(e))
        finally:
            done.set()
            available.set()

    def active():
        if done.is_set() or proc.poll() is not None or time.monotonic() - last >= TTL:
            done.set()
            return False
        return True

    try:
        if receive(proc, time.monotonic() + 7) != b"READY":
            raise ValueError("Jetson 프로그램 확인 실패")
        thread = threading.Thread(target=poll, daemon=True)
        thread.start()
        if not available.wait(0.5) or not active():
            raise ValueError(fault[0] if fault else "Jetson 방호 입력 응답 없음")
        yield active
    finally:
        done.set()
        if thread:
            thread.join(0.3)
        proc.stdin.close()
        try:
            proc.wait(0.5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        proc.stdout.close()


def show(name, items):
    valid = [item for item in items if item["line"]]
    print(name, "설정 파일", len(items), "개, 값이 있는 후보", len(valid), "개")
    for item in valid:
        print(item["file"], *item["line"])
    print("후보는 자동 적용하지 않습니다.")


def discover():
    h = Path.home()
    show(
        "노트북",
        list(
            config_candidates(
                [
                    Path.cwd(),
                    h / "Downloads/Ubuntu_setting",
                    h / "projects/bearing-part-a-20261212/logs/dev",
                    h / "part-a-20261212/logs/dev",
                ]
            )
        ),
    )
    result = subprocess.run(
        command("find"), capture_output=True, text=True, timeout=20, check=False
    )
    if result.returncode:
        print(result.stderr[-500:], file=sys.stderr)
        raise ConnectionError("Jetson SSH 연결과 기존 호스트 키, 인증 환경을 확인하세요.")
    data = json.loads(result.stdout)
    print("Jetson", HOST, data["python"], data["chips"], data["gpiod"])
    show("Jetson", data["files"])


def watch(line):
    print("확인된 상태 출력만 관측합니다. 모터 명령 없음. 30초 후 종료합니다.")
    start = time.monotonic()
    prev = None
    count = 0
    with subprocess.Popen(command("watch", line), stdout=subprocess.PIPE, bufsize=0) as p:
        try:
            while count < 300:
                data = receive(p, time.monotonic() + (7 if count == 0 else 0.8))
                if data not in (b"0", b"1"):
                    raise ValueError("잘못된 입력값")
                value = int(data)
                if value != prev:
                    print(
                        round(time.monotonic() - start, 2),
                        "초 GPIO",
                        value,
                        "허용 레벨" if value == line.active_level else "정지 레벨",
                        flush=True,
                    )
                prev = value
                count += 1
        finally:
            if p.poll() is None:
                p.terminate()
    print("관측 종료. 실제 정지 성능과 배선은 별도 검증이 필요합니다.")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--watch", nargs=3, metavar=("CHIP", "OFFSET", "ACTIVE"))
    args = ap.parse_args()
    if not args.watch:
        return discover()
    chip, n, level = args.watch
    watch(PermitLine(chip, int(n), int(level)))


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as e:
        print("중단", e, file=sys.stderr)
        sys.exit(2)
