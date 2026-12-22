#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Upload and run dobot_web_ui.py inside RPi5(135) bearing_rpi_master, forwarded to 127.0.0.1:8090."""

import getpass
import os
import select
import socket
import threading
import time

import paramiko

LOCAL_SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dobot_web_ui.py")
LOCAL_PORT = 8090
REMOTE_PORT = 8090


def pipe(sock: socket.socket, chan) -> None:
    try:
        while True:
            r, _, _ = select.select([sock, chan], [], [], 1.0)
            if sock in r:
                d = sock.recv(16384)
                if not d:
                    break
                chan.sendall(d)
            if chan in r:
                d = chan.recv(16384)
                if not d:
                    break
                sock.sendall(d)
    except Exception:
        pass
    finally:
        try:
            chan.close()
        except Exception:
            pass
        try:
            sock.close()
        except Exception:
            pass


def main() -> int:
    rpi_pw = os.environ.get("RPI_PASS") or getpass.getpass("RPi5(135) SSH password: ")
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(os.environ.get("RPI_HOST", "192.168.110.135"), username=os.environ.get("RPI_USER", "ssafy"), password=rpi_pw, timeout=8)

    sftp = ssh.open_sftp()
    sftp.put(LOCAL_SCRIPT, "/tmp/dobot_web_ui.py")
    sftp.close()
    ssh.exec_command("docker cp /tmp/dobot_web_ui.py bearing_rpi_master:/ws/bearing_ws/src/bearing_logistics/scripts/dobot_web_ui.py")[1].read()
    ssh.exec_command("docker exec bearing_rpi_master pkill -f '[d]obot_web_ui.py' 2>/dev/null || true")[1].read()
    time.sleep(0.4)

    cmd = "docker exec bearing_rpi_master python3 -u /ws/bearing_ws/src/bearing_logistics/scripts/dobot_web_ui.py --port /dev/dobot --http-port 8090 --vel-pct 25 --acc-pct 25"
    _, out, err = ssh.exec_command(cmd, get_pty=False)

    def drain(s, tag):
        for ln in iter(s.readline, ""):
            print(f"[{tag}] {ln}", end="", flush=True)

    threading.Thread(target=drain, args=(out, "DOBOT"), daemon=True).start()
    threading.Thread(target=drain, args=(err, "DERR"), daemon=True).start()

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", LOCAL_PORT))
    srv.listen(32)
    print(f"TUNNEL_READY http://127.0.0.1:{LOCAL_PORT}", flush=True)
    try:
        while True:
            cli, _ = srv.accept()
            try:
                chan = ssh.get_transport().open_channel("direct-tcpip", ("127.0.0.1", REMOTE_PORT), ("127.0.0.1", 0))
            except Exception as e:
                print("FWD_ERR:", e, flush=True)
                cli.close()
                continue
            threading.Thread(target=pipe, args=(cli, chan), daemon=True).start()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ssh.exec_command("docker exec bearing_rpi_master pkill -f '[d]obot_web_ui.py' 2>/dev/null || true")[1].read()
        except Exception:
            pass
        srv.close()
        ssh.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
