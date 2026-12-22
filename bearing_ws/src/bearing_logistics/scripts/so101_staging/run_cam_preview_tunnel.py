#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Start Jetson cam_preview_server.py and forward laptop 127.0.0.1:8088 -> 135 -> Jetson 127.0.0.1:8088."""
import getpass, os, select, socket, threading, time
import paramiko

LOCAL_SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cam_preview_server.py")
LOCAL_PORT = 8088
REMOTE_PORT = 8088

def pipe(sock: socket.socket, chan) -> None:
    try:
        while True:
            r, _, _ = select.select([sock, chan], [], [], 1.0)
            if sock in r:
                data = sock.recv(16384)
                if not data:
                    break
                chan.sendall(data)
            if chan in r:
                data = chan.recv(16384)
                if not data:
                    break
                sock.sendall(data)
    except Exception:
        pass
    finally:
        try: chan.close()
        except Exception: pass
        try: sock.close()
        except Exception: pass

def main() -> int:
    jump = paramiko.SSHClient()
    jump.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    rpi_pw = os.environ.get("RPI_PASS") or getpass.getpass("RPi5(135) SSH password: ")
    jump.connect(os.environ.get("RPI_HOST", "192.168.110.135"), username=os.environ.get("RPI_USER", "ssafy"), password=rpi_pw, timeout=8)
    jchan = jump.get_transport().open_channel("direct-tcpip", ("192.168.55.1", 22), ("127.0.0.1", 0))
    jetson = paramiko.SSHClient()
    jetson.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    jt_pw = os.environ.get("JETSON_PASS") or rpi_pw
    jetson.connect(os.environ.get("JETSON_HOST", "192.168.55.1"), username=os.environ.get("JETSON_USER", "ssafy"), password=jt_pw, sock=jchan, timeout=10)

    sftp = jetson.open_sftp()
    rem = "/home/ssafy/so101_staging/20261222/cam_preview_server.py"
    sftp.put(LOCAL_SCRIPT, rem)
    sftp.chmod(rem, 0o755)
    sftp.close()

    # Kill any previous instance and launch fresh
    jetson.exec_command("pkill -f '[c]am_preview_server.py' 2>/dev/null || true")[1].read()
    time.sleep(0.3)
    cmd = "bash -lc 'source ~/part-a-20261212/vision.bash && exec python -u ~/so101_staging/20261222/cam_preview_server.py'"
    _, out, err = jetson.exec_command(cmd, get_pty=False)

    def drain(stream, tag):
        for line in iter(stream.readline, ""):
            print(f"[{tag}] {line}", end="", flush=True)

    threading.Thread(target=drain, args=(out, "JETSON"), daemon=True).start()
    threading.Thread(target=drain, args=(err, "JERR"), daemon=True).start()

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", LOCAL_PORT))
    srv.listen(32)
    print(f"TUNNEL_READY http://127.0.0.1:{LOCAL_PORT}", flush=True)

    try:
        while True:
            client, _ = srv.accept()
            try:
                rchan = jetson.get_transport().open_channel("direct-tcpip", ("127.0.0.1", REMOTE_PORT), ("127.0.0.1", 0))
            except Exception as e:
                print("FWD_ERR:", e, flush=True)
                client.close()
                continue
            threading.Thread(target=pipe, args=(client, rchan), daemon=True).start()
    except KeyboardInterrupt:
        pass
    finally:
        try: jetson.exec_command("pkill -f '[c]am_preview_server.py' 2>/dev/null || true")[1].read()
        except Exception: pass
        srv.close()
        jetson.close()
        jump.close()
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
