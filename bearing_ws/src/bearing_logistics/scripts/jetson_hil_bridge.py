#!/usr/bin/env python3
"""USB-C CycloneDDS Bridge between Local Gazebo (ROS_LOCALHOST_ONLY=1) and Jetson Orin Nano GPU.

Architecture (keeps Gazebo/Dobot/SO-101/TB3/MES isolated on loopback while relaying ONLY
the Overhead D435i compressed stream and `/cell/inspect` RPC over USB-C 192.168.55.100 <-> .1):
  - `local` worker (ROS_LOCALHOST_ONLY=1): subscribes `/d435i/color/{image_raw,camera_info}`,
    encodes 640x360 JPEG, serves `/jetson_hil/inspect` (`bearing_interfaces/srv/InspectPart`).
  - `usb` worker (ROS_LOCALHOST_ONLY=0, node name `part_a_usb_camera` required by Jetson
    `check_source()`): publishes `/camera/color/{image_raw/compressed,camera_info}` and calls
    the real Jetson `jetson_sim_vision` `/cell/inspect` service running `sim-mark-v1.pt` on CUDA.
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from typing import Optional

MSG_FRAME = 1
MSG_INSPECT_REQ = 2
MSG_INSPECT_RESP = 3

BRIDGE_HOST = "127.0.0.1"
BRIDGE_PORT = 5035


def _send_packet(sock: socket.socket, kind: int, payload: bytes, lock: threading.Lock) -> None:
    header = struct.pack("!BI", kind, len(payload))
    with lock:
        sock.sendall(header + payload)


def _recv_exact(sock: socket.socket, n: int) -> Optional[bytes]:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def _recv_packet(sock: socket.socket) -> Optional[tuple[int, bytes]]:
    hdr = _recv_exact(sock, 5)
    if hdr is None:
        return None
    kind, length = struct.unpack("!BI", hdr)
    payload = _recv_exact(sock, length) if length > 0 else b""
    if payload is None:
        return None
    return kind, payload


def _run_usb_worker(pc_ip: str, jetson_ip: str, domain_id: int, port: int) -> None:
    profile = (
        "<CycloneDDS><Domain><General><Interfaces>"
        f'<NetworkInterface address="{pc_ip}"/>'
        "</Interfaces><AllowMulticast>false</AllowMulticast></General>"
        "<Discovery><ParticipantIndex>20</ParticipantIndex>"
        "<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex><Peers>"
        f'<Peer address="{jetson_ip}"/>'
        "</Peers></Discovery></Domain></CycloneDDS>"
    )
    os.environ["ROS_LOCALHOST_ONLY"] = "0"
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    os.environ["CYCLONEDDS_URI"] = profile

    import rclpy
    from bearing_interfaces.srv import InspectPart
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, CompressedImage

    rclpy.init()
    # Exact node name checked by Part A Jetson check_source()
    node = rclpy.create_node("part_a_usb_camera")
    cb = ReentrantCallbackGroup()
    img_pub = node.create_publisher(CompressedImage, "/camera/color/image_raw/compressed", qos_profile_sensor_data)
    info_pub = node.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
    cli = node.create_client(InspectPart, "/cell/inspect", callback_group=cb)

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    node.get_logger().info(
        f"[JETSON_HIL_USB] part_a_usb_camera online ({pc_ip} -> {jetson_ip}, domain={domain_id})"
    )

    last_stamp_ns = 0
    try:
        while rclpy.ok():
            try:
                sock = socket.create_connection((BRIDGE_HOST, port), timeout=5.0)
                sock.settimeout(None)
            except OSError:
                time.sleep(0.3)
                continue
            send_lock = threading.Lock()
            try:
                while rclpy.ok():
                    pkt = _recv_packet(sock)
                    if pkt is None:
                        break
                    kind, payload = pkt
                    if kind == MSG_FRAME:
                        meta_len, img_len = struct.unpack("!II", payload[:8])
                        info = deserialize_message(payload[8: 8 + meta_len], CameraInfo)
                        frame = deserialize_message(payload[8 + meta_len: 8 + meta_len + img_len], CompressedImage)
                        now_ns = time.time_ns()
                        stamp_ns = max(now_ns, last_stamp_ns + 1)
                        last_stamp_ns = stamp_ns
                        info.header.stamp.sec = int(stamp_ns // 1_000_000_000)
                        info.header.stamp.nanosec = int(stamp_ns % 1_000_000_000)
                        info.header.frame_id = "camera_d435i_optical_frame"
                        frame.header = info.header
                        img_pub.publish(frame)
                        info_pub.publish(info)
                    elif kind == MSG_INSPECT_REQ:
                        req_obj = json.loads(payload.decode("utf-8"))
                        def _handle_req(rid: int, trig: bool) -> None:
                            resp = {
                                "req_id": rid,
                                "part_type": "UNKNOWN",
                                "verdict": "NG",
                                "glare_pixel_ratio": 0.0,
                                "pick_x_m": 0.0,
                                "pick_y_m": 0.0,
                                "pick_z_m": 0.0,
                                "step_ms": 0,
                                "fail_code": "COM_TIMEOUT",
                            }
                            if cli.wait_for_service(timeout_sec=2.0):
                                req = InspectPart.Request()
                                req.trigger = bool(trig)
                                done = threading.Event()
                                fut = cli.call_async(req)
                                fut.add_done_callback(lambda _: done.set())
                                if done.wait(timeout=3.5):
                                    r = fut.result()
                                    resp.update(
                                        part_type=str(r.part_type),
                                        verdict=str(r.verdict),
                                        glare_pixel_ratio=float(r.glare_pixel_ratio),
                                        pick_x_m=float(r.pick_x_m),
                                        pick_y_m=float(r.pick_y_m),
                                        pick_z_m=float(r.pick_z_m),
                                        step_ms=int(r.step_ms),
                                        fail_code=str(r.fail_code),
                                    )
                            try:
                                _send_packet(sock, MSG_INSPECT_RESP, json.dumps(resp).encode("utf-8"), send_lock)
                            except OSError:
                                pass
                        threading.Thread(
                            target=_handle_req,
                            args=(int(req_obj["req_id"]), bool(req_obj.get("trigger", True))),
                            daemon=True,
                        ).start()
            finally:
                try:
                    sock.close()
                except OSError:
                    pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _run_local_worker(domain_id: int, port: int) -> None:
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)

    import cv2
    import numpy as np
    import rclpy
    from bearing_interfaces.srv import InspectPart
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image

    rclpy.init()
    node = rclpy.create_node("jetson_hil_local_bridge")
    cb = ReentrantCallbackGroup()

    srv_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv_sock.bind((BRIDGE_HOST, port))
    srv_sock.listen(1)

    state_lock = threading.Lock()
    conn_holder: list[Optional[socket.socket]] = [None]
    send_lock = threading.Lock()
    pending: dict[int, tuple[threading.Event, dict]] = {}
    req_seq = [0]
    latest_info: list[Optional[CameraInfo]] = [None]

    def _accept_loop() -> None:
        while rclpy.ok():
            try:
                conn, _ = srv_sock.accept()
            except OSError:
                break
            with state_lock:
                if conn_holder[0] is not None:
                    try:
                        conn_holder[0].close()
                    except OSError:
                        pass
                conn_holder[0] = conn
            node.get_logger().info("[JETSON_HIL_LOCAL] USB worker connected")
            try:
                while rclpy.ok():
                    pkt = _recv_packet(conn)
                    if pkt is None:
                        break
                    kind, payload = pkt
                    if kind == MSG_INSPECT_RESP:
                        data = json.loads(payload.decode("utf-8"))
                        rid = int(data.get("req_id", -1))
                        with state_lock:
                            entry = pending.pop(rid, None)
                        if entry is not None:
                            ev, box = entry
                            box.update(data)
                            ev.set()
            finally:
                with state_lock:
                    if conn_holder[0] is conn:
                        conn_holder[0] = None
                    for ev, _ in pending.values():
                        ev.set()
                    pending.clear()
                try:
                    conn.close()
                except OSError:
                    pass

    threading.Thread(target=_accept_loop, daemon=True).start()

    sensor_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)

    def _on_info(msg: CameraInfo) -> None:
        with state_lock:
            latest_info[0] = msg

    def _on_image(msg: Image) -> None:
        with state_lock:
            conn = conn_holder[0]
            info = latest_info[0]
        if conn is None or info is None or msg.encoding.lower() != "rgb8":
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if arr.size != msg.width * msg.height * 3:
            return
        rgb = arr.reshape((msg.height, msg.width, 3))
        if (msg.width, msg.height) != (640, 360):
            rgb = cv2.resize(rgb, (640, 360), interpolation=cv2.INTER_AREA)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        if not ok:
            return
        cmsg = CompressedImage()
        cmsg.format = "jpeg"
        cmsg.data = jpg.tobytes()

        info_copy = CameraInfo()
        info_copy.width = 640
        info_copy.height = 360
        info_copy.distortion_model = info.distortion_model
        info_copy.d = list(info.d)
        k = list(info.k)
        sx, sy = 640.0 / float(info.width), 360.0 / float(info.height)
        k[0] *= sx; k[2] *= sx; k[4] *= sy; k[5] *= sy
        info_copy.k = k
        info_copy.r = list(info.r)
        p = list(info.p)
        p[0] *= sx; p[2] *= sx; p[5] *= sy; p[6] *= sy
        info_copy.p = p

        meta_b = serialize_message(info_copy)
        img_b = serialize_message(cmsg)
        payload = struct.pack("!II", len(meta_b), len(img_b)) + meta_b + img_b
        try:
            _send_packet(conn, MSG_FRAME, payload, send_lock)
        except OSError:
            pass

    def _handle_inspect(request, response):
        with state_lock:
            conn = conn_holder[0]
            req_seq[0] += 1
            rid = req_seq[0]
            ev = threading.Event()
            box: dict = {}
            if conn is not None:
                pending[rid] = (ev, box)
        if conn is None:
            response.part_type = "UNKNOWN"
            response.verdict = "NG"
            response.fail_code = "COM_TIMEOUT"
            return response
        try:
            _send_packet(
                conn,
                MSG_INSPECT_REQ,
                json.dumps({"req_id": rid, "trigger": bool(request.trigger)}).encode("utf-8"),
                send_lock,
            )
        except OSError:
            with state_lock:
                pending.pop(rid, None)
            response.fail_code = "COM_TIMEOUT"
            return response

        if not ev.wait(timeout=4.0) or not box:
            with state_lock:
                pending.pop(rid, None)
            response.part_type = "UNKNOWN"
            response.verdict = "NG"
            response.fail_code = "COM_TIMEOUT"
            return response

        response.part_type = str(box.get("part_type", "UNKNOWN"))
        response.verdict = str(box.get("verdict", "NG"))
        response.glare_pixel_ratio = float(box.get("glare_pixel_ratio", 0.0))
        response.pick_x_m = float(box.get("pick_x_m", 0.0))
        response.pick_y_m = float(box.get("pick_y_m", 0.0))
        response.pick_z_m = float(box.get("pick_z_m", 0.0))
        response.step_ms = int(box.get("step_ms", 0))
        response.fail_code = str(box.get("fail_code", "COM_TIMEOUT"))
        node.get_logger().info(
            f"[JETSON_HIL_GPU] /jetson_hil/inspect -> {response.part_type}/{response.verdict} "
            f"glare={response.glare_pixel_ratio:.3f} step={response.step_ms}ms fail={response.fail_code}"
        )
        return response

    node.create_subscription(CameraInfo, "/d435i/color/camera_info", _on_info, sensor_qos, callback_group=cb)
    node.create_subscription(Image, "/d435i/color/image_raw", _on_image, sensor_qos, callback_group=cb)
    node.create_service(InspectPart, "/jetson_hil/inspect", _handle_inspect, callback_group=cb)
    node.get_logger().info(f"[JETSON_HIL_LOCAL] ready on /jetson_hil/inspect (loopback :{port})")

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        srv_sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description="Laptop <-> Jetson Orin Nano USB-C HIL Bridge")
    parser.add_argument("--role", choices=("both", "local", "usb"), default="both")
    parser.add_argument("--pc-ip", default="192.168.55.100")
    parser.add_argument("--jetson-ip", default="192.168.55.1")
    parser.add_argument("--domain-id", type=int, default=42)
    parser.add_argument("--port", type=int, default=BRIDGE_PORT)
    args = parser.parse_args()

    if args.role == "local":
        _run_local_worker(args.domain_id, args.port)
        return
    if args.role == "usb":
        _run_usb_worker(args.pc_ip, args.jetson_ip, args.domain_id, args.port)
        return

    p_local = subprocess.Popen([
        sys.executable, __file__, "--role", "local",
        "--domain-id", str(args.domain_id), "--port", str(args.port),
    ])
    time.sleep(0.6)
    p_usb = subprocess.Popen([
        sys.executable, __file__, "--role", "usb",
        "--pc-ip", args.pc_ip, "--jetson-ip", args.jetson_ip,
        "--domain-id", str(args.domain_id), "--port", str(args.port),
    ])
    try:
        while p_local.poll() is None and p_usb.poll() is None:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        for p in (p_usb, p_local):
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    p.kill()


if __name__ == "__main__":
    main()
