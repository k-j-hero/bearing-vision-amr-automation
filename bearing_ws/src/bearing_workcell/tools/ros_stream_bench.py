"""Measure uncompressed Image transport on the laptop's loopback DDS interface.

Run from the repository root after sourcing .vscode/part-a.bash. Each reader
runs in a separate process from its writer. No inspection or robot endpoints.
"""
import argparse
from array import array
from datetime import datetime, timezone
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import platform
import resource
import time
import uuid

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from bearing_workcell.evidence import dev_path, dump


def percentiles(numbers):
    if not numbers:
        return None
    return dict(zip(("p50", "p95", "p99", "max"),
                    (float(x) for x in np.percentile(numbers, [50, 95, 99, 100]))))


def make_images(source):
    frames = []
    paths = [Path(line) for line in source.read_text().splitlines()
             if line.startswith("logs/dev/bench-") and line.endswith(".png")]
    if len(set(paths)) != 4:
        raise ValueError("Expected a manifest of four distinct Gazebo frames")
    for path in paths:
        frame = cv2.imread(str(path))
        if frame is None or frame.shape != (720, 1280, 3):
            raise ValueError(f"Expected 1280x720 BGR capture: {path}")
        frames.append(message(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB), "rgb8"))
    depth = np.tile(np.arange(848, dtype="<u2") + 450, (480, 1))
    return frames, message(depth, "16UC1"), {
        str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}


def message(pixels, encoding):
    height, width = pixels.shape[:2]
    msg = Image(width=width, height=height, encoding=encoding,
                is_bigendian=0, step=pixels.strides[0])
    msg.header.frame_id = "simulated_camera_optical_frame"
    msg.data = array("B", pixels.tobytes())
    return msg


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def receive(prefix, channels, ready, done, result):
    rclpy.init()
    node = rclpy.create_node("reader", namespace=prefix, enable_rosout=False)
    metadata = {key: [] for key in channels}

    def callback(channel, msg):
        metadata[channel].append([stamp_ns(msg), time.monotonic_ns(), len(msg.data)])

    for channel in channels:
        node.create_subscription(Image, channel, lambda msg, key=channel: callback(key, msg),
                                 qos_profile_sensor_data)
    begin_cpu = time.process_time()
    ready.set()
    try:
        while not done.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
        end = time.monotonic() + .6
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        result.send((metadata, time.process_time() - begin_cpu,
                     resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))
    finally:
        result.close()
        node.destroy_node()
        rclpy.shutdown()


def compare(sent, received, data_bytes, duration):
    received_stamps = {row[0] for row in received}
    duplicate = len(received) - len(received_stamps)
    if not received_stamps <= set(sent) or any(b != data_bytes or now < stamp
                                               for stamp, now, b in received):
        raise RuntimeError("Unexpected source, payload size, or timestamp")
    elapsed_ms = [(now - stamp) / 1e6 for stamp, now, size in received]
    return dict(sent=len(sent), unique_received=len(received_stamps), duplicates=duplicate,
                lost_after_publish=len(sent) - len(received_stamps), frame_bytes=data_bytes,
                send_hz=len(sent)/duration, received_hz=len(received_stamps)/duration,
                dropped_percent=(1-len(received_stamps)/len(sent))*100,
                latency_ms=percentiles(elapsed_ms),
                sent_app_MBps=len(sent)*data_bytes/duration/1e6,
                received_app_MBps=len(received_stamps)*data_bytes/duration/1e6)


def run_case(frames, depth, combo, seconds, fps):
    channels = ["rgb", "depth"] if combo else ["rgb"]
    ctx = mp.get_context("spawn")
    ready = ctx.Event()
    done = ctx.Event()
    reader, writer = ctx.Pipe(duplex=False)
    prefix = "/part_a_raw_benchmark/run_" + uuid.uuid4().hex[:10]
    process = ctx.Process(target=receive, args=(prefix, channels, ready, done, writer))
    process.start()
    writer.close()
    rclpy.init()
    node = rclpy.create_node("writer", namespace=prefix, enable_rosout=False)
    publishers = {key: node.create_publisher(Image, key, qos_profile_sensor_data)
                  for key in channels}
    try:
        deadline = time.monotonic() + 10
        while not ready.is_set() or any(p.get_subscription_count() != 1 for p in publishers.values()):
            if time.monotonic() >= deadline or not process.is_alive():
                raise RuntimeError("DDS endpoints did not match")
            time.sleep(.05)
        publish_stamps = []
        emit_ms = []
        tick = 0
        total_ticks = int(seconds*fps)
        period_ns = round(1e9/fps)
        first = time.monotonic_ns()
        cpu_start = time.process_time()
        while tick < total_ticks:
            target = first + tick*period_ns
            remaining = (target-time.monotonic_ns())/1e9
            if remaining > 0:
                time.sleep(remaining)
            start = time.monotonic_ns()
            tick = max(tick, (start-first)//period_ns)
            if tick >= total_ticks:
                break
            sec, ns = divmod(start, 1_000_000_000)
            rgb = frames[tick % len(frames)]
            for key in channels:
                image = rgb if key == "rgb" else depth
                image.header.stamp.sec = sec
                image.header.stamp.nanosec = ns
                publishers[key].publish(image)
            publish_stamps.append(start)
            emit_ms.append((time.monotonic_ns()-start)/1e6)
            tick += 1
        rest = seconds - (time.monotonic_ns()-first)/1e9
        if rest > 0:
            time.sleep(rest)
        duration = (time.monotonic_ns()-first)/1e9
        cpu = time.process_time() - cpu_start
        done.set()
        if not reader.poll(5):
            raise RuntimeError("Reader failed to finish")
        received, reader_cpu, rss = reader.recv()
        report = dict(target_hz=fps, elapsed_s=duration, target_frames_per_channel=total_ticks,
                      missed_source_ticks=total_ticks-len(publish_stamps),
                      publish_calls_ms=percentiles(emit_ms), writer_cpu_s=cpu, reader_cpu_s=reader_cpu,
                      reader_maxrss_kib=rss, writer_maxrss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        for key in channels:
            payload = len(frames[0].data) if key == "rgb" else len(depth.data)
            report[key] = compare(publish_stamps, received[key], payload, duration)
        if combo:
            overlap = {row[0] for row in received["rgb"]} & {row[0] for row in received["depth"]}
            report["complete_timestamp_pairs"] = len(overlap)
        return report
    finally:
        done.set()
        reader.close()
        process.join(4)
        if process.is_alive():
            process.terminate()
            process.join(4)
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, default=Path("logs/dev/vision-raw4.txt"))
    parser.add_argument("--seconds", type=int, default=30)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--case", choices=["suite", "both", "rgb", "rgb_depth"], default="suite",
                        help="suite runs team RGB 15 Hz, RGB stress and RGB+depth stress")
    args = parser.parse_args()
    if args.seconds <= 0 or args.fps <= 0:
        parser.error("duration and FPS must be positive")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp":
        parser.error("Source .vscode/part-a.bash for loopback CycloneDDS")
    frames, depth, sources = make_images(args.source)
    folder = Path("logs/dev") / datetime.now(timezone.utc).strftime("raw-stream-%Y%m%dT%H%M%S%fZ")
    dev_path(folder).mkdir()
    print(folder, flush=True)
    report = dict(mode="sim", exp_tag="dev_test", scope="ROS2 host-decoded image transport on laptop loopback",
                  hostname=platform.node(), cpu=platform.machine(), source_sha256=sources,
                  qos="sensor_data BEST_EFFORT KEEP_LAST(5)", clock="monotonic_ns on one laptop",
                  rmem_default=int(Path("/proc/sys/net/core/rmem_default").read_text()),
                  rmem_max=int(Path("/proc/sys/net/core/rmem_max").read_text()),
                  cyclone_profile=os.environ.get("CYCLONEDDS_URI", "default"), cases={})
    cases = ([("rgb", args.fps), ("rgb_depth", args.fps)]
             if args.case in ("suite", "both") else [(args.case, args.fps)])
    if args.case == "suite":
        cases.insert(0, ("rgb", 15))
    for stream_kind, fps in cases:
        case = f"{stream_kind}_{fps}hz"
        report["cases"][case] = run_case(frames, depth, stream_kind=="rgb_depth", args.seconds, fps)
        print(case, json.dumps(report["cases"][case]), flush=True)
        dump(folder/"summary.json", report)


if __name__ == "__main__":
    main()
