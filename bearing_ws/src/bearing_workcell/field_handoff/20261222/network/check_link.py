"""Exchange diagnostic messages only. Run one copy on each board with ROS 2 Humble."""
import argparse
import os
from pathlib import Path
import secrets
from statistics import median
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=["master", "jetson"])
    args = parser.parse_args()
    me = args.role
    other = "jetson" if me == "master" else "master"
    xml = "pi-dual.xml" if me == "master" else "jetson-usb.xml"
    os.environ.update(
        ROS_DOMAIN_ID="42",
        RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
        ROS_LOCALHOST_ONLY="0",
        CYCLONEDDS_URI=Path(__file__).with_name(xml).read_text(),
    )
    os.environ.pop("ROS_DISCOVERY_SERVER", None)
    import rclpy
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node("bearing_link_" + me, enable_rosout=False)
    nonce = secrets.token_hex(6)
    seen = ""
    ages = []

    def receive(msg):
        nonlocal seen
        fields = msg.data.split("/")
        if len(fields) != 5 or fields[:2] != [other, me]:
            return
        try:
            stamp = int(fields[4])
        except ValueError:
            return
        seen = fields[2]
        if fields[3] == nonce:
            ages.append((time.time_ns() - stamp) / 1e6)

    try:
        prefix = "/bearing_link_check/"
        tx = node.create_publisher(String, prefix + me, 5)
        node.create_subscription(String, prefix + other, receive, 5)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            tx.publish(String(data=f"{me}/{other}/{nonce}/{seen}/{time.time_ns()}"))
            rclpy.spin_once(node, timeout_sec=0.12)
            time.sleep(0.08)
        print(me, "왕복 응답", len(ages))
        if len(ages) < 3:
            raise SystemExit("상대 장치 응답 부족")
        print("수신 시각 차이 ms (통신 지연 포함)", min(ages), median(ages), max(ages))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
