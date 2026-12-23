#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
source ~/bearing_tb3/bearing_ws/install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-02 ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1
pkill -9 -f "[c]amera_node" 2>/dev/null || true
sleep 0.3
ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480 >/tmp/c_ref.log 2>&1 &
python3 - <<'EOF'
import math, time, cv2, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from bearing_logistics_py.aruco_pose_core import load_camera_calibration_yaml

K, D = load_camera_calibration_yaml("/home/turtlebot2/bearing_tb3/bearing_ws/src/bearing_logistics/config/tb3_front_camera_calib.yaml")
half = 0.025
obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float64)
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
params = cv2.aruco.DetectorParameters_create()
params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

rclpy.init()
node = Node("ref_park_today")
vals = []
edges = []
last_img = [None]
last_pts = [None]

def cb(msg):
    if len(vals) >= 20: return
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc in ("nv21", "nv12"):
        yuv = arr.reshape((msg.height*3//2, msg.width))
        bgr = cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_NV21 if enc=="nv21" else cv2.COLOR_YUV2BGR_NV12)
    else:
        bgr = arr.reshape((msg.height, msg.width, -1))[:, :, :3]
    g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(g, d, parameters=params)
    if ids is None or 10 not in ids.flatten().tolist():
        return
    idx = ids.flatten().tolist().index(10)
    pts = corners[idx].reshape(4, 2).astype(np.float64)
    ok, rv, tv = cv2.solvePnP(obj, pts, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok: return
    R, _ = cv2.Rodrigues(rv)
    n = R[:, 2]
    dyaw = math.degrees(math.atan2(float(n[0]), float(-n[2])))
    tz = float(tv[2, 0])
    dy = -float(tv[0, 0])
    p0, p1, p2, p3 = pts
    hL = float(np.linalg.norm(p3 - p0))
    hR = float(np.linalg.norm(p2 - p1))
    vals.append((tz, dy, dyaw, float(pts[:, 0].mean()), float(pts[:, 1].mean())))
    edges.append((hL, hR))
    last_img[0] = bgr
    last_pts[0] = pts

node.create_subscription(Image, "/camera/image_raw", cb, 5)
t0 = time.monotonic()
while len(vals) < 20 and time.monotonic() - t0 < 12.0:
    rclpy.spin_once(node, timeout_sec=0.05)
node.destroy_node(); rclpy.shutdown()

if not vals:
    print("NO_MARKER")
else:
    tzs = [v[0]*1000 for v in vals]
    dys = [v[1]*1000 for v in vals]
    aws = [v[2] for v in vals]
    cxs = [v[3] for v in vals]
    cys = [v[4] for v in vals]
    hLs = [e[0] for e in edges]
    hRs = [e[1] for e in edges]
    print(f"NEW_REF n={len(vals)}")
    print(f"  target_dx_mm  = {np.median(tzs):.2f} (std={np.std(tzs):.2f}, range=[{min(tzs):.2f},{max(tzs):.2f}])")
    print(f"  target_dy_mm  = {np.median(dys):+.2f} (std={np.std(dys):.2f}, range=[{min(dys):+.2f},{max(dys):+.2f}])")
    print(f"  target_dyaw   = {np.median(aws):+.2f} deg (std={np.std(aws):.2f}, range=[{min(aws):+.2f},{max(aws):+.2f}])")
    print(f"  marker_px     = ({np.median(cxs):.1f}, {np.median(cys):.1f}) | K.cx={K[0,2]:.1f} | hL-hR={np.median(hLs)-np.median(hRs):+.2f}px")
    img = last_img[0].copy()
    h, w = img.shape[:2]
    cv2.line(img, (w//2, 0), (w//2, h), (0,255,0), 1)
    cv2.line(img, (0, h//2), (w, h//2), (0,255,0), 1)
    cv2.line(img, (int(round(K[0,2])), 0), (int(round(K[0,2])), h), (255,200,0), 1)
    cv2.polylines(img, [last_pts[0].astype(np.int32)], True, (0,255,255), 2)
    txt = f"tz={np.median(tzs):.1f}mm dy={np.median(dys):+.2f}mm dyaw={np.median(aws):+.2f}deg"
    cv2.putText(img, txt, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2)
    cv2.imwrite("/tmp/tb3_ref_today.png", img)
    print("SAVED /tmp/tb3_ref_today.png")
EOF
pkill -9 -f "[c]amera_node" 2>/dev/null || true
