"""Read-only, simulated 3-size vision challenge. No actuator or master clients."""
import argparse
import hashlib
import json
from math import tan
import os
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage
from bearing_interfaces.srv import InspectPart

from .evidence import new_run
from .inspection import marker_center
from .hil import usb_environment
from .overhead import project
from .settings import BENCH, OFFSETS, resolution, timeout

CONDITIONS = ('clear', 'bright_mark', 'fine_mark', 'dark_mark', 'dim', 'glare', 'no_marker', 'empty')
DEFECT = {'bright_mark','fine_mark','dark_mark'}


def intrinsics():
    w,h = resolution(True)
    f = w / (2*tan(BENCH['camera_hfov_rad']/2))
    return CameraInfo(width=w, height=h, distortion_model='plumb_bob', d=[0.0]*5,
                      k=[f, 0., (w+1)/2, 0., f, (h+1)/2, 0., 0., 1.])


def variant(image, info, part, sample, kind):
    """Fixed ground truth, independent of the detector output and verdict."""
    x,y,z = OFFSETS['conveyor_pick_zone']
    _,diameter,h,_ = BENCH['bearings'][part]
    centre = project((x,y,z+h/2),info)
    r = diameter*info.k[0]/(2*(OFFSETS['camera_d435i'][2]-z-h/2))
    pt = tuple(np.rint(centre).astype(int))
    if kind in DEFECT:
        angle = sample*np.pi/2
        axis = np.array([np.cos(angle),np.sin(angle)])
        mid = centre + 0.66*r*np.array([axis[1],-axis[0]])
        p,q = (tuple(np.rint(mid+i*axis*r).astype(int)) for i in (-.48,.48))
        value,thick = {'bright_mark':(235,2), 'fine_mark':(150,1), 'dark_mark':(22,2)}[kind]
        cv2.line(image,p,q,(value,)*3,thick)
    if kind=='glare':
        cv2.circle(image,pt,8,(255,)*3,-1)
    if kind=='no_marker':
        u,v=np.rint(project((0,0,0),info)).astype(int)
        image[v-33:v+33,u-33:u+33] = (85,90,95)
    if kind=='dim':
        image=cv2.convertScaleAbs(image,alpha=0.55)
    if kind=='empty':
        cv2.circle(image,pt,16,(13,12,12),-1)
    return image


def expected(part, kind):
    if kind in ('glare','no_marker','empty'):
        return ('UNKNOWN','NONE',{'glare':'VIS_GLARE_FAIL','no_marker':'CAL_MARKER_MISS',
                                 'empty':'NONE'}[kind])
    return part,'NG' if kind in DEFECT else 'OK','NONE'


def inputs(root):
    for part in sorted(BENCH['bearings']):
        files = sorted(root.glob('bench-'+part+'-*.png'),key=lambda file:
                       tuple(map(int,file.stem.split('-')[-2:])))
        valid = [p for p in files if cv2.imread(str(p)).shape[:2]==resolution(True)[::-1]]
        if len(valid) < 4:
            raise ValueError(f'Need four independent Gazebo captures of {part}')
        if len(valid) != 4 or any(marker_center(cv2.imread(str(p))) is None for p in valid):
            raise ValueError('Supply exactly four documented, marker-visible inputs per size')
        for i,path in enumerate(valid):
            for kind in CONDITIONS:
                yield part,i,kind,path


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, default=Path('logs/dev/vision-source'))
    args=parser.parse_args()
    if not Path('bearing_ws/src/bearing_workcell').is_dir():
        parser.error('Run from the project root')
    cases=list(inputs(args.source))
    run=new_run(Path.cwd(),'vision')
    print(run,flush=True)
    info=intrinsics()
    info.header.frame_id='camera_d435i_optical_frame'
    image=CompressedImage(format='jpeg')
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node=rclpy.create_node('part_a_usb_camera')
    topic='/camera/color/image_raw/compressed'
    frames=node.create_publisher(CompressedImage,topic,qos_profile_sensor_data)
    infos=node.create_publisher(CameraInfo,'/camera/color/camera_info',qos_profile_sensor_data)
    service=node.create_client(InspectPart,'/cell/inspect')
    def publish():
        info.header.stamp=node.get_clock().now().to_msg()
        image.header=info.header
        infos.publish(info)
        frames.publish(image)
    try:
        if not service.wait_for_service(timeout_sec=timeout('inspect_service')):
            raise TimeoutError('COM_TIMEOUT')
        deadline = monotonic()+timeout('inspect_service')
        while not node.get_node_names().count('jetson_sim_vision') and monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.get_node_names().count('jetson_sim_vision')!=1:
            raise RuntimeError('Only the simulated Jetson service is supported')
        with (run/'observations.jsonl').open('x') as f:
            for n,(part,i,kind,path) in enumerate(cases):
                if node.count_publishers(topic)!=1:
                    raise RuntimeError('Stop live camera relay before offline challenge')
                frame=variant(cv2.imread(str(path)),info,part,i,kind)
                payload=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,95])[1].tobytes()
                image.data=payload
                sample=f'{n:03d}-{part}-{i}-{kind}.jpg'
                (run/sample).write_bytes(payload)
                # Purge the previous case and hold this stimulus until a fresh pair is read.
                timer=node.create_timer(1/BENCH['camera_rate_hz'],publish)
                begin=monotonic()
                while monotonic()-begin < 5/BENCH['camera_rate_hz']:
                    rclpy.spin_once(node,timeout_sec=1/BENCH['camera_rate_hz'])
                start=monotonic()
                future=service.call_async(InspectPart.Request(trigger=True))
                rclpy.spin_until_future_complete(node,future,timeout_sec=timeout('inspect_service'))
                elapsed=round(1000*(monotonic()-start),2)
                node.destroy_timer(timer)
                if not future.done():
                    future.cancel()
                    raise TimeoutError('COM_TIMEOUT')
                res=future.result()
                exp=expected(part,kind)
                pred=(res.part_type,res.verdict,res.fail_code)
                row=dict(input=sample,source=path.name,condition=kind,gt=exp,observed=pred,
                         sha256=hashlib.sha256(payload).hexdigest(),step_ms=res.step_ms,rtt_ms=elapsed,
                         glare=res.glare_pixel_ratio,xyz=[res.pick_x_m,res.pick_y_m,res.pick_z_m])
                print(json.dumps(row),file=f,flush=True)
                print(n+1,part,kind,*pred,exp==pred,flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
