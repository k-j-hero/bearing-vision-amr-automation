"""Send deliberately incomplete simulated camera sequences to the USB Jetson service.

Run only with a dedicated --serve-sim --native --debug-image --record process. The input
is a prior simulation capture tree, plus the model digest. Never send a motion goal.
"""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
from math import dist, isclose
import os
from pathlib import Path
from time import monotonic, monotonic_ns, sleep

import cv2
import numpy as np
import rclpy
from rclpy.node import NodeNameNonExistentError
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

from bearing_interfaces.srv import InspectPart
from bearing_workcell.calibration import marker_corners
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.hil import spinning, usb_environment
from bearing_workcell.settings import BENCH, CFG, OFFSETS, local_only, resolution, timeout
from capture_debug import save_frame


IMAGE = '/camera/color/image_raw/compressed'
INFO = '/camera/color/camera_info'
DEBUG = '/workcell/vision/debug_image'
SERVICE = '/cell/inspect'
SERVER = 'jetson_sim_vision'
SOURCE = 'part_a_usb_camera'
PLAN = ('normal','silent','normal','info_only','normal','image_only','normal',
        'skew','normal','replay','normal','bad_intrinsics','normal','marker_mask',
        'normal','empty','normal','delay','normal','trigger_off','normal')
CAPTURES = ('normal','empty','delay','marker_mask','bad_intrinsics')


def load_samples(root, model):
    digest = sha256(model.read_bytes()).hexdigest()
    found = {}
    for path in sorted(dev_path(root).glob('*/inspection.json')):
        row = json.loads(dev_path(path).read_text())
        result = row['result']
        key = {('608ZZ','OK','NONE'):'normal', ('UNKNOWN','NONE','NONE'):'empty'}.get(
            (result['part_type'],result['verdict'],result['fail_code']))
        if (not key or key in found or row.get('trigger') is not True or
                row.get('source_file')!='source.png' or 'error' in row):
            continue
        data = dev_path(path.with_name('source.png')).read_bytes()
        if (row.get('mode')!='sim' or digest!=row['model_sha256'] or sha256(data).hexdigest()!=row['sha256']
                or not data.startswith(b'\x89PNG\r\n\x1a\n')):
            raise ValueError('Invalid source capture')
        meta = row['camera']
        info = CameraInfo(**{k:meta[k] for k in ('width','height','k','d','distortion_model')})
        if (info.width,info.height)!=resolution(False) or meta['frame_id']!='camera_d435i_optical_frame':
            raise ValueError('Expected native simulation frame')
        info.header.frame_id = meta['frame_id']
        found[key] = (info,data)
    if set(found)!={'normal','empty'}:
        raise ValueError('One valid 608ZZ and one empty capture are required')
    info, data = found['normal']
    image = cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
    x,y,w,h = cv2.boundingRect(marker_corners(image).astype(np.float32))
    image[max(0,y-3):y+h+3,max(0,x-3):x+w+3] = 64
    ok, masked = cv2.imencode('.png',image)
    if not ok:
        raise ValueError('Cannot prepare marker mask')
    found['marker_mask'] = (info,masked.tobytes())
    return found


def expected(name, response):
    xyz = (response.pick_x_m,response.pick_y_m,response.pick_z_m)
    triple = (response.part_type,response.verdict,response.fail_code)
    if name in ('normal','delay'):
        x,y,z = OFFSETS['conveyor_pick_zone']
        return (triple==('608ZZ','OK','NONE') and
                dist(xyz,(x,y,z+BENCH['bearings']['608ZZ'][2]))<=BENCH['pick_tolerance_m'])
    code = {'trigger_off':'NONE','empty':'NONE','marker_mask':'CAL_MARKER_MISS'}.get(name,'COM_TIMEOUT')
    return triple==('UNKNOWN','NONE',code) and xyz==(0.,0.,0.)


def exclusive(node):
    try:
        owners = [name for name,ns in node.get_node_names_and_namespaces()
                  for service,_ in node.get_service_names_and_types_by_node(name,ns) if service==SERVICE]
    except NodeNameNonExistentError:
        return False
    if owners!=[SERVER]:
        return False
    if any(name in ('/cell/operator_cmd','/cell/pick_place/_action/send_goal','/mes/set_work_order')
           for name,_ in node.get_service_names_and_types()):
        raise RuntimeError('Another controller or arm is present')
    for topic in (IMAGE,INFO):
        if ([ep.node_name for ep in node.get_publishers_info_by_topic(topic)] != [SOURCE] or
                [ep.node_name for ep in node.get_subscriptions_info_by_topic(topic)] != [SERVER]):
            return False
    return [ep.node_name for ep in node.get_publishers_info_by_topic(DEBUG)] == [SERVER]


def audit(board, out, model):
    """Reconcile every reply with the Jetson recording, including failed captures."""
    digest = sha256(model.read_bytes()).hexdigest()
    cases = json.loads(dev_path(out/'cases.json').read_text())
    records = sorted(dev_path(board).glob('*/inspection.json'))
    if len(records)!=len(PLAN) or [row['case'] for row in cases]!=list(PLAN):
        raise ValueError('Incomplete request or board sequence')
    for index,(case, row, path) in enumerate(zip(PLAN, cases, records)):
        record = json.loads(dev_path(path).read_text())
        reply = InspectPart.Response(**row['response'])
        count = len(row['stamps'])
        if ((count==0)!=(case in ('silent','trigger_off')) or
                row['frames_sent']!=(0 if case=='info_only' else count) or
                row['info_sent']!=(0 if case=='image_only' else count) or
                (case=='replay' and set(row['stamps'])!={1}) or
                (case=='delay' and row['request_ms']<650*timeout('camera_frame'))):
            raise ValueError('Unexpected input sequence at '+str(index))
        if (record['mode']!='sim' or record['model_sha256']!=digest or
                record['trigger']!=(case!='trigger_off') or record['received_ns']!=int(path.parent.name)
                or row['request']!=index or not expected(case,reply)
                or not 0 <= row['request_ms'] <= 1000*timeout('inspect_service')):
            raise ValueError('Wrong request or response at '+str(index))
        for k,v in row['response'].items():
            observed = record['result'][k]
            if not (isclose(v,observed,abs_tol=1e-7) if isinstance(v,float) else v==observed):
                raise ValueError('Response disagrees with Jetson at '+str(index))
        if case in CAPTURES:
            source = dev_path(path.with_name('source.png')).read_bytes()
            stamp = record['camera']['stamp_ns']
            if (sha256(source).hexdigest()!=record['sha256'] or record['sha256']!=row['source_sha256']
                    or stamp not in row['stamps'] or row['debug']!=f'{stamp}.jpg'
                    or sha256(dev_path(out/row['debug']).read_bytes()).hexdigest()!=row['debug_sha256']):
                raise ValueError('Frame mismatch at '+str(index))
            if case=='bad_intrinsics' and (record['camera']['k'][0]!=0. or
                                           'Invalid CameraInfo' not in record.get('error','')):
                raise ValueError('Wrong reason for bad intrinsics')
        elif 'camera' in record or row['debug'] or (case!='trigger_off' and record.get('error')!='COM_TIMEOUT'):
            raise ValueError('Unexpected frame or timeout at '+str(index))
    print('Verified',len(PLAN),'replies against board records and matching debug images')


def run(node, inputs, out):
    rgb = node.create_publisher(CompressedImage,IMAGE,qos_profile_sensor_data)
    meta = node.create_publisher(CameraInfo,INFO,qos_profile_sensor_data)
    debug = {}
    client = node.create_client(InspectPart,SERVICE)
    node.create_subscription(CompressedImage,DEBUG,
          lambda msg: debug.update({msg.header.stamp.sec*10**9+msg.header.stamp.nanosec:msg}),
          qos_profile_sensor_data)
    deadline = monotonic()+timeout('inspect_service')
    while not exclusive(node) or not client.service_is_ready():
        if monotonic()>deadline:
            raise TimeoutError('COM_TIMEOUT: need isolated Jetson simulation and debug image')
        sleep(.05)
    rows = []
    for i,case in enumerate(PLAN):
        if not exclusive(node):
            raise RuntimeError('Changed USB graph')
        original, data = inputs.get(case,inputs['normal'])
        info = deepcopy(original)
        if case=='bad_intrinsics':
            info.k[0] = 0.
        image = CompressedImage(format='png',data=data)
        began = monotonic()
        request = client.call_async(InspectPart.Request(trigger=case!='trigger_off'))
        stamps = []
        next_pub = began + (timeout('camera_frame')*.65 if case=='delay' else 0.)
        while not request.done():
            now = monotonic()
            if now-began > timeout('inspect_service'):
                raise TimeoutError('COM_TIMEOUT: no service response for '+case)
            if case not in ('silent','trigger_off') and now>=next_pub:
                stamp = 1 if case=='replay' else monotonic_ns()
                info.header.stamp.sec,info.header.stamp.nanosec = divmod(stamp,10**9)
                image.header = deepcopy(info.header)
                if case=='skew':
                    image.header.stamp.sec += 1
                if case!='image_only':
                    meta.publish(info)
                if case!='info_only':
                    rgb.publish(image)
                stamps.append(stamp)
                next_pub = now+1/BENCH['camera_rate_hz']
            sleep(.002)
        reply = request.result()
        elapsed = (monotonic()-began)*1000
        path = None
        if case in CAPTURES:
            end = monotonic()+timeout('camera_frame')
            while monotonic()<end:
                candidates = [t for t in stamps if t in debug]
                if candidates:
                    path = save_frame(out, debug.pop(candidates[0])).name
                    break
                sleep(.01)
        passed = (expected(case,reply) and elapsed <= 1000*timeout('inspect_service')
                  and (case not in CAPTURES or path is not None))
        result = {k:getattr(reply,k) for k in reply.get_fields_and_field_types()}
        rows.append(dict(case=case,request=i,request_ms=elapsed,source_sha256=sha256(data).hexdigest(),
                         frames_sent=0 if case=='info_only' else len(stamps),
                         info_sent=0 if case=='image_only' else len(stamps),stamps=stamps,
                         debug=path,debug_sha256=sha256((out/path).read_bytes()).hexdigest() if path else None,
                         response=result,passed=passed))
        dump(out/'cases.json',rows)
        print(i,case,reply.verdict,reply.fail_code,round(elapsed,1),passed,flush=True)
        if not passed:
            raise RuntimeError('Incorrect recovery for '+case)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('captures',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--audit',action='store_true',help='Use the recorded board folder as captures')
    parser.add_argument('--model',type=Path,default=Path('logs/dev/models/sim-mark-v1.pt'))
    args = parser.parse_args()
    local_only()
    if CFG['system']['mode']!='sim' or CFG['system']['exp_tag']!='dev_test':
        parser.error('Need sim and dev_test')
    if args.audit:
        audit(args.captures,args.output,args.model)
        raise SystemExit
    frames = load_samples(args.captures,args.model)
    dev_path(args.output).mkdir()
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node = rclpy.create_node(SOURCE)
    try:
        with spinning(node):
            run(node,frames,args.output)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
