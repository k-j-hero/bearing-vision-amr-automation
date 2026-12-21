"""Commissioning CLI. Template, prepare and check never start ROS or open devices."""
import argparse
from dataclasses import fields
from hashlib import sha256
import json
from math import isfinite
import os
from pathlib import Path
import signal
import sys
from threading import Event
from time import monotonic

import yaml

from .field_permit import PermitLine
from .settings import ARM, CFG, INTERFACES, SHARE, timeout
from .tray_profile import SUCTION_V2, TEAM_PRINT

FILES = ('survey', 'axes', 'routes', 'tray', 'weights', 'evaluation', 'belt')
CONFIG = INTERFACES / 'config/config.yaml'


def config_digest(config):
    data = json.dumps(config, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return sha256(data.encode()).hexdigest()


def activate(config):
    """Set process-local installation measurements before loading any device modules."""
    base = yaml.safe_load(CONFIG.read_text())
    if (not isinstance(config, dict) or set(config) != set(base)
            or config['system']['mode'] != 'real' or config['system']['exp_tag'] != 'dev_test'
            or config['system']['log_dir'] != 'logs/dev'
            or config['system']['tray_capacity'] != 6
            or config['conveyor']['mode'] != 'static'
            or config['vision']['camera_model'] != 'realsense_d435i'
            or config['vision']['wrist_camera_enabled'] is not False
            or config['network']['ros_domain_id'] != base['network']['ros_domain_id']
            or config['timeouts_ms'] != base['timeouts_ms']):
        raise ValueError('Expected team real/dev_test configuration, original timeouts and domain')
    for key, limit in base['safety_limits'].items():
        val = config['safety_limits'][key]
        if type(val) not in (float, int) or not 0 < val <= limit:
            raise ValueError('Invalid safety limit '+key)
    for key in base:
        if not isinstance(config[key], dict) or not base[key].keys() <= config[key].keys():
            raise ValueError('Missing team configuration entries in '+key)
    for key in base:
        # Preserve identity of the settings.OFFSETS, VISION and NET dictionaries.
        CFG[key].clear()
        CFG[key].update(config[key])


def write_new(path, data):
    payload = json.dumps(data, allow_nan=False, ensure_ascii=False, indent=2)+'\n'
    with path.open('x') as out:
        out.write(payload)


def templates(folder, tray_profile=SUCTION_V2):
    from .field_arm import Axis
    from .field_belt import template as belt_template
    from .field_calibration import template
    folder.mkdir(parents=True, exist_ok=False)
    write_new(folder/'measurements.json', template(tray_profile=tray_profile))
    write_new(folder/'belt.json', belt_template())
    write_new(folder/'axes.json', {name: {f.name: None for f in fields(Axis)} for name in ARM})
    write_new(folder/'permit.json', {f.name: None for f in fields(PermitLine)})
    write_new(folder/'wiring.json', dict(
        chip=None, **{group: {name: None for name in ('enable','direction','step','fault','estop')}
                      for group in ('offsets','active_levels')},
        confirmed_step_pulses=None, start_hz=None, cruise_hz=None, ramp_pulses=None,
        min_phase_us=None, setup_ms=None, settle_ms=None))
    (folder/'config.yaml').write_bytes(CONFIG.read_bytes())
    print('Incomplete templates, no motion enabled:', folder)


def prepare(args, config):
    from .field_belt import check_belt
    from .field_vision import digest
    check_belt(json.loads(args.belt.read_text()), json.loads(args.survey.read_text()))
    line = json.loads(args.permit.read_text())
    PermitLine(**line)
    if not isfinite(args.place_uncertainty_m) or args.place_uncertainty_m <= 0:
        raise ValueError('Measure the placement uncertainty in metres')
    report = dict(status='candidate_only', reviewer='', permit=line,
                  place_uncertainty_m=args.place_uncertainty_m,
                  config_sha256=config_digest(config), bench_sha256=digest(SHARE/'config/bench.yaml'))
    for key in FILES:
        path = getattr(args, key).resolve(strict=True)
        report[key] = dict(path=os.path.relpath(path, args.out.resolve().parent), sha256=digest(path))
    route_data = json.loads(args.routes.read_text())
    if not isinstance(route_data, dict) or route_data.get('belt_sha256') != report['belt']['sha256']:
        raise ValueError('Recheck taught routes with the current belt.json')
    write_new(args.out, report)
    print('Review required. Candidate only:', args.out)


def serve(manifest, approved, line):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from .field_permit import site_contact
    from .field_runtime import bind

    if (os.getenv('ROS_DOMAIN_ID') != str(CFG['network']['ros_domain_id'])
            or os.getenv('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp'
            or os.getenv('ROS_LOCALHOST_ONLY') != '0' or not os.getenv('CYCLONEDDS_URI')):
        raise RuntimeError('Check dedicated OT DDS profile, domain and ROS_LOCALHOST_ONLY=0')
    stop = Event()
    ctx = Context()
    ctx.init(args=[])
    executor = MultiThreadedExecutor(context=ctx, num_threads=6)
    nodes = []
    handlers = {s: signal.signal(s, lambda *_: stop.set()) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        for name in ('bearing_field_vision', 'bearing_field_arm'):
            node = rclpy.create_node(name, context=ctx, use_global_arguments=False,
                                     start_parameter_services=False)
            nodes.append(node)
            executor.add_node(node)
        with site_contact(line) as contact:
            def permitted():
                return not stop.is_set() and contact()

            with bind(*nodes, manifest, approved, permitted, executor=executor) as cell:
                try:
                    while not stop.is_set() and not cell.arm.interrupted:
                        executor.spin_once(timeout_sec=.05)
                    if not stop.is_set():
                        raise RuntimeError('Field session interrupted. Inspect devices before restarting')
                finally:
                    stop.set()
                    cell.arm.interrupt()
                    cell.camera.stop()
                    # Let an interrupted action return its result before tearing down DDS.
                    deadline = monotonic()+timeout('pick_place_action')
                    while cell.pick.busy.locked() and monotonic() < deadline:
                        executor.spin_once(timeout_sec=.05)
                    executor.shutdown(timeout_sec=timeout('pick_place_action'))
    finally:
        stop.set()
        executor.shutdown(timeout_sec=timeout('pick_place_action'))
        for node in reversed(nodes):
            node.destroy_node()
        ctx.try_shutdown()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    blank = commands.add_parser('template')
    blank.add_argument('folder', type=Path)
    blank.add_argument('--tray-profile', choices=(SUCTION_V2, TEAM_PRINT), default=SUCTION_V2)
    belt = commands.add_parser('check-belt', help='Review the measured conveyor without motion')
    for key in ('config', 'survey', 'belt'):
        belt.add_argument('--'+key, required=True, type=Path)
    build = commands.add_parser('prepare')
    for key in (*FILES, 'permit', 'out'):
        build.add_argument('--'+key, required=True, type=Path)
    build.add_argument('--place-uncertainty-m', required=True, type=float)
    run = commands.add_parser('run')
    for sub in (build, commands.add_parser('check'), run):
        sub.add_argument('--config', type=Path, required=True)
        if sub is not build:
            sub.add_argument('--manifest', type=Path, required=True)
            sub.add_argument('--approved-sha256', required=True)
    run.add_argument('--enable-output', action='store_true', required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == 'template':
            templates(args.folder, args.tray_profile)
            return 0
        config = yaml.safe_load(args.config.read_text())
        activate(config)
        if args.command == 'check-belt':
            from .field_belt import check_belt
            result = check_belt(json.loads(args.belt.read_text()), json.loads(args.survey.read_text()))
            print(json.dumps(dict(motion_enabled=False, belt=result), allow_nan=False))
            return 0
        if args.command == 'prepare':
            prepare(args, config)
            return 0
        from .field_runtime import load_manifest, read_approval
        doc = read_approval(args.manifest, args.approved_sha256)
        line = PermitLine(**doc['permit'])
        if args.command == 'check':
            survey, routes, axes, _, _ = load_manifest(args.manifest, args.approved_sha256)
            print(json.dumps(dict(validation='passed', motion_enabled=False, axes=len(axes),
                                  routes=len(routes), xy_error_mm=survey['print_fit']['xy_error_mm'],
                                  belt=survey['belt_check'])))
        else:
            serve(args.manifest, args.approved_sha256, line)
        return 0
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, ImportError, yaml.YAMLError) as exc:
        print('Field operation blocked:', exc, file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
