"""Independent 720p Gazebo images and shuffled, repeatable inspection trials.

Use make, start the generated world with Gazebo Classic and libgazebo_ros_init,
then capture on the same isolated ROS domain. Replay only needs view-*.png,
the matching view-*.json, the trusted synthetic model and its SHA256SUMS.

For the separate --thin-marks study, use the moving belt's stop-*.png captures
and JSON sidecars (spec, mark and CameraInfo). Three unmarked stops per part
give 12 controls and 96 single-pixel strokes at eight different orientations.
"""
import argparse
from collections import Counter
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from random import Random
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from bearing_workcell.inspection import SimulationModel, inspect
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.overhead import project
from bearing_workcell.settings import BENCH, OFFSETS, resolution


PARTS = ('606ZZ', '607ZZ', '608ZZ', 'DUMMY_608')
OFFSETS_M = ((0., 0.), (.0007, -.0008), (-.001, .0015), (.00015, -.0018))
MARKS = {'bright_mark': (235, 3), 'dark_mark': (22, 3), 'fine_mark': (150, 1)}
THIN_MARK = (120, 1)
CASES = ('clear', 'dim', *MARKS, 'glare', 'no_marker', 'off_stop')


def stations():
    for index, offset in enumerate(OFFSETS_M):
        for column, part in enumerate((*PARTS, 'empty')):
            yield index * (len(PARTS) + 1) + column, part, offset


def dimensions(part):
    return BENCH['bearings']['608ZZ' if part == 'DUMMY_608' else part]


def make(folder, *, layout=None):
    from bearing_workcell.fixture import world
    from bearing_workcell.geometry import add_bearing, tag, vec

    folder.mkdir(parents=True, exist_ok=False)
    root = ET.fromstring(world(False, folder.resolve(), '608ZZ', suction=False))
    scene = root.find('world')
    template = scene.find("model[@name='test_cell']")
    for item in list(scene):
        if item.tag in ('model', 'plugin'):
            scene.remove(item)
    x, y, z = OFFSETS['conveyor_pick_zone']
    for index, part, (dx, dy) in (stations() if layout is None else layout):
        row, col = divmod(index, len(PARTS) + 1)
        # Separate static replicas so each camera sees just its own worktable.
        tx, ty = row * 1.2, col * 1.2
        block = deepcopy(template)
        block.set('name', f'station_{index}')
        tag(block, 'pose', vec((tx, ty, 0, 0, 0, 0)))
        camera = block.find('link/sensor')
        camera.find('update_rate').text = '1'
        camera.set('name', f'camera_{index}')
        plugin = camera.find('plugin')
        plugin.set('name', f'rgb_{index}')
        plugin.find('ros/namespace').text = f'/calibration_{index}'
        ET.SubElement(plugin, 'camera_name').text = 'rgb'
        plugin.find("ros/parameter[@name='.color.image_raw.format']").set('name', '.rgb.image_raw.format')
        scene.append(block)
        if part == 'empty':
            continue
        height = dimensions(part)[2]
        centre = (tx + x + dx, ty + y + dy, OFFSETS['table_height_abs'] + z + height/2)
        add_bearing(root, part, folder.resolve(), f'ring_{index}', centre)
        tag(scene.find(f"model[@name='ring_{index}']"), 'static', 'true')
    (folder / 'mixed.world').write_text(ET.tostring(root, encoding='unicode'))


def capture(folder):
    import rclpy
    from check_calibration_scene import capture_view

    rclpy.init()
    node = rclpy.create_node('mixed_vision_recorder')
    try:
        for index, _, _ in stations():
            capture_view(node, folder, index)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def stimulus(image, info, part, offset, case, angle_deg=None):
    """Perturb known scene coordinates independently of contour and model outputs."""
    if case in ('clear', 'empty'):
        return image
    if case == 'dim':
        return cv2.convertScaleAbs(image, alpha=.55)
    if case == 'no_marker':
        u, v = np.rint(project((0., 0., 0.), info)).astype(int)
        image[v-30:v+30, u-55:u+55] = 90
        return image

    x, y, z = OFFSETS['conveyor_pick_zone']
    _, diameter, height, _ = dimensions(part)
    plane = z + height / 2
    dx, dy = offset
    centre = project((x+dx, y+dy, plane), info)
    scale = info.k[0] / (OFFSETS['camera_d435i'][2] - plane)
    radius = diameter * scale / 2
    u, v = np.rint(centre).astype(int)
    if case == 'glare':
        cv2.circle(image, (u, v), round(radius * .8), (255,) * 3, -1)
    elif case == 'off_stop':
        # Move the local belt patch towards +X by 5 mm, leaving the marker fixed.
        patch = image[v-39:v+39, u-39:u+39]
        patch[:] = np.roll(patch, round(.005 * scale), axis=0)
    else:
        value, thickness = THIN_MARK if case == 'thin_mark' else MARKS[case]
        angle = (np.deg2rad(angle_deg) if angle_deg is not None
                 else (OFFSETS_M.index(offset) + .25) * np.pi / 2)
        axis = np.array([np.cos(angle), np.sin(angle)])
        mid = centre + .66 * radius * np.array([axis[1], -axis[0]])
        start, end = (tuple(np.rint(mid + s*axis*radius).astype(int)) for s in (-.48, .48))
        cv2.line(image, start, end, (value,) * 3, thickness)
    return image


def expected(part, case):
    if case == 'off_stop':
        return part, 'NONE', 'VIS_GLARE_FAIL'
    if case in ('empty', 'glare', 'no_marker'):
        error = {'empty': 'NONE', 'glare': 'VIS_GLARE_FAIL', 'no_marker': 'CAL_MARKER_MISS'}
        return 'UNKNOWN', 'NONE', error[case]
    return part, 'NG' if case in MARKS or case == 'thin_mark' else 'OK', 'NONE'


def load_source(path, *, recorded_hash):
    info = SimpleNamespace(**json.loads(path.with_suffix('.json').read_text()))
    digest = sha256(path.read_bytes()).hexdigest()
    if (recorded_hash or hasattr(info, 'sha256')) and digest != getattr(info, 'sha256', None):
        raise ValueError(f'Bad source checksum: {path}')
    image = cv2.imread(str(path))
    if (image is None or image.shape[:2] != (info.height, info.width)
            or (info.width, info.height) != resolution(False)):
        raise ValueError(f'Bad source profile: {path}')
    return info, image, digest


def trials(folder, thin_marks):
    if thin_marks:
        counts = Counter()
        for path in sorted(folder.glob('stop-*.png')):
            info, image, digest = load_source(path, recorded_hash=False)
            if info.spec not in PARTS or type(info.mark) is not bool:
                raise ValueError(f'Bad stop metadata: {path}')
            if info.mark:
                continue
            counts[info.spec] += 1
            raw = (path.stem, info.spec, (0., 0.), info, image, digest)
            yield (*raw, 'clear', None)
            for angle in range(0, 360, 45):
                yield (*raw, 'thin_mark', angle)
        if counts != Counter({part: 3 for part in PARTS}):
            raise ValueError('Expected three unmarked stops per part')
        return
    for index, part, offset in stations():
        info, image, digest = load_source(folder / f'view-{index}.png', recorded_hash=True)
        for case in (('empty',) if part == 'empty' else CASES):
            yield index, part, offset, info, image, digest, case, None


def replay(folder, weights, output, *, thin_marks=False):
    if dev_path(output).exists():
        raise FileExistsError(output)
    digest = sha256(weights.read_bytes()).hexdigest()
    checksums = weights.with_name('SHA256SUMS').read_text().splitlines()
    if not any(line.split() == [digest, weights.name] for line in checksums):
        raise ValueError('Unexpected simulation weights')
    cases = list(trials(folder, thin_marks))
    model = SimulationModel(weights)
    Random(20261212).shuffle(cases)
    results = []
    for index, part, offset, info, source, source_digest, case, angle_deg in cases:
        frame = stimulus(source.copy(), info, part, offset, case, angle_deg)
        trace = {}
        result = inspect(frame, info, model, trace)
        trace.pop('roi', None)
        answer = (result.part_type, result.verdict, result.fail_code)
        truth = expected(part, case)
        xyz = (result.pick_x_m, result.pick_y_m, result.pick_z_m)
        valid = xyz == (0., 0., 0.) if truth[1] == 'NONE' else result.pick_z_m > 0
        results.append(dict(view=index, part=part, case=case, expected=truth,
                            angle_deg=angle_deg, source_sha256=source_digest,
                            input_sha256=sha256(frame.tobytes()).hexdigest(),
                            actual=vars(result), matched=answer == truth and valid, trace=trace))

    quality = [r for r in results if r['expected'][1] != 'NONE']
    groups = {part: [r for r in quality if r['part'] == part] for part in PARTS}
    groups['NG'] = [r for r in quality if r['expected'][1] == 'NG']
    if thin_marks:
        groups['unmarked'] = [r for r in quality if r['case'] == 'clear']
    controls = [r for r in results if r['expected'][1] == 'NONE']
    counts = {key: [sum(r['matched'] for r in group), len(group)] for key, group in groups.items()}
    timings = [r['actual']['step_ms'] for r in results]
    summary = dict(total=len(results), matched=sum(r['matched'] for r in results),
                   by_group=counts, control_errors=Counter(r['case'] for r in controls if not r['matched']),
                   incorrect_ok=sum(r['actual']['verdict'] == 'OK' for r in groups['NG']),
                   incorrect_ng=sum(r['actual']['verdict'] == 'NG' for r in quality if r['expected'][1] == 'OK'),
                   local_marks=sum(bool(r['trace'].get('local_contrast_mark')) for r in results),
                   max_ms=max(timings), median_ms=float(np.median(timings)),
                   profiles=Counter(r['trace'].get('surface_method', 'no_surface') for r in results))
    passed = (all(correct / count >= .95 for correct, count in counts.values())
              and not summary['control_errors'] and not summary['incorrect_ok']
              and not summary['incorrect_ng'] and max(timings) < 500)
    summary['passed'] = passed
    dump(output, dict(weights_sha256=digest, summary=summary, results=results), exclusive=True)
    print(json.dumps(summary))
    return passed


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step', choices=['make', 'capture', 'replay'])
    parser.add_argument('folder', type=Path)
    parser.add_argument('--weights', type=Path, default=Path('logs/dev/models/sim-mark-v1.pt'))
    parser.add_argument('--output', type=Path)
    parser.add_argument('--thin-marks', action='store_true',
                        help='Replay the separate moving-belt study instead of the 132 static trials')
    args = parser.parse_args()
    if args.thin_marks and args.step != 'replay':
        parser.error('--thin-marks is a replay option')
    destination = args.output or args.folder / ('thin-results.json' if args.thin_marks else 'mixed-results.json')
    for directory in (args.folder, destination):
        dev_path(directory)
    if args.step == 'make':
        make(args.folder)
    elif args.step == 'capture':
        capture(args.folder)
    else:
        raise SystemExit(0 if replay(args.folder, args.weights, destination, thin_marks=args.thin_marks) else 1)
