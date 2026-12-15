"""Compare native RGB crops and local workplane sampling in recorded Gazebo views."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import yaml

if __name__ == '__main__':
    # Read the source checkout directly in the standalone image-analysis environment.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bearing_workcell.evidence import dev_path, dump


def load_capture(path):
    data = json.loads(path.read_text())
    png = path.parent / data["image"]
    if hashlib.sha256(png.read_bytes()).hexdigest() != data["sha256"]:
        raise ValueError(f"Capture checksum mismatch: {png.name}")
    image = cv2.imread(str(png))
    if image is None or image.shape[:2] != (data["height"], data["width"]):
        raise ValueError(f"Invalid capture: {png.name}")
    return data, image


def optical_projection(point, camera, rotation, intrinsics, shape):
    forward, left, up = rotation.T @ (point - camera)
    if forward <= 0:
        raise ValueError("Plane behind camera")
    height, width = shape[:2]
    return np.array([(width - 1)/2 - intrinsics[0]*left/forward,
                     (height - 1)/2 - intrinsics[4]*up/forward])


def analyse(path, camera, rotation, top, crop_size, diameter_m):
    data, image = load_capture(path)

    def project(point):
        return optical_projection(point, camera, rotation, data["k"], image.shape)

    # Principal axes of the local pixel-per-mm Jacobian on the bearing top face.
    delta = .0005
    axes = np.eye(3)[:2]
    jacobian = np.column_stack([(project(top + axis*delta) - project(top - axis*delta))
                                / (2*delta*1000) for axis in axes])
    principal = np.sort(np.linalg.svd(jacobian, compute_uv=False))
    centre = project(top)
    half = crop_size // 2
    left, upper = np.rint(centre).astype(int) - half
    crop = image[upper:upper+crop_size, left:left+crop_size].copy()
    if crop.shape[:2] != (crop_size, crop_size):
        raise ValueError("Target window outside camera field")
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    fits = [(cv2.contourArea(c), cv2.fitEllipse(c)) for c in contours if len(c) >= 5]
    candidates = [fit for fit in fits if np.linalg.norm(np.array(fit[1][0])-half)<15
                  and 40 < min(fit[1][1]) <= max(fit[1][1]) < crop_size-4]
    if not candidates:
        raise ValueError(f"No 608ZZ outline near projected centre in {data['image']}")
    _, (centre_rel, diameters, _) = max(candidates, key=lambda fit: fit[0])
    # Use the dimensions of the captured scene, including pre-measurement recordings.
    angles = np.linspace(0, 2*np.pi, 360, endpoint=False)
    radius = diameter_m / 2
    perimeter = [project(top + [radius*np.cos(a), radius*np.sin(a), 0.]) for a in angles]
    predicted_diameter = sorted(cv2.fitEllipse(np.asarray(perimeter, np.float32))[1])
    row = dict(image=data["image"], sha256=data["sha256"],
               crop_left_top_px=[int(left), int(upper)], crop_width_height_px=[crop_size]*2,
               projected_center_px=centre.tolist(),
               measured_silhouette_center_px=(np.array(centre_rel)+[left,upper]).tolist(),
               measured_silhouette_axes_px=sorted(diameters),
               projected_top_face_axes_px=predicted_diameter,
               principal_px_per_mm=principal.tolist(), principal_mm_per_px=(1/principal).tolist(),
               sampling_px_for_mark={str(mm): (principal*mm).tolist() for mm in (.2, .5)},
               camera_center_m=camera.tolist(), bearing_top_center_m=top.tolist(), bearing_od_m=diameter_m,
               rotation_world_from_forward_left_up=rotation.tolist(),
               angle_from_vertical_deg=math.degrees(math.acos(np.clip(-rotation[2,0],-1,1))),
               focal_lengths_px=[data['k'][0], data['k'][4]])
    return row, Image.fromarray(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB))


def make_figure(rows, views, destination):
    width, height = 960, 716
    fig = Image.new('RGB', (width, height), '#f4f6f5')
    pen = ImageDraw.Draw(fig)
    font_dir = Path('/usr/share/fonts/truetype/nanum')

    def label(x, y, value, size, bold=False, color='#243e38'):
        font = ImageFont.truetype(str(font_dir / ('NanumGothicBold.ttf' if bold else 'NanumGothic.ttf')), size)
        pen.text((x, y), value, fill=color, font=font)

    label(23, 18, '608ZZ   |   상단과 측면의 원본 영상', 29, True)
    label(24, 65, 'Gazebo   ·   1920 × 1080   ·   같은 144 × 144픽셀 영역을 각각 3배로 표시', 19)
    for (x, name), r, crop in zip([(24,'상단 고정'), (504,'벨트 옆 사선')], rows, views):
        label(x, 110, name, 25, True)
        fig.paste(crop.resize((432,432), resample=getattr(Image, 'Resampling', Image).NEAREST), (x,154))
        lo, hi = r['projected_top_face_axes_px']
        label(x, 605, f'윗면 예상 지름   {lo:.1f} × {hi:.1f} px', 19, True)
        lo, hi = r['sampling_px_for_mark']['0.2']
        span = f'{hi:.2f}' if hi-lo < .005 else f'{lo:.2f}~{hi:.2f}'
        label(x, 643, f'폭 0.2 mm의 투영 크기   {span} px', 17)
    label(24, 688, '같은 가상 카메라의 배치만 바꿔 촬영한 정지 장면입니다. 표면 결함 검출률은 별도 시험이 필요합니다.', 15)
    fig.save(destination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--overhead', default='608ZZ-native-2.json')
    parser.add_argument('--side', default='608ZZ-side-2.json')
    args = parser.parse_args()
    package = Path(__file__).resolve().parent.parent
    common = yaml.safe_load((package.parent/'bearing_interfaces/config/config.yaml').read_text())
    system = common['system']
    figures = dev_path(args.folder/'belt-view-comparison.png', system=system)
    report = dev_path(args.folder/'belt-view-comparison.json', system=system)
    snapshot = args.folder/'bench.yaml'
    bench = yaml.safe_load((snapshot if snapshot.exists() else package/'config/bench.yaml').read_text())
    side = json.loads((args.folder / args.side).read_text())
    native = json.loads((args.folder / args.overhead).read_text())
    if (native['width'], native['height']) != (1920,1080) or (side['width'],side['height']) != (1920,1080):
        raise ValueError("Expected two native 1920x1080 recordings")
    # The fixture's overhead sensor looks straight down with positive world Z up.
    yaw = bench['camera_yaw_rad']
    rotation = np.array([[0., -math.sin(yaw), math.cos(yaw)],
                         [0., math.cos(yaw), math.sin(yaw)], [-1.,0.,0.]])
    top = np.asarray(side["plane_target_m"])
    # Original 60 mm belt + 7 mm 608ZZ captures have no saved fixture file.
    legacy = not snapshot.exists() and math.isclose(top[2], .067)
    diameter = side.get('bearing_od_m', .022 if legacy else bench['bearings']['608ZZ'][1])
    overhead = analyse(args.folder / args.overhead,
                       np.array(common['workspace_offsets_m']['camera_d435i']),
                       rotation, top, 144, diameter)
    oblique = analyse(args.folder / args.side, np.asarray(side["camera_center_m"]),
                      np.asarray(side["rotation_world_from_forward_left_up"]), top, 144, diameter)
    rows, views = zip(overhead, oblique)
    make_figure(rows, views, figures)
    results = dict(overhead=rows[0], oblique=rows[1],
                   relative_sampling_gain=(np.array(rows[1]['principal_px_per_mm'])
                                           / rows[0]['principal_px_per_mm']).tolist(),
                   exact_crop_display_scale=3, comparison_image=figures.name,
                   limitations=['Principal sampling is geometric, not measured spatial resolving power.',
                                'Oblique silhouette includes part thickness; use the projected top face for marks.',
                                'Separate Gazebo feeds, no real optical blur, defect test or lens focus measurement.'])
    dump(report, results, system=system)
    print(figures, json.dumps({key:results[key] for key in ('relative_sampling_gain',)}))


if __name__ == '__main__':
    main()
