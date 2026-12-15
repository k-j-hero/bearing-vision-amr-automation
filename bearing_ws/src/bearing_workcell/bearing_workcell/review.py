"""Offline inspection regression. Never publishes ROS messages or edits sensor data."""
import argparse
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import yaml

from .inspection import SimulationModel, estimate, inspect
from .evidence import source_filename
from .settings import BENCH, CFG


def advice(sample):
    result = sample['result']
    code = result['fail_code']
    if code == 'CAL_MARKER_MISS':
        return '마커 가림과 ID, 카메라 고정, 해상도 및 외부 보정 순으로 확인'
    if code == 'VIS_GLARE_FAIL':
        if sample.get('hold_reason') == 'diameter_uncertain':
            return '외경이 규격 경계에 가까움 · 피킹을 보류하고 외경 실측값, 마커 축척과 영상 초점을 확인'
        if sample.get('hold_reason') == 'geometry_uncertain':
            return '윤곽 불확실 · 벨트에 물체가 보이므로 추가 공급을 멈추고 가림과 외경을 확인'
        if sample.get('hold_reason') == 'pick_center_outside_tolerance':
            return (f"정지 중심 오차 {sample['pick_center_offset_mm']:.3f} mm · "
                    "컨베이어 정지 위치와 카메라 보정값을 확인")
        if sample.get('hold_reason') == 'focus_uncertain':
            if sample.get('recapture_block') == 'surface_mismatch':
                return '재촬영 전후 표면이 다름 · 공급을 차단하고 부품 교체와 이동, 표식 변화를 확인'
            if sample.get('focus_reason') == 'rim':
                return '베어링 외곽이 흐림 · 공급을 멈추고 벨트 잔류 진동과 검사면 초점을 확인한 뒤 재촬영'
            return '선명도 부족 · 같은 부품을 유지하고 마커와 베어링의 초점, 흔들림, 원본 해상도를 확인'
        if sample.get('hold_reason') == 'reflection_uncertain':
            return '국소 반사 의심 · 공급과 피킹을 보류하고 확산판 또는 노출을 조정한 뒤 같은 부품을 재촬영'
        if sample.get('hold_reason') == 'surface_uncertain':
            return '표면 판정 보류 · 후보 수와 신뢰도, 검사 영역의 표식 해상도를 확인'
        return f"포화 {100*result['glare_pixel_ratio']:.1f}% · 디퓨저와 노출 한 항목만 바꿔 재촬영"
    if code == 'COM_TIMEOUT':
        return sample.get('error', '카메라 대기와 추론 시간, 송신 노드 수, USB 연결을 확인')
    if result['verdict'] == 'NONE':
        if sample.get('geometry', {}).get('part_type', 'UNKNOWN') == 'UNKNOWN':
            return '빈 벨트와 윤곽 검출 실패를 구분하고 정지 위치와 축척부터 확인'
        return '후보 수, 신뢰도, ROI 중심 및 학습 분포를 확인하고 동일 사진으로 재검사'
    if result['verdict'] == 'NG':
        return '합성 표식 검출 · ROI와 정답을 대조하고 양품 트레이 투입 차단 확인'
    return '모의 검사 통과 · 실제 품질 보증에 사용 금지'


def recheck(file, data, model=None):
    if 'camera' not in data:
        return '영상 없음'
    if data['mode'] != 'sim':
        raise ValueError('Only simulated inspections may be reclassified')
    payload = file.with_name(source_filename(data)).read_bytes()
    if hashlib.sha256(payload).hexdigest() != data['sha256']:
        raise ValueError('Image checksum mismatch')
    info = SimpleNamespace(**data['camera'])
    img = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
    if img is None or img.shape[:2] != (info.height, info.width):
        raise ValueError('CameraInfo mismatch')
    if model is None:
        answer, _ = estimate(img, info)
        old = data.get('geometry', data['result'])
        scope = '기하'
    else:
        answer = inspect(img, info, model)
        old = data['result']
        scope = '기하와 모의 판정'
    fields = ('part_type', 'verdict', 'fail_code')
    delta = np.linalg.norm([getattr(answer, 'pick_'+axis+'_m')-old['pick_'+axis+'_m'] for axis in 'xyz'])
    change = [f'{key} {old[key]} → {getattr(answer, key)}' for key in fields if getattr(answer, key) != old[key]]
    if delta > 1e-6:
        change.append(f'좌표 차이 {delta*1000:.3f} mm')
    return scope+' '+(', '.join(change) if change else '일치')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--jetson', action='store_true', help='Rerun the trusted synthetic model locally on Jetson')
    args = parser.parse_args()
    files = sorted(args.folder.glob('*/inspection.json'))
    if not files:
        parser.error('Specify one inspect-... directory')
    same = all(yaml.safe_load((args.folder/name).read_text()) == live
               for name, live in [('config.yaml', CFG), ('bench.yaml', BENCH)])
    print('저장 당시 설정과 현재 설정', '일치' if same else '다름 · 현재 설정으로 재검사')
    model = None
    if args.jetson:
        path = Path.home()/'part-a-20261212/models/sim-mark-v1.pt'
        checksum = hashlib.sha256(path.read_bytes()).hexdigest()
        if checksum not in [line.split()[0] for line in path.with_name('SHA256SUMS').read_text().splitlines()
                            if line.split()[-1] == path.name]:
            raise ValueError('Checkpoint checksum mismatch')
        model = SimulationModel(path)
    for file in files:
        data = json.loads(file.read_text())
        if model and data['model_sha256'] != checksum:
            print('학습 가중치 변경됨')
        result = data['result']
        print(file.parent.name, result['verdict'], result['fail_code'], result['step_ms'], 'ms',
              recheck(file, data, model), advice(data))


if __name__ == '__main__':
    main()
