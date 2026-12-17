"""One team grid in metres. The open print omits the virtual handover target."""
from collections import Counter
from enum import Enum
from math import asin, cos, isfinite, pi, sin
from pathlib import Path
import struct

import cv2
import numpy as np

from .settings import BENCH, CFG


T = BENCH['tray']


class TrayProfile(Enum):
    """The legacy launch names select fixtures, never different coordinates."""
    TEAM = 'reference'
    SUCTION = 'suction'

    @property
    def contact_m(self):
        """Contact height above the support plane. Absolute heights use shared offsets."""
        handle = T['handle_contact_m']
        if not 0 < T['height_m'] < handle or not isfinite(handle):
            raise ValueError('The team handle datum must sit above the tray body')
        return handle

    def pockets(self):
        if CFG['system']['tray_capacity'] != 6:
            raise ValueError('Expected the 3 x 2 tray')
        if not 0 < T['chamfer_m'] < min(T['wall_m'], T['collar_height_m']):
            raise ValueError('Pocket chamfer must leave a straight wall and top rim')
        if not 0 < T['slot_width_m'] < T['pocket_diameter_m']:
            raise ValueError('Invalid pocket finger slot')
        pitch = BENCH['pocket_pitch_m']
        if any(key in T for key in ('suction_col_pitch_m', 'suction_row_pitch_m', 'pad_diameter_m')):
            raise ValueError('Legacy suction tray settings conflict with the open team tray')
        outer = T['pocket_diameter_m']/2 + T['wall_m']
        if not 2*outer < pitch < min(T['width_m']/2-outer, T['depth_m']-2*outer):
            raise ValueError('Pocket walls overlap or leave the tray')
        return [((i%3-1)*pitch, (i//3-0.5)*pitch) for i in range(6)]


def pockets(suction=False):
    """Both legacy boolean options use the same current team grid."""
    if not isinstance(suction, bool):
        raise ValueError('Pass a boolean or use TrayProfile.pockets()')
    return (TrayProfile.SUCTION if suction else TrayProfile.TEAM).pockets()


def blank(coupon=False):
    """Return the surface triangulation including the recessed pocket floors."""
    floor = T['floor_m']
    inner = T['pocket_diameter_m']/2
    outer = inner + T['wall_m']
    height = floor + T['collar_height_m']
    bevel = T['chamfer_m']
    width, depth = T['width_m']/2, T['depth_m']/2
    if coupon:
        width = 0.019
    triangles = []

    def connect(low, high):
        for i in range(len(low)):
            triangles.extend([(low[i-1], low[i], high[i]), (low[i-1], high[i], high[i-1])])

    def cap(loop, origin, down=False):
        for i in range(len(loop)):
            triangle = (origin, loop[i-1], loop[i])
            triangles.append(triangle[::-1] if down else triangle)

    def rectangle(z):
        r = T['corner_m']
        return [(sx*(width-r)+r*cos(a), sy*(depth-r)+r*sin(a), z)
                for i, (sx, sy) in enumerate([(1,1), (-1,1), (-1,-1), (1,-1)])
                for a in np.linspace(i*pi/2, (i+1)*pi/2, 13)]

    boundary = rectangle(floor)
    cap(rectangle(0), (0, 0, 0), True)
    connect(rectangle(0), boundary)

    # A central pad would block vertical loading of pockets 1 and 4.
    cutouts = []
    for x, y in pockets():
        if coupon and x != 0:
            continue
        for side in (-1, 1):
            # Two open sectors per pocket leave an X-axis jaw path.
            def arc(radius, z):
                start = asin(T['slot_width_m']/(2*radius))
                return [(x+side*radius*cos(a), y+side*radius*sin(a), z)
                        for a in np.linspace(start, pi-start, 33)]

            def sector(radius, z):
                return arc(outer, z) + arc(radius, z)[::-1]

            low = sector(inner, floor)
            mid = sector(inner, height-bevel)
            high = sector(inner+bevel, height)
            connect(low, mid)
            connect(mid, high)
            cutouts.append(low)
            a, b = arc(outer, height), arc(inner+bevel, height)
            for i in range(1, len(a)):
                triangles.extend([(a[i-1], a[i], b[i]), (a[i-1], b[i], b[i-1])])

    # Triangulate the deck between the collar footprints. Verify all edges below.
    def pixel(p):
        return (round(p[0]*1e6)+70000, round(p[1]*1e6)+50000)

    vertices = {pixel(p): p for loop in [boundary, *cutouts] for p in loop}
    contours = [np.int32([pixel(p) for p in loop]) for loop in cutouts]
    subdiv = cv2.Subdiv2D((-1000000, -1000000, 2100000, 2100000))
    for point in vertices:
        subdiv.insert(point)
    for face in subdiv.getTriangleList().reshape(-1, 3, 2):
        center = tuple(map(float, face.mean(axis=0)))
        if any(cv2.pointPolygonTest(contour, center, False) >= 0 for contour in contours):
            continue
        a, b, c = [vertices[tuple(map(round, p))] for p in face]
        triangles.append((a, b, c))
    return np.array(triangles, dtype=np.float32)


def save_tray(path, *, print_mm=False, coupon=False):
    faces = blank(coupon)
    edges = Counter((p.tobytes(), q.tobytes()) for tri in faces for p, q in zip(tri, tri[[1, 2, 0]]))
    if not all(count == 1 and edges[b, a] == 1 for (a, b), count in edges.items()):
        raise ValueError('Open, overlapping or reversed mesh edge')
    a, b, c = faces.transpose(1, 0, 2)
    normals = np.cross(b-a, c-a)
    volume = (a*normals).sum()/6
    lengths = np.linalg.norm(normals, axis=1)
    if volume <= 0 or np.any(lengths == 0):
        raise ValueError('Degenerate shell')
    unit = b'mm' if print_mm else b'm'
    if print_mm:
        faces = faces*1000
    with Path(path).open('wb') as stream:
        stream.write(struct.pack('<80sI', b'Part A open team tray, units='+unit, len(faces)))
        for normal, tri in zip(normals/lengths[:, None], faces):
            stream.write(struct.pack('<12fH', *normal, *tri.flatten(), 0))
    return volume


def save_3mf(path, coupon=False):
    """Unit-aware, single solid, no printer profile or G-code."""
    import xml.etree.ElementTree as ET
    from zipfile import ZipFile, ZIP_DEFLATED

    faces = np.round(blank(coupon).astype(float)*1000, 5)
    vertices, indices = np.unique(faces.reshape(-1, 3), axis=0, return_inverse=True)
    model = ET.Element('model', unit='millimeter',
                       xmlns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02')
    obj = ET.SubElement(ET.SubElement(model, 'resources'), 'object', id='1', type='model',
                        name='Team open fit test' if coupon else 'Team open tray 6 x 608ZZ')
    mesh = ET.SubElement(obj, 'mesh')
    points = ET.SubElement(mesh, 'vertices')
    for x, y, z in vertices:
        ET.SubElement(points, 'vertex', x=str(x), y=str(y), z=str(z))
    triangles = ET.SubElement(mesh, 'triangles')
    for i, j, k in indices.reshape(-1, 3):
        ET.SubElement(triangles, 'triangle', v1=str(i), v2=str(j), v3=str(k))
    ET.SubElement(ET.SubElement(model, 'build'), 'item', objectid='1')
    with ZipFile(path, 'w', compression=ZIP_DEFLATED) as archive:
        archive.writestr('[Content_Types].xml', """<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>""")
        archive.writestr('_rels/.rels', """<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
<Relationship Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Target="/3D/3dmodel.model"/>
</Relationships>""")
        archive.writestr('3D/3dmodel.model', ET.tostring(model, encoding='utf-8', xml_declaration=True))


if __name__ == '__main__':
    from .evidence import dev_path
    dest = dev_path(Path(CFG['system']['log_dir']) / 'print')
    if dest.parent != Path('logs/dev') or not Path('bearing_ws/src/bearing_workcell').is_dir():
        raise RuntimeError('Run from repository root in dev_test')
    dest.mkdir(exist_ok=True, parents=True)
    dimensions = f"-D{T['pocket_diameter_m']*1000:g}-H{T['collar_height_m']*1000:g}"
    for sample, base in [(False, 'Team-open-608ZZ'), (True, 'Team-open-fit-test')]:
        width = 38 if sample else T['width_m']*1000
        height = (T['floor_m'] + T['collar_height_m'])*1000
        name = (f"{base}-{width:g}x{T['depth_m']*1000:g}x{height:g}"
                f"-P{BENCH['pocket_pitch_m']*1000:g}" + dimensions)
        volume = save_tray(dev_path(dest / (name+'-mm.stl')), print_mm=True, coupon=sample)
        save_3mf(dev_path(dest / (name+'.3mf')), sample)
        print(name, f'{volume*1e6:.2f} cm³')
