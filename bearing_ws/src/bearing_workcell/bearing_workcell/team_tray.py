"""Part A F-C05a one-piece print candidate. All design coordinates are metres."""
from collections import Counter
from math import asin, cos, pi, sin
import struct
import xml.etree.ElementTree as ET
from zipfile import ZipFile, ZIP_DEFLATED

import cv2
import numpy as np

from .tray import T, pockets

# docs/06 §7.2. Keep the 8.3 mm open bench insert and its frames unchanged.
SLOT_W, SLOT_H = .012, .010
STEM_W, STEM_H, LIP = .011, .025, .002
# Prototype choices. The downward openings remove material under the bearing IDs.
BASE, THROUGH_R, SLOT_X = .0018, .0065, .0085
STEM_D, FOOT_W = .004, .064
TOP = T['height_m']
SEAT = TOP - T['collar_height_m']
INNER = T['pocket_diameter_m']/2
OUTER = INNER + T['wall_m']
GROOVE = TOP - SLOT_H
BEVEL = T['chamfer_m']


def _ring(x, y, r, n=96):
    return [(x+r*cos(i*2*pi/n), y+r*sin(i*2*pi/n)) for i in range(n)]


def _plane(boundary, holes, z, down=False):
    """Delaunay on a plane with exclusions. Every seam must pass check_shell."""
    def key(point):
        return tuple(round(v*1e6) for v in point)

    vertices = {key(p): (*p, z) for loop in [boundary, *holes] for p in loop}
    outer, *inner = [np.int32([key(p) for p in loop]) for loop in [boundary, *holes]]
    sub = cv2.Subdiv2D((-1000000, -1000000, 2100000, 2100000))
    for point in vertices:
        sub.insert(point)
    for tri in sub.getTriangleList().reshape(-1, 3, 2):
        mean = tuple(map(float, tri.mean(axis=0)))
        if cv2.pointPolygonTest(outer, mean, False) < 0:
            continue
        if any(cv2.pointPolygonTest(c, mean, False) >= 0 for c in inner):
            continue
        face = tuple(vertices[tuple(map(round, v))] for v in tri)
        yield face[::-1] if down else face


def design():
    """Through-bored seats, vertical U reliefs, 45° lead-ins and a central T."""
    if not (0 < BASE < GROOVE < SEAT < TOP-BEVEL and THROUGH_R < SLOT_X
            and SLOT_X**2+(SLOT_W/2)**2 < INNER**2 and T['handle_contact_m'] > TOP):
        raise ValueError('Invalid seating or jaw relief')
    pts = pockets()
    if min(abs(y) for _, y in pts) <= STEM_D/2+OUTER:
        raise ValueError('Handle foot overlaps a pocket')
    faces = []

    def quad(a, b, c, d):
        faces.extend([(a, b, c), (a, c, d)])

    def strip(low, high, closed=True):
        for i in range(0 if closed else 1, len(low)):
            quad(low[i-1], low[i], high[i], high[i-1])

    def at(loop, z):
        return [(*p, z) for p in loop]

    half_x, half_y, r = T['width_m']/2, T['depth_m']/2, T['corner_m']
    edge = [(sx*(half_x-r)+r*cos(a), sy*(half_y-r)+r*sin(a))
            for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)])
            for a in np.linspace(i*pi/2, (i+1)*pi/2, 13)]
    strip(at(edge, 0.), at(edge, BASE))
    under, pads = [], []
    for x, y in pts:
        bore = _ring(x, y, THROUGH_R)
        under.append(bore)
        strip(at(bore[::-1], 0.), at(bore[::-1], SEAT))
        # CCW north and south sectors. The east and west openings have a
        # 10 mm drop at their mouths and retain the central bearing seat.
        foot, seat = [], []
        for sign in (1, -1):
            def xy(u, v):
                return x+sign*u, y+sign*v

            def arc(radius, opening=False):
                alpha = asin(SLOT_W/(2*radius))
                a, b, n = (-alpha, alpha, 25) if opening else (alpha, pi-alpha, 49)
                return [xy(radius*cos(t), radius*sin(t)) for t in np.linspace(a, b, n)]

            outside = arc(OUTER)
            inside = arc(INNER)
            bevel = arc(INNER+BEVEL)
            mouth = arc(OUTER, True)
            foot.extend(mouth[:-1]+outside[:-1])
            side = [xy(SLOT_X, y0) for y0 in np.linspace(-SLOT_W/2, SLOT_W/2, 25)]
            seat.extend([*side, *inside])
            # Floor of the notch. Split the two radial edges at the inner rim
            # to share vertices with the top of the adjacent seat.
            stops = [xy((INNER**2-(SLOT_W/2)**2)**.5, v) for v in (-SLOT_W/2, SLOT_W/2)]
            lip = [stops[0], *mouth, stops[1], *side[::-1]]
            center = (*xy((SLOT_X+INNER)/2, 0), GROOVE)
            for i in range(len(lip)):
                faces.append((center, (*lip[i-1], GROOVE), (*lip[i], GROOVE)))
            wall = [mouth[0], stops[0], *side, stops[1], mouth[-1]]
            strip(at(wall, GROOVE), at(wall, SEAT), False)
            strip(at(outside, GROOVE), at(outside, SEAT), False)
            lo = outside+inside[::-1]
            hi = outside+bevel[::-1]
            strip(at(lo, SEAT), at(lo, TOP-BEVEL))
            strip(at(lo, TOP-BEVEL), at(hi, TOP))
            strip(at(outside, TOP), at(bevel, TOP), False)
        strip(at(foot, BASE), at(foot, GROOVE))
        pads.append(foot)
        faces.extend(_plane(seat, [bore], SEAT))

    # Widen the foot below the body rim, leaving an uninterrupted flat grip
    # at the team datum +30 mm. The 2 mm shoulder projects on each side.
    f, s, h = FOOT_W/2, STEM_W/2, STEM_D/2
    shoulder, top = TOP+STEM_H-LIP, TOP+STEM_H
    def rect(w):
        return [(-w, -h), (w, -h), (w, h), (-w, h)]

    footprint = []
    for sign in (1, -1):
        # Subdivide the long foot at the closely spaced pedestal contours.
        row = [(sign*xi, -sign*h) for xi in np.linspace(-f, f, 129)]
        footprint.extend(row)
        z1, z2 = (-sign*s, -sign*h, TOP), (sign*s, -sign*h, TOP)
        for first, last in zip(row, row[1:]):
            faces.append(((*first, BASE), (*last, BASE), z1))
        faces.append(((*row[-1], BASE), z2, z1))
        quad((*row[-1], BASE), (sign*f, sign*h, BASE), (sign*s, sign*h, TOP), z2)
    pads.append(footprint)
    strip(at(rect(s), TOP), at(rect(s), shoulder))
    faces.extend(_plane(rect(s), [], top))
    for edge_pair in (rect(s)[:2], rect(s)[2:]):
        strip(at(edge_pair, shoulder), at(edge_pair, top), False)
    for sign in (-1, 1):
        x = sign*s
        ext = sign*(s+LIP)
        side = [(x, -sign*h), (ext, -sign*h), (ext, sign*h), (x, sign*h)]
        strip(at(side, shoulder), at(side, top), False)
        faces.extend(_plane(side, [], shoulder, True))
        faces.extend(_plane(side, [], top))

    faces.extend(_plane(edge, under, 0., True))
    faces.extend(_plane(edge, pads, BASE))
    return np.round(np.asarray(faces), 9)


def check_shell(faces):
    """Require one watertight oriented shell and the expected six through-holes."""
    a, b, c = faces.transpose(1, 0, 2)
    normals = np.cross(b-a, c-a)
    volume = (a*normals).sum()/6
    if not np.isfinite(faces).all() or volume <= 0 or np.any(np.linalg.norm(normals, axis=1) == 0):
        raise ValueError('Degenerate mesh')
    vertices, idx = np.unique(faces.reshape(-1, 3), axis=0, return_inverse=True)
    edges = Counter((p, q) for tri in idx.reshape(-1, 3) for p, q in zip(tri, tri[[1, 2, 0]]))
    if any(n != 1 or edges[b, a] != 1 for (a, b), n in edges.items()):
        raise ValueError('Open or reversed mesh edge')
    if len(vertices)-len(edges)//2+len(faces) != 2-2*len(pockets()):
        raise ValueError('Unexpected mesh topology')
    neighbors = [[] for _ in vertices]
    for u, v in edges:
        neighbors[u].append(v)
    seen, pending = set(), [0]
    while pending:
        u = pending.pop()
        if u not in seen:
            seen.add(u)
            pending.extend(neighbors[u])
    if len(seen) != len(vertices):
        raise ValueError('Disconnected shell')
    return float(volume)


def export(folder):
    """Binary STL for CAD imports and a unit-bearing 3MF. No slicer instructions."""
    faces = design()
    volume = check_shell(faces)
    for scale, units in [(1, 'm'), (1000, 'mm')]:
        tris = np.float32(faces*scale)
        check_shell(tris)
        a, b, c = tris.transpose(1, 0, 2)
        normals = np.cross(b-a, c-a)
        with (folder/f'team-tray-{units}.stl').open('xb') as f:
            f.write(struct.pack('<80sI', b'F-C05a prototype, units='+units.encode(), len(tris)))
            for normal, face in zip(normals/np.linalg.norm(normals, axis=1)[:, None], tris):
                f.write(struct.pack('<12fH', *normal, *face.flatten(), 0))
    vertices, idx = np.unique((faces*1000).reshape(-1, 3), axis=0, return_inverse=True)
    model = ET.Element('model', unit='millimeter',
                       xmlns='http://schemas.microsoft.com/3dmanufacturing/core/2015/02')
    obj = ET.SubElement(ET.SubElement(model, 'resources'), 'object', id='1', type='model',
                        name='F-C05a prototype')
    mesh = ET.SubElement(obj, 'mesh')
    points = ET.SubElement(mesh, 'vertices')
    for x, y, z in vertices:
        ET.SubElement(points, 'vertex', x=f'{x:.6f}', y=f'{y:.6f}', z=f'{z:.6f}')
    triangles = ET.SubElement(mesh, 'triangles')
    for i, j, k in idx.reshape(-1, 3):
        ET.SubElement(triangles, 'triangle', v1=str(i), v2=str(j), v3=str(k))
    ET.SubElement(ET.SubElement(model, 'build'), 'item', objectid='1')
    with ZipFile(folder/'team-tray.3mf', 'x', compression=ZIP_DEFLATED) as archive:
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
    return volume
