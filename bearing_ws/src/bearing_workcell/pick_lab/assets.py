"""Local SO-101 grasp assets. No remote USD library or camera feed is required."""

from math import cos, pi, sin

import numpy as np

from . import arm

# Inner diameter, outer diameter, width (metres), and nominal simulated mass (kg).
SPECS = {
    "606ZZ": (0.006, 0.017, 0.006, 0.00689),
    "607ZZ": (0.007, 0.019, 0.006, 0.00824),
    "608ZZ": (0.008, 0.022, 0.007, 0.01290),
}
SPEC_NAMES = tuple(SPECS)
BELT_Z = 0.035
PICK_X = 0.200
JITTER_M = 0.005
OPEN = 0.31
CLOSED = np.deg2rad(-4.6)
# Task-limited *physical* joint target ranges in canonical URDF order, radians.
ACTION_LOW = (-0.13, -0.55, 0.10, 1.02, -0.09, -0.12)
ACTION_HIGH = (0.13, -0.04, 0.79, 1.66, 0.18, 0.39)


def write_ring(path, spec, segments=24):
    """Build an annular rigid body from convex prisms. Each sector preserves the physical bore."""
    di, od, height, mass = SPECS[spec]
    ri, ro, h = di / 2, od / 2, height / 2
    iz = mass * (ro**2 + ri**2) / 2
    ix = (iz + mass * height**2 / 6) / 2
    parts = [
        f"""#usda 1.0
(
    defaultPrim = "Bearing"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "Bearing" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]
)
{{
    float physics:mass = {mass}
    point3f physics:centerOfMass = (0, 0, 0)
    float3 physics:diagonalInertia = ({ix}, {ix}, {iz})
    quatf physics:principalAxes = (1, 0, 0, 0)
"""
    ]
    for i in range(segments):
        a, b = 2 * pi * i / segments, 2 * pi * (i + 1) / segments
        points = [
            (r * cos(angle), r * sin(angle), z)
            for z in (-h, h)
            for r, angle in ((ri, a), (ro, a), (ro, b), (ri, b))
        ]
        xyz = ", ".join(f"({x:.9f},{y:.9f},{z:.9f})" for x, y, z in points)
        parts.append(f"""    def Mesh "Rim_{i:02d}" (
        prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "PhysxCollisionAPI"]
    )
    {{
        point3f[] points = [{xyz}]
        int[] faceVertexCounts = [4,4,4,4,4,4]
        int[] faceVertexIndices = [3,2,1,0,4,5,6,7,0,1,5,4,1,2,6,5,2,3,7,6,3,0,4,7]
        uniform token subdivisionScheme = "none"
        token physics:approximation = "convexHull"
        float physxCollision:contactOffset = 0.0002
        float physxCollision:restOffset = 0
        color3f[] primvars:displayColor = [(0.64,0.67,0.70)]
    }}
""")
    path.write_text("".join(parts) + "}\n", encoding="ascii")


def expert_table():
    """Precompute IK at four corners of the 10 mm square for each part and height.

    Bilinear interpolation avoids a non-batched numerical IK solve on every simulation step.
    The reach study's jaw-centre offsets correct the stock 608-specific TCP for each diameter.
    """
    table = np.empty((len(SPECS), 2, 2, 2, 6), dtype=np.float32)
    offsets = (0.0006, 0.0016, 0.0031)
    for species, offset in enumerate(offsets):
        for phase, height in enumerate((0.0, 0.034)):
            for xi, dx in enumerate((-JITTER_M, JITTER_M)):
                for yi, dy in enumerate((-JITTER_M, JITTER_M)):
                    # A common bottom plane and the stock wrist frame set jaw depth for all three widths.
                    goal = (
                        PICK_X + dx + 0.0031 - offset - 0.001,
                        dy,
                        BELT_Z + 0.0035 - 0.0006 + height,
                    )
                    cmd = arm.joints_for_tcp(*goal, OPEN)
                    table[species, phase, xi, yi] = [cmd[n] for n in arm.JOINTS]
    if not np.all((table >= ACTION_LOW) & (table <= ACTION_HIGH)):
        raise ValueError("Teacher trajectory exceeds the configured action envelope")
    return table
