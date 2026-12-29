#!/usr/bin/env python3
"""Generates the simple STL parts in examples/cad/elevator_arm.

Like a CAD export they are in millimetres. Each part's origin is its joint, so
no placement offsets are needed in examples/elevator_arm.json.
"""
import math
import struct
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "examples/cad/elevator_arm"


def box(center, size):
    # Bits 0, 1 and 2 of a corner's number choose its side in x, y and z.
    corners = []
    for k in range(8):
        signs = [1 if (k >> i) & 1 else -1 for i in range(3)]
        corners.append([c + sign * s / 2 for c, sign, s in zip(center, signs, size)])

    # Split each face into two triangles.
    quads = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    tris = []
    for a, b, c, d in quads:
        tris.append((corners[a], corners[b], corners[c]))
        tris.append((corners[a], corners[c], corners[d]))
    return tris


def cylinder_y(center, radius, length, n=36):
    x, y, z = center
    lo = y - length / 2
    hi = y + length / 2

    # Points around the circle.
    angles = [2 * math.pi * i / n for i in range(n)]
    ring = [(x + radius * math.cos(t), z + radius * math.sin(t)) for t in angles]

    # For each step around it: two triangles for the wall and one for each end.
    tris = []
    for (x0, z0), (x1, z1) in zip(ring, ring[1:] + ring[:1]):
        a = (x0, lo, z0)
        b = (x1, lo, z1)
        c = (x1, hi, z1)
        d = (x0, hi, z0)
        tris += [(a, b, c), (a, c, d), ((x, lo, z), b, a), ((x, hi, z), d, c)]
    return tris


def write(name, *solids):
    tris = [t for s in solids for t in s]
    data = bytearray(80) + struct.pack("<I", len(tris))
    for t in tris:
        data += struct.pack("<12fH", 0, 0, 0, *(x for v in t for x in v), 0)  # viewers derive normals
    (OUT / name).write_bytes(data)


OUT.mkdir(parents=True, exist_ok=True)
write(
    "base.stl",
    box((0, 325, 110), (700, 50, 100)), box((0, -325, 110), (700, 50, 100)),
    box((325, 0, 110), (50, 600, 100)), box((-325, 0, 110), (50, 600, 100)),
    box((0, 0, 65), (600, 600, 6)), box((-200, 0, 160), (50, 480, 25)),
    box((-200, 220, 560), (50, 25, 800)), box((-200, -220, 560), (50, 25, 800)),
    box((-200, 0, 945), (25, 440, 25)),
    *[cylinder_y((x, y, 50), 50, 38) for x in (-270, 270) for y in (-270, 270)],
)
write(
    "stage1.stl",
    box((0, 180, 370), (40, 25, 765)), box((0, -180, 370), (40, 25, 765)),
    box((0, 0, 740), (25, 340, 25)), box((0, 0, 0), (25, 340, 25)),
)
write(
    "carriage.stl",
    box((0, 0, 0), (30, 330, 120)), box((60, 60, 0), (110, 8, 90)), box((60, -60, 0), (110, 8, 90)),
    cylinder_y((100, 0, 0), 20, 150),
)
write(
    "arm.stl",
    box((265, 0, 0), (500, 50, 50)), cylinder_y((0, 0, 0), 40, 90), cylinder_y((550, 0, 0), 32, 80),
    box((530, 32, 0), (60, 8, 50)), box((530, -32, 0), (60, 8, 50)),
)
write(
    "gripper.stl",
    cylinder_y((0, 0, 0), 25, 50), box((55, 0, 0), (60, 200, 40)),
    box((155, 115, 0), (165, 12, 60)), box((155, -115, 0), (165, 12, 60)),
    cylinder_y((200, 0, 20), 14, 215), cylinder_y((200, 0, -20), 14, 215),
)
