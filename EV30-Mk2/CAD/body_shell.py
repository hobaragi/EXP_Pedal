"""Open cast-style enclosure around the fixed mechanism. All dimensions are mm."""

from math import cos, radians, sin

import numpy as np
from manifold3d import Manifold, Mesh64


# Upper contour in side elevation. The crest keeps a slim lip above the axle.
# X increases from the jack at the heel to the toe.
CROWN = [(1.3, 32.6), (10.8, 34.4), (21, 37.8), (32, 42.4),
         (43, 47.4), (50, 50.35), (56, 52.2), (61, 53.08),
         (66, 53.32), (72, 53.02), (81, 51.9), (94, 49.9),
         (111, 48), (131, 46.8), (151, 46.18), (169, 46),
         (180, 45.55), (185, 44.5), (190.7, 41.8)]


def perimeter():
    """Rounded rectangle with extra side stations shaping the rocker silhouette."""
    points = []
    left, right, half, radius = 1.3, 190.7, 40.0, 9.5
    sides = [x for x, _ in CROWN if left + radius < x < right - radius]

    def arc(cx, cy, start):
        for step in range(7):
            a = radians(start + step * 15)
            u, v = cos(a), sin(a)
            points.append((cx + radius*u, cy + radius*v, u, v))

    arc(right-radius, -half+radius, -90)
    arc(right-radius,  half-radius, 0)
    points.extend((x, half, 0., 1.) for x in reversed(sides))
    arc(left+radius, half-radius, 90)
    arc(left+radius, -half+radius, 180)
    points.extend((x, -half, 0., -1.) for x in sides)
    return points


def enclosure_wall():
    """Sweep a bevelled thin-wall section around the complete perimeter."""
    stations = perimeter()
    crown_x, crown_z = zip(*CROWN)
    rings = [[] for _ in range(8)]
    for x, y, nx, ny in stations:
        top = float(np.interp(x, crown_x, crown_z))
        draft = (top-8.5)*.014
        # Outside lip, upper chamfer and inside return form one continuous rim.
        # Across the linkage the vertical inside face is at y=37.3.
        section = [(.90, 3.55), (.90, 5.75), (0., 7.05),
                   (0., 8.5), (draft, top-.82), (draft+.72, top),
                   (2.70, top), (2.70, 3.55)]
        for ring, (inset, z) in zip(rings, section):
            ring.append((x-nx*inset, y-ny*inset, z))

    n = len(stations)
    triangles = []
    for k in range(len(rings)):
        next_ring = (k+1) % len(rings)
        for i in range(n):
            j = (i+1) % n
            a, b, c, d = k*n+i, k*n+j, next_ring*n+j, next_ring*n+i
            triangles.extend(((a, b, c), (a, c, d)))
    return Manifold(Mesh64(np.array(rings).reshape(-1, 3),
                           np.asarray(triangles, dtype=np.uint64))).simplify(1e-7)


def axial_x(start, end, r0, r1):
    return (Manifold.cylinder(end-start, r0, r1, circular_segments=48)
            .rotate((0., 90., 0.)).translate((start, 0., 19.)))


def build_shell():
    shell = enclosure_wall()

    # A short return meets the jack seat at X8.  The wide mouth gives the
    # original nut, washer and the TRS plug a straight insertion path.
    shell += axial_x(3.1, 8.4, 12.95, 12.95)
    opening = (axial_x(-1., 3.65, 12.25, 10.6)
               + axial_x(3.64, 8.5, 10.6, 10.6))
    shell -= opening

    # Recessed access for an M6 button head and a 10 mm socket. Counterbores
    # only pierce these outer cheeks; the original bearing bores stay intact.
    for side in (-1., 1.):
        bore = (Manifold.cylinder(11., 8.9, circular_segments=48)
                + Manifold.cylinder(1.8, 8.9, 10., circular_segments=48)
                .translate((0., 0., 7.7)))
        shell -= bore.rotate((-90.*side, 0., 0.)).translate((64., 31.65*side, 42.))
    return shell.simplify(1e-7)
