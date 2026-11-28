"""Removable potentiometer crank and connecting link. Dimensions in mm."""
from math import sqrt
from manifold3d import Manifold


def _y_cylinder(x, z, y0, y1, radius):
    return (
        Manifold.cylinder(y1 - y0, radius, circular_segments=72)
        .rotate((-90, 0, 0)).translate((x, y0, z))
    )


def _box(x0, y0, z0, x1, y1, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def _strap(x1, z1, r1, x2, z2, r2, y0, y1):
    left = _y_cylinder(x1, z1, y0, y1, r1)
    right = _y_cylinder(x2, z2, y0, y1, r2)
    return (left + right).hull()


def build_crank(shaft_d=6.0):
    """Returns a C-clamp crank, pre-positioned shaft centered at X120/Z19."""
    if not 5.5 <= shaft_d <= 6.5:
        raise ValueError("This clamp is designed for shafts between 5.5 and 6.5 mm.")
    # Inside face is flat for printing. The ring around the counterbore also
    # ties the arm to the clamp body while leaving clearance for the pot nut.
    arm = _strap(120, 19, 8.3, 135, 19, 4.0, 28, 32)
    collar = _y_cylinder(120, 19, 28, 41.5, 6.8)
    ears = _box(108.0, 28, 12.8, 117.1, 41.5, 25.2)
    body = arm + collar + ears
    shaft = _y_cylinder(120, 19, 27, 42, (shaft_d + 0.20) / 2)
    nut_clearance = _y_cylinder(120, 19, 27, 32.2, 6.6)
    # Clamp screw axis passes through both sides of the longitudinal slit.
    slot = _box(106, 27, 18.30, 120, 42, 19.70)
    clamp_screw = Manifold.cylinder(15, 1.68, circular_segments=48).translate(
        (111.8, 36.8, 11.5)
    )
    hex_nut = Manifold.cylinder(
        4.6, 5.8 / sqrt(3), circular_segments=6
    ).translate((111.8, 36.8, 10.9))
    pivot_hole = _y_cylinder(135, 19, 27, 33, 1.70)
    return body - shaft - nut_clearance - slot - clamp_screw - hex_nut - pivot_hole


def build_link():
    """Returns a rigid link with 30 mm pin spacing and 4 mm thickness."""
    link = _strap(135, 19, 3.65, 135, 49, 3.65, 32.6, 36.6)
    for z in (19, 49):
        link -= _y_cylinder(135, z, 32, 37, 1.70)
    return link
