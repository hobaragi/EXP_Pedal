"""Printable fixed frame and treadle, millimetres, in neutral assembly coordinates."""

from math import cos, radians, tan

from manifold3d import CrossSection as CS
from manifold3d import Manifold as M
from manifold3d import OpType


def _union(parts):
    return M.batch_boolean(parts, OpType.Add)


def _block(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def _side_prism(profile, y0, y1):
    # Extrude an X-Z contour and turn it so the extrusion axes lie along Y.
    return CS([profile]).extrude(y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))


def _side_hull(points, y0, y1):
    return CS.hull_points(points).extrude(y1 - y0).rotate((90, 0, 0)).translate((0, y1, 0))


def _across_y(x, z, y0, y1, radius):
    return M.cylinder(y1 - y0, radius, radius, 64).rotate((-90, 0, 0)).translate((x, y0, z))


def _footprint(x0, x1, y0, y1, radius):
    core = CS.square((x1 - x0 - 2 * radius, y1 - y0 - 2 * radius))
    return core.offset(radius, circular_segments=48).translate((x0 + radius, y0 + radius))


def _bevelled_plate(x0, x1, y0, y1, z0, z1, corner, bevel):
    face = _footprint(x0, x1, y0, y1, corner)
    inner = face.offset(-bevel)
    profiles = [
        inner.extrude(.05).translate((0, 0, z0)),
        face.extrude(z1 - z0 - 2 * bevel).translate((0, 0, z0 + bevel)),
        inner.extrude(.05).translate((0, 0, z1 - .05))
    ]
    return M.batch_hull(profiles)


def _stop_heights():
    # Contact takes place at the outside edge of each flat top pad. The board
    # underside is 6 mm above its axle at neutral and rolls through +/-10.5 deg.
    angle = radians(10.5)
    plane = 49 + 6 / cos(angle)
    return plane + (15 - 80) * tan(angle), plane - (182 - 80) * tan(angle)


def build_base(pot_bore=8.2, jack_bore=10.4):
    if not 5.5 <= pot_bore <= 12 or not 6 <= jack_bore <= 16:
        raise ValueError("Mounting bore exceeds panel design range")
    plate = _bevelled_plate(0, 195, -44, 44, 0, 4.2, 8, .65)
    parts = [plate]

    # Low side rails stiffen the base, with an opening next to the pot and link.
    parts += [
        _side_hull([(8, 3), (187, 3), (182, 10), (13, 10)], -43, -38),
        _side_hull([(8, 3), (101, 3), (98, 10), (13, 10)], 38, 43),
        _side_hull([(153, 3), (187, 3), (182, 10), (157, 10)], 38, 43)
    ]

    for side in (-1, 1):
        y0, y1 = (-44, -38) if side < 0 else (38, 44)
        cheek = _side_hull([(51, 3), (106, 3), (89, 49), (71, 49)], y0, y1)
        cheek += _across_y(80, 49, y0, y1, 9)
        # The inboard brace is wholly below the rotating axle lugs.
        brace_y = (-38.5, -31) if side < 0 else (31, 38.5)
        brace = _side_hull([(64, 3), (97, 3), (87, 26), (74, 26)], *brace_y)
        parts += [cheek, brace]

    # Stand-offs have wide feet but a short, flat contact pad. The stop pairs
    # contact the un-ribbed strips on the underside of the treadle.
    heel_z, toe_z = _stop_heights()
    for y0, y1 in [(-29, -20), (20, 29)]:
        parts.append(_side_hull([(5, 3), (34, 3), (22, heel_z), (15, heel_z)], y0, y1))
        parts.append(_side_hull([(166, 3), (191, 3), (182, toe_z), (175, toe_z)], y0, y1))

    # Pot body lies to the left of its mounting flat; arm and link run to the
    # right. Narrow side gussets support the panel outside the body envelope.
    parts.append(_side_hull([(98, 3), (143, 3), (138, 31), (132, 35), (108, 35), (103, 31)], 22, 25))
    for x in (101, 137):
        web = M.hull_points([(xx, yy, zz) for xx in (x, x + 2.5)
                             for yy, zz in [(14, 3), (22.3, 3), (22.3, 23)]])
        parts.append(web)

    # Recess-free 3 mm jack mounting face enables panel nuts to seat directly.
    # Neither the flange nor the cable projects into the moving board envelope.
    parts.append(_side_hull([(13, 3), (64, 3), (57, 34), (51, 38), (29, 38), (23, 34)], -44, -41))
    for x in (19, 57):
        parts.append(M.hull_points([(xx, yy, zz) for xx in (x, x + 3)
                                    for yy, zz in [(-41.3, 3), (-33, 3), (-41.3, 23)]]))

    base = _union(parts)
    cuts = [
        _across_y(80, 49, -45, 45, 3.25),
        _across_y(120, 19, 20, 27, pot_bore / 2),
        # The tab can face the toe or upward, letting the solder lugs exit sideways.
        _block(120, 130.5, 21, 26, 17, 21),
        _block(118, 122, 21, 26, 19, 29.5),
        _across_y(40, 23, -45, -37, jack_bore / 2),
    ]
    return base - _union(cuts)


def build_treadle():
    plate = _bevelled_plate(5, 190, -37, 37, 55, 61, 9, .8)
    parts = [plate]

    # Stiffening ribs taper into the plate at the toe and heel; their contact
    # envelope is kept separate from the end stops and the positive-Y link.
    for y0, y1 in [(-14.5, -10), (10, 14.5)]:
        parts.append(_side_hull([(10, 55.3), (186, 55.3), (164, 49),
                                 (107, 45), (57, 45), (24, 50)], y0, y1))
    # Short bridges connect the ribs and hinge lugs to the neutral plane of
    # the deck. The faces around the pivot retain space for flat washers.
    for y0, y1 in [(-36.3, -26), (26, 36.3)]:
        lug = _across_y(80, 49, y0, y1, 8.2)
        lug += _side_hull([(63, 55.6), (96, 55.6), (86, 45), (74, 45)], y0, y1)
        parts.append(lug)
    for x0, x1 in [(68, 72), (88, 92)]:
        parts.append(_block(x0, x1, -29, 29, 50, 55.4))

    # Link and spacers fit against outside face y=32. Bolt head/locknut can
    # seat against the 6.5 mm thick lug without entering the fixed pivot bracket.
    lug_y = (25.5, 32)
    link_lug = _across_y(135, 49, *lug_y, 5.6)
    link_lug += _side_hull([(122, 55.4), (149, 55.4), (139, 46), (131, 46)], *lug_y)
    parts.append(link_lug)

    treadle = _union(parts)
    cuts = [_across_y(80, 49, -38, 38, 3.25),
            _across_y(135, 49, 24, 33, 1.70)]
    # Shallow round-ended tread slots divide the grip surface without creating
    # thin tips. The 2.3 mm wide slots are short bridges when printed face down.
    for x in range(18, 181, 11):
        groove = _footprint(x - 1.15, x + 1.15, -29, 29, 1.0)
        cuts.append(groove.extrude(1.3).translate((0, 0, 59.9)))
    return treadle - _union(cuts)
