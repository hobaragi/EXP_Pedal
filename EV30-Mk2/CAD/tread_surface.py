"""Single-material tread, including an inset fluted field and its formed rim (mm)."""
from functools import lru_cache

from manifold3d import CrossSection, Manifold, OpType


def _outline():
    # A narrower heel blends into the forefoot along one tangent on each side.
    corners = [(15, 20.9, 10), (162, 22, 13), (175, 22, 12)]
    arcs = [CrossSection.circle(radius, circular_segments=48).translate((x, side*y))
            for x, y, radius in corners for side in (-1, 1)]
    return CrossSection.batch_hull(arcs)


def _section_at(outline, inset, z):
    return outline.offset(-inset).extrude(.02).translate((0, 0, z))


def _loft(levels):
    return Manifold.batch_hull(levels)


def _curved_flute(x):
    """A shallow sweep across the width with printable 45-degree shoulders."""
    sections = []
    for y in (-36, -24, -12, 0, 12, 24, 36):
        center = x + 1.75 * (y / 30)**2
        sections.append([(center+dx, y, z) for dx, z in
                         [(-.92, 56.67), (.92, 56.67), (2.52, 58.27), (-2.52, 58.27)]])
    # Adjacent sections meet on whole, identical end faces. A common cutter
    # across the grip makes its relief flow right out to the bevelled edges.
    spans = [Manifold.hull_points(a+b) for a, b in zip(sections, sections[1:])]
    return Manifold.batch_boolean(spans, OpType.Add)


@lru_cache(maxsize=1)
def build_deck_skin():
    outline = _outline()
    outer = _loft([_section_at(outline, .55, 52), _section_at(outline, 0, 52.55),
                   _section_at(outline, 0, 57.18), _section_at(outline, .8, 57.98)])
    # Wash of material below the sloping pocket ties the grip and edge rim
    # into one part. Both top lands meet the bed when the deck is printed inverted.
    pocket = _loft([_section_at(outline, 3.02, 56.4), _section_at(outline, 2.22, 57.20),
                    _section_at(outline, 2.22, 58.1)])
    pad = _loft([_section_at(outline, 4.34, 56.35), _section_at(outline, 4.34, 57.08),
                 _section_at(outline, 5.24, 57.98)])
    flutes = Manifold.batch_boolean([_curved_flute(x) for x in range(16, 182, 10)], OpType.Add)

    skirt = (outline.offset(-.60) - outline.offset(-2.85)).extrude(7).translate((0, 0, 46))
    skirt_side = CrossSection.hull_points([(22, 52.2), (167, 52.2), (158, 50),
                                          (133, 48.4), (97, 47.8), (54, 48.5), (31, 50.4)])
    skirt = skirt ^ skirt_side.extrude(76).rotate((90, 0, 0)).translate((0, 38, 0))
    axle_relief = (Manifold.cylinder(76, 9.35, circular_segments=56)
                   .rotate((-90, 0, 0)).translate((64, -38, 42)))
    return ((outer - pocket) + (pad - flutes) + (skirt - axle_relief)).simplify(1e-6)
