"""192 x 80 mm expression pedal chassis and footboard. Lower stop is horizontal."""
from math import cos, radians, tan
from manifold3d import CrossSection as CS, Manifold as M, OpType

from kinematics import HIGH_ANGLE, POT_X, POT_Z, PIVOT_X, PIVOT_Z, about_y


def union(parts):
    return M.batch_boolean(parts, OpType.Add)


def block(x0,x1,y0,y1,z0,z1):
    return M.cube((x1-x0,y1-y0,z1-z0)).translate((x0,y0,z0))


def prism_side(profile,y0,y1):
    return CS.hull_points(profile).extrude(y1-y0).rotate((90,0,0)).translate((0,y1,0))


def cyl_y(x,z,y0,y1,r):
    return M.cylinder(y1-y0,r,circular_segments=64).rotate((-90,0,0)).translate((x,y0,z))


def footprint(x0,x1,y0,y1,r):
    inner=CS.square((x1-x0-2*r,y1-y0-2*r))
    return inner.offset(r,circular_segments=48).translate((x0+r,y0+r))


def plate(x0,x1,y0,y1,z0,z1,r,bevel):
    main=footprint(x0,x1,y0,y1,r)
    ends=main.offset(-bevel)
    return M.batch_hull([ends.extrude(.05).translate((0,0,z0)),
                         main.extrude(z1-z0-2*bevel).translate((0,0,z0+bevel)),
                         ends.extrude(.05).translate((0,0,z1-.05))])


def build_base(pot_bore=8.2,jack_bore=10.4):
    """One fixed frame. All hole parameters are finished CAD diameters."""
    if not 5.5<=pot_bore<=10 or not 6<=jack_bore<=14:
        raise ValueError('Mounting bore outside this panel design range')
    parts=[plate(0,192,-40,40,0,4.2,7,.65)]
    # Side rails tie both ends of the chassis to the axle supports.
    for y0,y1 in [(-38,-34),(33,37)]:
        parts.append(prism_side([(5,3),(187,3),(182,9),(10,9)],y0,y1))
    for y0,y1 in [(-35,-29),(26,31)]:
        support=prism_side([(39,3),(87,3),(72,42),(56,42)],y0,y1)
        parts.append(support+cyl_y(64,42,y0,y1,8))
        a,b=(-30,-24) if y0<0 else (21,27)
        parts.append(prism_side([(49,3),(80,3),(70,23),(58,23)],a,b))
    # At the lower stop the board's underside is Z52. For the upper stop
    # the heel pad contacts at X15, on an underside 10 mm above the axle.
    alpha=radians(HIGH_ANGLE)
    heel=42+10/cos(alpha)+(15-64)*tan(alpha)
    for y0,y1 in [(-29,-20),(20,29)]:
        parts.append(prism_side([(6,3),(34,3),(23,heel),(15,heel)],y0,y1))
        parts.append(prism_side([(160,3),(187,3),(177,52),(168,52)],y0,y1))
    # Shaft points outwards (+Y). The body and three solder pins sit on
    # the inboard side of the 3 mm mounting face. Two keyways accept its tab.
    x,z=POT_X,POT_Z
    panel=prism_side([(x-21,3),(x+22,3),(x+18,z+12),(x+12,z+16),
                      (x-12,z+16),(x-18,z+12)],17,20)
    parts.append(panel)
    for side in (x-19,x+16.5):
        parts.append(M.hull_points([(u,y,h) for u in (side,side+2.5)
                                    for y,h in [(9,3),(17.3,3),(17.3,z+4)]]))
    # Recessed end-facing jack, centre (x8,y0,z19); 3 mm seat ends at x11.
    # The body has clearance inboard and the jack nut sits behind the x=0 edge.
    parts.append(M.hull_points([(u,y,h) for u in (8,11) for y,h in
                               [(-17,3),(17,3),(17,22),(12,31),(-12,31),(-17,22)]]))
    for y in (-16,13.5):
        parts.append(M.hull_points([(u,v,h) for v in (y,y+2.5)
                                   for u,h in [(10,3),(25,3),(10,24)]]))
    cuts=[cyl_y(64,42,-37,34,3.25),cyl_y(x,z,16,21,pot_bore/2),
          block(x,x+10.5,16,21,z-2,z+2),block(x-2,x+2,16,21,z,z+10.5),
          M.cylinder(5,jack_bore/2,circular_segments=64).rotate((0,90,0)).translate((7,0,19))]
    return union(parts)-union(cuts)


def build_treadle(angle=0.):
    parts=[plate(5,187,-35,35,52,58,9,.8)]
    for y0,y1 in [(-13.5,-9),(9,13.5)]:
        parts.append(prism_side([(11,52.4),(182,52.4),(160,46),(102,43),
                                 (54,43),(27,48)],y0,y1))
    # Spacer/washer gap between the axle support and lug is 1.7 mm per side.
    for y0,y1 in [(-27.3,-18.3),(15.3,24.3)]:
        parts.append(cyl_y(64,42,y0,y1,7.6)+
                     prism_side([(49,52.5),(79,52.5),(69,38.4),(59,38.4)],y0,y1))
    for a,b in [(53,57),(71,75)]:
        parts.append(block(a,b,-21,19,46.8,52.5))
    parts.append(cyl_y(119,43,20.5,27,5.4)+
                 prism_side([(105,52.4),(133,52.4),(123,40),(115,40)],20.5,27))
    cuts=[cyl_y(64,42,-30,30,3.25),cyl_y(119,43,19,29,1.70)]
    for x in range(17,179,11):
        cuts.append(footprint(x-1.15,x+1.15,-27,27,1).extrude(1.4).translate((0,0,56.9)))
    low=union(parts)-union(cuts)
    return about_y(low,PIVOT_X,PIVOT_Z,-angle)
