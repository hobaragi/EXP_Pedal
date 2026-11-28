"""Single-output expression pedal clamp and rigid link at the requested deck angle."""
from math import sqrt
from manifold3d import Manifold as M
from kinematics import ARM, ROD, POT_X, POT_Z, about_y, pose


def cyl_y(x,z,y0,y1,r):
    return M.cylinder(y1-y0,r,circular_segments=72).rotate((-90,0,0)).translate((x,y0,z))


def box(x0,x1,y0,y1,z0,z1):
    return M.cube((x1-x0,y1-y0,z1-z0)).translate((x0,y0,z0))


def strap(p,r,q,s,y0,y1):
    return (cyl_y(*p,y0,y1,r)+cyl_y(*q,y0,y1,s)).hull()


def build_crank(shaft_d=6.0,angle=0.0):
    if not 5.5<=shaft_d<=6.5:
        raise ValueError('This split clamp accepts shafts between 5.5 and 6.5 mm.')
    # Panel outer face is y=18.8. The nominal 15 mm shaft ends at y=30.8.
    # The panel nut clears the flat crank face. A 45-degree entry to the shaft
    # bore prints face-down without a blind ledge under the clamping surface.
    bore_r = (shaft_d + .2) / 2
    entry = M.cylinder(.5,bore_r+.5,bore_r,circular_segments=72).rotate((-90,0,0)).translate((0,23,0))
    screw_y = 29.2
    arm=strap((0,0),8.3,(ARM,0),4,23,27)
    collar=cyl_y(0,0,23,36.5,6.8)
    ears=box(-12,-2.9,23,36.5,-6.2,6.2)
    # Reinforce the thin outside corner of the hex pocket, clear of the side rail.
    ears+=box(-13.1,-11.5,23,32.5,-6.2,6.2)
    screw=M.cylinder(15,1.68,circular_segments=48).translate((-8.2,screw_y,-7.5))
    nut=M.cylinder(4.6,5.8/sqrt(3),circular_segments=6).translate((-8.2,screw_y,-8.1))
    clamp=(arm+collar+ears-cyl_y(0,0,22,37,bore_r)-entry
           -box(-14,0,22,37,-.70,.70)-screw-nut-cyl_y(ARM,0,22,28,1.7))
    crank_angle=pose(angle)[2]
    return clamp.rotate((0,-crank_angle,0)).translate((POT_X,0,POT_Z))


def build_link(angle=0.0):
    rod=strap((0,0),3.65,(0,ROD),3.65,27.6,31.6)
    rod=rod-cyl_y(0,0,27,32,1.7)-cyl_y(0,ROD,27,32,1.7)
    _,(bx,bz),_,rod_angle=pose(angle)
    return rod.rotate((0,rod_angle,0)).translate((bx,0,bz))
