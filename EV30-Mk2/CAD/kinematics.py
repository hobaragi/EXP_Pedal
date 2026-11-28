"""Four-bar linkage in mm. Positive deck angles lift the toe; +X points to the toe."""
from math import acos, asin, atan2, cos, degrees, hypot, radians, sin

PIVOT_X, PIVOT_Z = 64., 42.
LOW_PIN_X, LOW_PIN_Z = 119., 43.
ARM = 15.
ROD = 30.
# The toe's top bevel has a 0.05 mm high finishing land. Its furthest
# full-height point is 186.2; below that, the 45-degree chamfer sets back
# cuboid material more quickly in Z than it gains in X at this tilt.
TOP_X, TOP_Z = 186.2, 58.
TOE_HEIGHT = 92.
dx, dz = TOP_X - PIVOT_X, TOP_Z - PIVOT_Z
HIGH_ANGLE = degrees(asin((TOE_HEIGHT-PIVOT_Z)/hypot(dx,dz))-atan2(dz,dx))


def deck_pin(angle):
    theta = radians(angle)
    dx, dz = LOW_PIN_X - PIVOT_X, LOW_PIN_Z - PIVOT_Z
    return PIVOT_X + dx*cos(theta) - dz*sin(theta), PIVOT_Z + dx*sin(theta) + dz*cos(theta)


MIDDLE_ANGLE = HIGH_ANGLE / 2
MID_PIN_X, MID_PIN_Z = deck_pin(MIDDLE_ANGLE)
POT_X, POT_Z = MID_PIN_X - ARM, MID_PIN_Z - ROD


def pose(angle):
    """Return upper pin, lower pin, toe-up crank angle, and rod's Y rotation."""
    ax, az = deck_pin(angle)
    dx, dz = ax-POT_X, az-POT_Z
    d = hypot(dx,dz)
    alpha = atan2(dz,dx) - acos((d*d+ARM*ARM-ROD*ROD)/(2*d*ARM))
    bx, bz = POT_X + ARM*cos(alpha), POT_Z + ARM*sin(alpha)
    return (ax, az), (bx, bz), degrees(alpha), degrees(atan2(ax-bx,az-bz))


def about_y(part, x, z, angle):
    return part.translate((-x,0,-z)).rotate((0,angle,0)).translate((x,0,z))
