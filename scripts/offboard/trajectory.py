from math import cos, pi, sin


def target(t):
    if t < 8:
        return 'takeoff', 0, 0, -1.5, pi/2
    t -= 6
    if t < 8:
        return 'hover', 0, 0, -1.5, pi/2
    if t < 13:
        return 'step', 1, 0, -1.5, pi/2
    if t < 18:
        return 'height', 1, 0, -2, pi/2
    if t < 23:
        return 'yaw', 1, 0, -2, 0
    if t < 39:
        a = 2*pi*(t-23)/16
        return 'circle', cos(a), sin(a), -2, 0
    if t < 59:
        a = 2*pi*(t-39)/20
        return 'eight', cos(a), 0.5*sin(2*a), -2, 0
    return 'hold', 1, 0, -2, 0


def offset_target(t, origin):
    phase, x, y, z, yaw = target(t)
    return phase, x + origin[0], y + origin[1], z + origin[2], yaw
