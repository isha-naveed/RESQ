"""Poses one person in the earthquake world (scripted animation only, no AI).

The director writes "standing", "fall" or "lying" into this robot's customData.
Webots does not move a Skin when a Supervisor moves its parent at run time, so
standing and falling are done with the skeleton's root bone.
"""
import math

from controller import Robot

LYING_HIPS = (0.0, 0.692, -0.04)      # the model's rest pose lies flat on its back
STANDING_HIPS = (0.0, 0.50, 0.602)    # same skeleton, upright above the robot origin
FALL_S = 1.1
ARM_DOWN = 1.3


def quat(a):
    x, y, z, angle = a
    n = math.sqrt(x * x + y * y + z * z) or 1.0
    s = math.sin(angle / 2) / n
    return (math.cos(angle / 2), x * s, y * s, z * s)


def mul(a, b):
    w, x, y, z = a
    W, X, Y, Z = b
    return (w * W - x * X - y * Y - z * Z, w * X + x * W + y * Z - z * Y,
            w * Y - x * Z + y * W + z * X, w * Z + x * Y - y * X + z * W)


def axis_angle(q):
    w, x, y, z = q
    n = math.sqrt(x * x + y * y + z * z)
    return [0.0, 0.0, 1.0, 0.0] if n < 1e-9 else [x / n, y / n, z / n, 2 * math.atan2(n, w)]


def main():
    robot = Robot()
    dt = int(robot.getBasicTimeStep())
    skin = robot.getDevice("skin")
    if skin is None:
        return
    bones = {skin.getBoneName(i).lower(): i for i in range(skin.getBoneCount())}
    root = bones.get("hips", 0)
    fore = bones.get("rightforearm")
    robot.step(dt)
    rest = quat(skin.getBoneOrientation(root, True)[0:4])
    for side, sign in (("left", 1), ("right", 1)):
        if side + "arm" in bones:
            skin.setBoneOrientation(bones[side + "arm"], [0, 0, 1, sign * ARM_DOWN], False)

    def pose(k):
        """k = 0 upright, k = 1 flat on the floor."""
        up = quat((1, 0, 0, (1.0 - k) * math.pi / 2))
        skin.setBoneOrientation(root, axis_angle(mul(up, rest)), True)
        skin.setBonePosition(root, [s + (l - s) * k for s, l in zip(STANDING_HIPS, LYING_HIPS)], True)

    shown, fall_start = None, None
    while robot.step(dt) != -1:
        mode = robot.getCustomData() or "lying"
        if mode == "standing" and shown != 0.0:
            shown = 0.0
            pose(shown)
        elif mode == "fall":
            fall_start = robot.getTime() if fall_start is None else fall_start
            a = min(1.0, (robot.getTime() - fall_start) / FALL_S)
            if shown != 1.0:
                shown = a * a
                pose(shown)
        elif mode == "lying":
            if shown != 1.0:
                shown = 1.0
                pose(shown)
            if fore is not None:          # weak hand movement from someone trapped
                skin.setBoneOrientation(fore, [0, 0, 1, 0.35 + 0.3 * math.sin(robot.getTime() * 1.7)], False)


if __name__ == "__main__":
    main()
