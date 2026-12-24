"""一次提交六个双臂笛卡尔路点，每圈结束后回到预备关节构型。"""

from dual_arm_client import PRESET, DualArmClient

OFFSETS = (
    (0.0060, 0.0840, 0.0720, 0.0400, -0.0250, 0.0550,
     -0.0720, -0.0480, 0.0690, -0.0575, 0.0200, -0.0500),
    (-0.0600, 0.1410, 0.0150, -0.0400, 0.0325, -0.0500,
      0.0210, -0.1110, -0.0570, 0.0275, -0.0350, 0.0300),
    (0.0150, 0.0570, -0.0840, 0.0300, 0.0500, -0.0300,
     -0.0600, -0.1350, 0.0330, 0.0500, 0.0300, 0.0750),
    (-0.0810, 0.0270, 0.0630, -0.0575, -0.0350, 0.0725,
     0.0150, -0.0618, 0.0810, -0.0450, 0.0150, -0.0625),
    (-0.0510, 0.1110, -0.0630, 0.0475, -0.0450, 0.0450,
     -0.0750, -0.0270, -0.0750, 0.0250, -0.0425, -0.0500),
    (0.0,) * 12,
)


def main():
    with DualArmClient("--once", "--blend-radius") as client:
        client.ready(ordered=True)
        client.move_joint(PRESET)
        origin = [v for pose in client.poses() for v in pose]
        waypoints = [[v + dv for v, dv in zip(origin, delta)] for delta in OFFSETS]
        while client.active:
            client.send(client.motion.move_line_waypoints, waypoints, 0.1, 0.8, client.args.blend_radius)
            client.wait()
            client.move_joint(PRESET)
            if client.args.once:
                break


if __name__ == "__main__":
    main()
