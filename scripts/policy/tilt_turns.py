"""Standing tilt at several headings on the same spot: the IMU against the legs, with the floor's slope taken out.

    cd ../microduck_rl && uv run python ../dukki/scripts/policy/tilt_turns.py heading_0.json [heading_90.json ...]

Each file is a few seconds of robot.state (stand_grab.py: the walk policy standing) with the robot standing still in one place; the
files are in order of heading, each turned a further 90 degrees the same way. Per file: the IMU's roll and
pitch, and the legs' (both soles' down in the trunk frame by forward kinematics of the joint readings, as if
both soles are flat on the floor), and their difference. The floor's slope turns with the robot's heading in
the trunk frame and averages out over 0/90/180/270 (or 0/180); what the robot carries (IMU mount, joint zeros,
uneven soles) stays put. So: the mean over the headings is the robot's own IMU-minus-legs, and what is left at
each heading is the floor.
"""
import json
import sys

import mujoco
import numpy as np

import mjlab_microduck.tasks  # noqa: F401
from mjlab_microduck.robot.dukki_constants import get_dukki_walk_spec

N = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
     "head_yaw", "head_roll", "mouth", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
m = get_dukki_walk_spec().compile()
d = mujoco.MjData(m)
qadr = {n: m.jnt_qposadr[m.joint(n).id] for n in N if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) >= 0}
tr = m.body("trunk_base").id
sites = [m.site("left_foot").id, m.site("right_foot").id]


def roll(v):
    return np.degrees(np.arctan2(v[1], -v[2]))   # + = left side down


def pitch(v):
    return np.degrees(np.arctan2(v[0], -v[2]))   # + = nose down


rows = []
for path in sys.argv[1:]:
    st = json.load(open(path))["state"]
    o = []
    for _, p in st[::5]:
        d.qpos[:] = m.qpos0
        for j, n in enumerate(N):
            if n in qadr:
                d.qpos[qadr[n]] = p["joints"][j]
        mujoco.mj_kinematics(m, d)
        R = d.xmat[tr].reshape(3, 3)
        downs = [-(R.T @ d.site_xmat[s].reshape(3, 3)[:, 2]) for s in sites]
        lg = downs[0] + downs[1]
        g = np.array(p["safety"]["gravity"])
        g /= np.linalg.norm(g)
        o.append((roll(g), pitch(g), roll(lg), pitch(lg), np.linalg.norm(p["imu"]["gyro"])))
    o = np.array(o)
    r = dict(f=path.split("/")[-1], imu_r=o[:, 0].mean(), imu_p=o[:, 1].mean(), leg_r=o[:, 2].mean(), leg_p=o[:, 3].mean(),
             sd=o[:, 0].std(), gyro=o[:, 4].mean(), policy=st[-1][1]["policy"])
    rows.append(r)
    print(f"{r['f']:16s} IMU roll {r['imu_r']:+6.2f} pitch {r['imu_p']:+6.2f} | legs roll {r['leg_r']:+6.2f} pitch {r['leg_p']:+6.2f} | "
          f"IMU-legs roll {r['imu_r'] - r['leg_r']:+6.2f} pitch {r['imu_p'] - r['leg_p']:+6.2f}   (gyro {r['gyro']:.3f}, {r['policy']})")
if len(rows) in (2, 4):
    dr = np.array([r["imu_r"] - r["leg_r"] for r in rows])
    dp = np.array([r["imu_p"] - r["leg_p"] for r in rows])
    print(f"robot's own, floor averaged out: IMU-legs roll {dr.mean():+.2f}, pitch {dp.mean():+.2f} deg (+roll = IMU says more left side down; "
          f"+pitch = IMU says more nose down)")
    print("floor at each heading, trunk frame (roll, pitch): " + ", ".join(f"({a - dr.mean():+.2f}, {b - dp.mean():+.2f})" for a, b in zip(dr, dp)))
    if len(rows) == 4:
        # Turning 90 degrees the same way each time, a plane's slope seen as (roll, pitch) rotates by 90 degrees per step.
        slope = np.hypot(dr - dr.mean(), dp - dp.mean())
        print(f"floor slope magnitude per heading: {', '.join(f'{s:.2f}' for s in slope)} deg (a plane gives the same at all four)")
