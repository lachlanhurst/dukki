#!/usr/bin/env python3
"""The head IMU's mount against the depth sensor, from recordings: the quaternion for
`autod --head-imu-mount` (`--floor-derived-m`).

    python3 scripts/policy/head_imu_mount.py SESSION [SESSION ...] [--leave-one-out]

A session is map_record.py's, made with the head IMU on (`[head_imu] enabled = true` in
robotd.toml), so it holds state.jsonl, tof.jsonl and head_imu.jsonl. The robot should stand still
over open floor for a second or two now and then, with its head in different poses: the more the
head's pose varies between the rests, the better the mount is pinned down.

How: in every depth frame taken at rest, fit a plane to the floor returns, in the depth sensor's
frame as the kinematics have it (`frames.tof` of robot.state). Its normal is "up" as the sensor
sees it. The head IMU says where up is in its own axes. The rotation that takes the one set of
vectors onto the other (Kabsch) is the mount, and it takes in whatever the sensor's own seat is
off by, which is what the floor rule wants: up as the depth sensor has it.

Printed: how many rest frames, how well the mount fits them (the angle left between the two
"up"s), how well the rests pin it down (the three singular values: a small third one means the
head barely moved between rests, and the turn about the common "up" is then loose), and the
quaternion, w,x,y,z. `--leave-one-out` also solves it without each session in turn and says how
far that mount puts up from the floor's normal in the session left out.
"""
import json
import math
import sys

import numpy as np

LAG_S = 0.050          # a depth frame is paired with the robot this long before its stamp
REST_S = 1.5           # at rest: no walk asked for this long,
REST_GYRO = 0.05       # and the head turning slower than this, rad/s
TRIM_DEG = 3.0         # a rest frame further than this from the first fit is left out of the second
HALF = math.radians(22.5 - 45 / 16)
STEP = 2 * HALF / 7
BEAM = np.array([[math.cos(HALF - (i // 8) * STEP) * math.cos(HALF - (i % 8) * STEP),
                  math.cos(HALF - (i // 8) * STEP) * math.sin(HALF - (i % 8) * STEP),
                  math.sin(HALF - (i // 8) * STEP)] for i in range(64)])
ROW, COL = np.arange(64) // 8, np.arange(64) % 8


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quat(m):
    """The rotation matrix as w,x,y,z, w positive."""
    w = math.sqrt(max(0.0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    x = math.sqrt(max(0.0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2
    y = math.sqrt(max(0.0, 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2
    z = math.sqrt(max(0.0, 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2
    big = max((w, 0), (x, 1), (y, 2), (z, 3))[1]
    if big == 0:
        x, y, z = math.copysign(x, m[2, 1] - m[1, 2]), math.copysign(y, m[0, 2] - m[2, 0]), math.copysign(z, m[1, 0] - m[0, 1])
    elif big == 1:
        w, y, z = math.copysign(w, m[2, 1] - m[1, 2]), math.copysign(y, m[0, 1] + m[1, 0]), math.copysign(z, m[0, 2] + m[2, 0])
    elif big == 2:
        w, x, z = math.copysign(w, m[0, 2] - m[2, 0]), math.copysign(x, m[0, 1] + m[1, 0]), math.copysign(z, m[1, 2] + m[2, 1])
    else:
        w, x, y = math.copysign(w, m[1, 0] - m[0, 1]), math.copysign(x, m[0, 2] + m[2, 0]), math.copysign(y, m[1, 2] + m[2, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q) * (1 if w >= 0 else -1)


def kabsch(to, of):
    """The rotation R with R @ of[i] nearest to[i], and the singular values."""
    u, s, vt = np.linalg.svd(to.T @ of)
    d = np.sign(np.linalg.det(u @ vt))
    return u @ np.diag([1, 1, d]) @ vt, s


def floor_normal(points, good, height, along, up):
    """The floor plane's normal over the returns that are about where the floor should be."""
    m = good & (np.abs(height) < 0.05) & (along < 0.6) & (along > 0.1)
    n = out = None
    for _ in range(4):
        if m.sum() < 12 or len(set(ROW[m])) < 3 or len(set(COL[m])) < 4:
            return None
        c = points[m].mean(0)
        n = np.linalg.svd(points[m] - c, full_matrices=False)[2][2]
        n = n if n @ up > 0 else -n
        out = (points - c) @ n
        again = good & (np.abs(out) < 0.012) & (along < 0.9) & (along > 0.1)
        if (again == m).all():
            break
        m = again
    return n if np.sqrt((out[m] ** 2).mean()) <= 0.006 else None


def rests(session):
    """(floor normal in the sensor's frame, up in the head IMU's axes) for every frame at rest."""
    t, up, height, moving, r_tof, p_tof = [], [], [], [], [], []
    for line in open(f"{session}/state.jsonl"):
        p = json.loads(line)["params"]
        g = np.array(p["safety"]["gravity"])
        asked = p["move"]["requested"]
        ok = p["policy"] == "walk" and not p["safety"]["fallen"] and not p["safety"]["limp"]
        z = p["odom"]["position"][2]
        t.append(p["t_ns"] * 1e-9)
        up.append(-g / np.linalg.norm(g))
        height.append(z if z > 0.02 else 0.12)
        moving.append(not ok or abs(asked[0]) > 0.01 or abs(asked[1]) > 0.01 or abs(asked[2]) > 0.05)
        r_tof.append(rot(p["frames"]["tof"]["quat"]))
        p_tof.append(p["frames"]["tof"]["pos"])
    t, up, height, p_tof = np.array(t), np.array(up), np.array(height), np.array(p_tof)
    since, last = np.zeros(len(t)), -1e9
    for i in range(len(t)):
        if moving[i]:
            last = t[i]
        since[i] = t[i] - last
    imu = []
    for line in open(f"{session}/head_imu.jsonl"):
        p = json.loads(line)["params"]
        axis = rot(p["quat"])[2, :]
        accel = np.array(p["accel"])
        imu.append([p["t_ns"] * 1e-9, np.linalg.norm(p["gyro"]), *(axis if axis @ accel > 0 else -axis)])
    imu = np.array(imu)
    out = []
    for line in open(f"{session}/tof.jsonl"):
        p = json.loads(line)["params"]
        at = p["t_ns"] * 1e-9 - LAG_S
        i = min(np.searchsorted(t, at), len(t) - 1)
        if i > 0 and at - t[i - 1] < t[i] - at:
            i -= 1
        j = min(np.searchsorted(imu[:, 0], at), len(imu) - 1)
        if since[i] < REST_S or abs(imu[j, 0] - at) > 0.05 or imu[j, 1] > REST_GYRO:
            continue
        d = np.array(p["distance_mm"], float) / 1000
        good = np.isin(p["status"], (5, 9)) & (d > 0.02) & (np.array(p["sigma_mm"], float) <= 5)
        points = BEAM * (d / BEAM[:, 0])[:, None]
        up_s = r_tof[i].T @ up[i]
        rise = points @ up_s
        along = np.sqrt(np.maximum((points ** 2).sum(1) - rise ** 2, 0))
        n = floor_normal(points, good, height[i] + up[i] @ p_tof[i] + rise, along, up_s)
        if n is not None:
            out.append((n, imu[j, 2:5] / np.linalg.norm(imu[j, 2:5])))
    return np.array([o[0] for o in out]).reshape(-1, 3), np.array([o[1] for o in out]).reshape(-1, 3)


def off_deg(mount, normals, ups):
    return np.degrees(np.arccos(np.clip(np.sum((ups @ mount.T) * normals, axis=1), -1, 1)))


def main():
    sessions = [a for a in sys.argv[1:] if not a.startswith("--")]
    if not sessions:
        sys.exit(__doc__)
    data = {s: rests(s) for s in sessions}
    for s, (n, a) in data.items():
        print(f"{len(n):5d} rest frames in {s}")
    normals = np.concatenate([d[0] for d in data.values()])
    ups = np.concatenate([d[1] for d in data.values()])
    if len(normals) < 30:
        sys.exit("too few rest frames with a clean floor in them")
    mount, sv = kabsch(normals, ups)
    # Once more without the frames that fit worst: a floor plane off a dozen returns can be
    # degrees out, and a rest can begin before the robot has stopped swaying.
    keep = off_deg(mount, normals, ups) < TRIM_DEG
    normals, ups = normals[keep], ups[keep]
    mount, sv = kabsch(normals, ups)
    left = off_deg(mount, normals, ups)
    print(f"mount from {len(normals)} rest frames ({int((~keep).sum())} more than {TRIM_DEG:.0f} deg off left out): up is left {np.median(left):.2f} deg off the floor's normal (median; 95 %: {np.percentile(left, 95):.2f})")
    print(f"how well the rests pin it down: singular values {' '.join(f'{v / sv[0]:.4f}' for v in sv)} of the first")
    axis_angle = 2 * math.degrees(math.acos(min(1.0, quat(mount)[0])))
    print(f"a turn of {axis_angle:.1f} deg")
    print("--head-imu-mount=" + ",".join(f"{v:.5f}" for v in quat(mount)))
    if "--leave-one-out" in sys.argv and len(sessions) > 1:
        for s in sessions:
            others = [k for k in sessions if k != s]
            m, _ = kabsch(np.concatenate([data[k][0] for k in others]), np.concatenate([data[k][1] for k in others]))
            if len(data[s][0]):
                e = off_deg(m, *data[s])
                print(f"  without {s.rstrip('/').split('/')[-1]}: its own rests then read {np.median(e):.2f} deg off (95 %: {np.percentile(e, 95):.2f})")


if __name__ == "__main__":
    main()
