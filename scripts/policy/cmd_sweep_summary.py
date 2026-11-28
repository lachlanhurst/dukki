"""Summarise a command sweep (cmd_sweep.py on the robot, or microduck_rl's dukki_cmd_sweep.py in simulation).

    cd ../microduck_rl && uv run python ../dukki/scripts/policy/cmd_sweep_summary.py robot.json [more.json] [--sim sim.json]
    uv run python ../dukki/scripts/policy/cmd_sweep_summary.py --sim sim.json          # simulation alone

Per segment, on each axis the command moves (forward, sideways, turn):
- got: the mean over the steady part (from 1.5 s after the step to the stop), and got/asked;
- rise: seconds from the step until the 0.3 s average first reaches 63 % of that mean ("-" when the mean is
  under a quarter of the command, which is a dead zone, not a slow answer);
- coast: what the robot still travels (m) or turns (deg) after the command goes back to zero, and the
  seconds until the 0.3 s average falls under 37 % of the mean;
- off-axis: the other axes' steady means, e.g. turning while asked to walk straight;
- trunk roll/pitch rate RMS while steady (deg/s), how hard the camera gets shaken.

Robot speeds come from the legs: the stance foot's velocity in the trunk frame (forward kinematics of the
measured joints on the walk model, the gyro for the trunk's rotation), the lower foot along gravity being the
stance foot, made horizontal (dukki scratch/policies/fk_speed.py's method). Foot slip reads as less speed.
The turn rate is the gyro about the vertical. Simulation figures are the body's true velocities, averaged
over many robots per segment, with the spread between robots and the share that responded at all.
"""
import argparse
import json

import numpy as np

STEADY_FROM = 1.5   # s after the step
SMOOTH_S = 0.3      # about one step; the stride's own ripple is averaged out
AXES = ("vx", "vy", "wz")


def smooth(x, dt):
    n = max(1, int(round(SMOOTH_S / dt)))
    k = np.ones(n) / n
    pad = np.concatenate([np.full(n, x[0]), x, np.full(n, x[-1])])
    return np.convolve(pad, k, mode="same")[n:-n]


def segment_metrics(t, sig, start, stop, asked, dt, end=None):
    """One axis of one segment: t and sig are the whole recording's (or the segment's own) time and signal."""
    end = stop + 3.0 if end is None else end
    w = (t >= start + STEADY_FROM) & (t < stop)
    if w.sum() < 5:
        return None
    got = float(np.mean(sig[w]))
    s = smooth(sig, dt)
    res = {"asked": asked, "got": got, "ratio": got / asked if asked else None, "rise": None, "coast": None, "stop_s": None,
           "wobble": float(np.std(s[w]))}
    if asked and abs(got) >= 0.25 * abs(asked) and np.sign(got) == np.sign(asked):
        a = np.nonzero((t >= start) & (t < stop) & (s * np.sign(got) >= 0.63 * abs(got)))[0]
        if len(a):
            res["rise"] = float(t[a[0]] - start)
        after = (t >= stop) & (t < end)
        if after.sum() > 2:
            res["coast"] = float(np.sum(sig[after]) * dt)
            b = np.nonzero(after & (s * np.sign(got) < 0.37 * abs(got)))[0]
            res["stop_s"] = float(t[b[0]] - stop) if len(b) else None
    return res


def main_axis(cmd):
    return "wz" if cmd[2] else ("vy" if cmd[1] else "vx")


def robot_segments(path):
    """Per-segment metrics from a cmd_sweep.py recording."""
    import mujoco

    import mjlab_microduck.tasks  # noqa: F401
    from mjlab_microduck.robot.dukki_constants import get_dukki_walk_spec

    names = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle", "neck_pitch", "head_pitch",
             "head_yaw", "head_roll", "mouth", "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee",
             "right_ankle"]
    m = get_dukki_walk_spec().compile()
    d = mujoco.MjData(m)
    qadr = {n: m.jnt_qposadr[m.joint(n).id] for n in names if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) >= 0}
    trunk = m.body("trunk_base").id
    feet = [m.site("left_foot").id, m.site("right_foot").id]

    rec = json.load(open(path))
    st = [s for s in rec["state"] if "gyro" in s[1].get("imu", {}) and "move" in s[1]]
    t = np.array([s[0] for s in st])
    q = np.array([s[1]["joints"] for s in st])
    gyro = np.array([s[1]["imu"]["gyro"] for s in st])
    grav = np.array([s[1]["safety"]["gravity"] for s in st])
    app = np.array([s[1]["move"]["applied"] for s in st])
    pol = np.array([str(s[1]["policy"]) for s in st])
    dt = float(np.median(np.diff(t)))
    P = np.zeros((len(t), 2, 3))
    for i in range(len(t)):
        d.qpos[:] = m.qpos0
        for j, n in enumerate(names):
            if n in qadr:
                d.qpos[qadr[n]] = q[i, j]
        mujoco.mj_kinematics(m, d)
        R = d.xmat[trunk].reshape(3, 3)
        for k, s in enumerate(feet):
            P[i, k] = R.T @ (d.site_xpos[s] - d.xpos[trunk])
    dP = np.gradient(P, dt, axis=0)   # the frames are ~evenly spaced; a repeated timestamp would make a time-based gradient infinite
    g = grav / np.linalg.norm(grav, axis=1, keepdims=True)      # down, trunk frame
    fwd = np.array([1.0, 0.0, 0.0]) - g[:, :1] * g
    fwd /= np.linalg.norm(fwd, axis=1, keepdims=True)
    side = np.array([0.0, 1.0, 0.0]) - g[:, 1:2] * g
    side /= np.linalg.norm(side, axis=1, keepdims=True)
    depth = np.einsum("tkc,tc->tk", P, g)
    stance = np.argmax(depth, axis=1)
    clear = np.abs(depth[:, 0] - depth[:, 1]) > 0.004
    each = -dP - np.cross(gyro[:, None, :], P)                 # (T, 2, 3): the trunk's velocity if that foot is planted
    # A clear stance foot: the lower one. Both feet down (standing, double support): their mean.
    vb = np.where(clear[:, None], each[np.arange(len(t)), stance], each.mean(axis=1))
    sig = {"vx": np.einsum("tc,tc->t", vb, fwd), "vy": np.einsum("tc,tc->t", vb, side),
           "wz": -np.einsum("tc,tc->t", gyro, g)}
    out = []
    for seg in rec["segments"]:
        start, stop = seg["start"], seg["stop"]
        if start >= t[-1]:
            break
        w = (t >= start + STEADY_FROM) & (t < stop)
        row = {"set": seg["set"], "index": seg["index"], "cmd": seg["cmd"], "n": 1,
               "falls": int(any(s[1]["safety"].get("fallen") for s in st if start <= s[0] < stop + rec["gap"])),
               "applied": app[w].mean(0).tolist() if w.any() else None,
               "policy": sorted(set(pol[(t >= start) & (t < stop)].tolist())),
               "trunk_rms": np.degrees(np.sqrt(np.mean(gyro[w, :2] ** 2, axis=0))).tolist() if w.any() else None}
        for k, a in enumerate(AXES):
            row[a] = segment_metrics(t, sig[a], start, stop, seg["cmd"][k], dt, stop + rec["gap"])
        out.append(row)
    return {"source": path, "ended": rec.get("ended"), "segments": out}


def fmt_axis(r, a, unit):
    if r is None:
        return "-"
    k = 57.2958 if a == "wz" and unit == "deg" else 1.0
    s = f"{r['got']:+.2f}"
    if r["ratio"] is not None:
        s += f" ({r['ratio']:.2f})"
    s += f" rise {r['rise']:.2f}" if r["rise"] is not None else " rise -"
    if r["coast"] is not None:
        s += f" coast {r['coast'] * k:+.{0 if k > 1 else 2}f}"
    return s


def show(res, label):
    print(f"== {label}" + (f" ({res['ended']})" if res.get("ended") else ""))
    print(f"   {'segment':<10} {'asked vx vy wz':<18} {'main axis: got (ratio) rise s, coast m or deg':<44} {'off-axis':<22} extra")
    for r in res["segments"]:
        c = r["cmd"]
        ma = main_axis(c)
        main = fmt_axis(r[ma], ma, "deg")
        if c[0] and c[2]:   # arcs: forward speed too
            main = f"wz {main}; vx {r['vx']['got']:+.2f}" if r["vx"] else main
        off = " ".join(f"{a} {r[a]['got']:+.2f}" for a in AXES if a != ma and not (a == "vx" and c[0]) and r[a])
        extra = []
        if r.get("spread") is not None:
            extra.append(f"spread {r['spread']:.2f}")
        if r.get("responded") is not None:
            extra.append(f"responded {r['responded'] * 100:.0f}%")
        if r.get("falls"):
            extra.append(f"falls {r['falls']}/{r['n']}")
        if r.get("trunk_rms"):
            extra.append(f"trunk r/p {r['trunk_rms'][0]:.0f}/{r['trunk_rms'][1]:.0f} deg/s")
        if r.get("head_rms"):
            extra.append("head " + "/".join(f"{v:.0f}" for v in r["head_rms"]))
        if r.get("policy") and r["policy"] != ["walk"]:
            extra.append(f"policy {'/'.join(r['policy'])}")
        print(f"   {r['set'] + str(r['index']):<10} {c[0]:+.2f} {c[1]:+.2f} {c[2]:+.2f}   {main:<44} {off:<22} {', '.join(extra)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("robot", nargs="*", help="cmd_sweep.py recordings")
    ap.add_argument("--sim", action="append", default=[], help="dukki_cmd_sweep.py --json output")
    ap.add_argument("--json", help="write the robot recordings' metrics here")
    args = ap.parse_args()
    out = []
    for p in args.robot:
        res = robot_segments(p)
        show(res, p)
        out.append(res)
    for p in args.sim:
        res = json.load(open(p))
        show(res, f"{p}: {res['checkpoint'].split('/')[-1]}, friction {res['env'].get('DUKKI_FRICTION', 'task default')}")
    if args.json:
        json.dump(out, open(args.json, "w"), indent=1)


if __name__ == "__main__":
    main()
