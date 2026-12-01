"""Left against right, joint by joint: how each leg servo tracks its target while walking and turning.

    python3 scripts/policy/leg_track.py RECORDING.json [--kp 1.0] [--kd 0.07] [--from 1.5]

RECORDING is a cmd_sweep.py recording (robot.state with its segment schedule). Per segment, from --from
seconds after the command starts until it stops, and per leg joint, the right leg mirrored onto the left
(every right joint's sign flipped, as the model mirrors them):

  err    mean of target minus joint, deg: a steady offset (load the servo carries, or a zero or stop)
  rms    RMS of target minus joint, deg: how far it lags on the whole
  fric   mean commanded torque against the direction of motion, N.m, over samples moving faster than
         0.5 rad/s: kp (target - joint) - kd velocity, times the sign of the velocity. Gravity and
         inertia mostly cancel over a step cycle; what is left is what the joint loses to friction
         (higher = stickier)
  mA     mean |current|
  mA/Nm  current per N.m commanded (least squares through zero): the servo's own current-to-torque, about
         1.8 A per N.m for the J288 (0.56 N.m/A); a servo that needs more current for the same command
         stands out here. Sign dropped: the bridge reports current in each servo's own direction
  r      correlation of current with the commanded torque (low: the mA/Nm figure means little)
  speed  RMS joint speed, rad/s (how much the joint moved)
"""
import argparse
import json

import numpy as np

NAMES = ["hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle"]
LEFT = [0, 1, 2, 3, 4]
RIGHT = [10, 11, 12, 13, 14]

ap = argparse.ArgumentParser()
ap.add_argument("recording")
ap.add_argument("--kp", type=float, default=1.0)
ap.add_argument("--kd", type=float, default=0.07)
ap.add_argument("--from", dest="skip", type=float, default=1.5)
a = ap.parse_args()

d = json.load(open(a.recording))
st = d["state"]
t = np.array([s[0] for s in st])
q = np.array([s[1]["joints"] for s in st], float)
tg = np.array([s[1]["targets"] for s in st], float)
v = np.array([s[1]["velocities"] for s in st], float)
cur = np.array([s[1]["currents_ma"] for s in st], float)
pol = np.array([s[1]["policy"] for s in st])


def side(idx, sign, m):
    e = (tg[m][:, idx] - q[m][:, idx]) * sign
    vel = v[m][:, idx] * sign
    tau = a.kp * e - a.kd * vel
    c = cur[m][:, idx] * sign
    out = []
    for j in range(5):
        mv = np.abs(vel[:, j]) > 0.5
        fric = float(np.mean(tau[mv, j] * np.sign(vel[mv, j]))) if mv.sum() > 10 else float("nan")
        # The bridge reports current in each servo's own direction, so the sign is dropped.
        k = abs(float(np.sum(c[:, j] * tau[:, j]) / max(np.sum(tau[:, j] ** 2), 1e-9)))
        r = abs(float(np.corrcoef(c[:, j], tau[:, j])[0, 1]))
        out.append(dict(err=np.degrees(e[:, j].mean()), rms=np.degrees(np.sqrt((e[:, j] ** 2).mean())), fric=fric,
                        ma=np.abs(c[:, j]).mean(), k=k, r=r, speed=np.sqrt((vel[:, j] ** 2).mean())))
    return out


segs = [(f"{s['set']}{s['index']} {s['cmd']}", s["start"] + a.skip, s["stop"]) for s in d["segments"]]
for name, t0, t1 in segs:
    m = (t >= t0) & (t < t1) & (pol == "walk")
    if m.sum() < 20:
        print(f"{name}: too few walk frames ({m.sum()})")
        continue
    L, R = side(LEFT, 1, m), side(RIGHT, -1, m)
    print(f"== {name}, {t1 - t0:.1f} s, {m.sum()} frames, kp {a.kp} kd {a.kd}  (left / right, right mirrored)")
    print(f"   {'joint':10s} {'err deg':>13s} {'rms deg':>11s} {'fric N.m':>13s} {'mA':>11s} {'mA/Nm':>11s} {'r':>9s} {'speed':>11s}")
    for j, n in enumerate(NAMES):
        l, r = L[j], R[j]
        print(f"   {n:10s} {l['err']:+6.1f}/{r['err']:+6.1f} {l['rms']:5.1f}/{r['rms']:5.1f} {l['fric']:+6.3f}/{r['fric']:+6.3f} "
              f"{l['ma']:5.0f}/{r['ma']:5.0f} {l['k']:5.0f}/{r['k']:5.0f} {l['r']:4.2f}/{r['r']:4.2f} {l['speed']:5.2f}/{r['speed']:5.2f}")
