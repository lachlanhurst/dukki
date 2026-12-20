"""What the robot did each time it went stiff or the policy took it, in a boot_record.py recording
(or a record.py one): per half second for the first seconds after each start, the network, the trunk's
peak rate and tilt, the leg target that jumped most in one tick, the joint that moved fastest, peak
current, the loop's timing and the pad's command.

    scp root@microduck.local:/var/tmp/bootrec/<boot>.jsonl.gz .
    python3 scripts/policy/boot_summary.py <boot>.jsonl.gz [seconds after each start=12]
"""
import gzip, json, math, sys, zlib

NAMES = ["l_hyaw", "l_hroll", "l_hpitch", "l_knee", "l_ankle", "neck", "hpitch", "hyaw", "hroll", "mouth",
         "r_hyaw", "r_hroll", "r_hpitch", "r_knee", "r_ankle"]
LEGS = [0, 1, 2, 3, 4, 10, 11, 12, 13, 14]
path = sys.argv[1]
AFTER = float(sys.argv[2]) if len(sys.argv) > 2 else 12.0


def frames():
    opener = gzip.open if path.endswith(".gz") else open
    try:
        with opener(path, "rt") as f:
            for line in f:
                try:
                    yield json.loads(line)
                except ValueError:
                    return  # the line a power cut left half written
    except (EOFError, zlib.error, gzip.BadGzipFile):
        return  # a file still being written, or cut off


F = list(frames())
if not F:
    sys.exit("no frames")
t0 = F[0]["t"]
print(f"{len(F)} frames, {F[-1]['t'] - t0:.0f} s, from monotonic {t0:.1f} (journalctl -o short-monotonic)")

# Label changes, and the starts: leaving "held" for anything.
segs, prev = [], None
for i, f in enumerate(F):
    lab = f["s"]["policy"]
    if lab != prev:
        segs.append((i, lab))
        prev = lab
print("labels: " + " ".join(f"{lab}@{F[i]['t'] - t0:.1f}" for i, lab in segs))
starts = [i for k, (i, lab) in enumerate(segs) if k > 0 and segs[k - 1][1] == "held"]


def tilt(s):
    g = s["safety"]["gravity"]
    return math.degrees(math.acos(max(-1.0, min(1.0, -g[2]))))


for i0 in starts:
    ts = F[i0]["t"]
    print(f"\n== start at {ts - t0:.1f} s (monotonic {ts:.1f}): {F[i0]['s']['policy']}")
    print(" from  label   rate max  tilt   target jump (deg/tick)   fastest joint (deg/s)  peak mA  missed  compute/cmd age/imu age max (ms)  pad requested")
    w_end = ts + AFTER
    k = i0
    step = 0.5
    t = ts
    while t < w_end and k < len(F):
        w = []
        while k < len(F) and F[k]["t"] < t + step:
            w.append(k)
            k += 1
        t += step
        if not w:
            continue
        S = [F[j]["s"] for j in w]
        labs = sorted({s["policy"] for s in S})
        rate = max(math.sqrt(sum(x * x for x in s["imu"]["gyro"])) for s in S)
        tl = max(tilt(s) for s in S)
        jump, jj = 0.0, 0
        fast, fj = 0.0, 0
        for j in w:
            if j == 0:
                continue
            a, b = F[j - 1], F[j]
            dt = max(1e-3, b["t"] - a["t"])
            for n in LEGS:
                d = abs(math.degrees(b["s"]["targets"][n] - a["s"]["targets"][n]))
                if d > jump:
                    jump, jj = d, n
            for n in range(15):
                v = abs(math.degrees(b["s"]["joints"][n] - a["s"]["joints"][n])) / dt
                if v > fast:
                    fast, fj = v, n
        cur = max(max(s["currents_ma"]) for s in S)
        missed = S[-1]["loop"]["missed"] - F[max(0, w[0] - 1)]["s"]["loop"]["missed"]
        tm = [s["loop"].get("timing", {}) for s in S]
        mx = lambda key: max((x.get(key, 0) for x in tm), default=0) / 1000
        req = S[-1].get("move", {}).get("requested", [0, 0, 0])
        print(f"{F[w[0]]['t'] - ts:5.1f}  {','.join(labs):7} {rate:6.2f}  {tl:5.1f}   {jump:5.1f} {NAMES[jj]:9}        "
              f"{fast:6.0f} {NAMES[fj]:9}   {cur:6.0f}  {missed:5d}   {mx('compute_us'):5.1f} / {mx('command_age_us'):5.1f} / {mx('imu_age_us'):5.1f}"
              f"      [{req[0]:+.2f} {req[1]:+.2f} {req[2]:+.2f}]")
