"""Lean test for a walk network that follows the body command: with the robot standing on its walk
policy, ask robotd (dukki.bodySway) for held leans and measure what the trunk does from robot.state.
Runs on the robot.   python3 body_test.py [angle_rad=0.14] [hold_s=3.5] [out=/tmp/body_test.jsonl] [crouch_m]

With a fourth value the test is of the crouch (a walk network that follows the height, bodyB): that
depth, half of it, and the depth with a lean forward and back. The height is the odometry's, which is the
trunk above the soles by the leg joints.
"""
import json, math, select, socket, sys, time

ANGLE = float(sys.argv[1]) if len(sys.argv) > 1 else 0.14
HOLD = float(sys.argv[2]) if len(sys.argv) > 2 else 3.5
OUT = sys.argv[3] if len(sys.argv) > 3 else "/tmp/body_test.jsonl"
REST = 2.5
CROUCH = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
PHASES = [("rest", 2.0, (0, 0, 0)), ("roll +", HOLD, (0, ANGLE, 0)), ("rest", REST, (0, 0, 0)),
          ("roll -", HOLD, (0, -ANGLE, 0)), ("rest", REST, (0, 0, 0)), ("pitch +", HOLD, (0, 0, ANGLE)),
          ("rest", REST, (0, 0, 0)), ("pitch -", HOLD, (0, 0, -ANGLE)), ("rest", REST, (0, 0, 0))]

def line(o): return (json.dumps(o) + "\n").encode()

sub = socket.socket(socket.AF_UNIX); sub.connect("/run/robotd.sock")
sub.sendall(line({"jsonrpc": "2.0", "id": 1, "method": "robot.subscribe", "params": {}}))
cmd = socket.socket(socket.AF_UNIX); cmd.connect("/run/robotd.sock")
cmd.sendall(line({"jsonrpc": "2.0", "id": 7, "method": "dukki.bodySway", "params": {"z": 0.0, "roll": 0.0, "pitch": 0.0}}))
cmd.settimeout(1.0)
print("robotd answers dukki.bodySway:", cmd.recv(4096).decode().strip()[:160])

if CROUCH:
    Z = -abs(CROUCH)
    PHASES = [("rest", 2.0, (0, 0, 0)), ("down", HOLD, (Z, 0, 0)), ("rest", REST, (0, 0, 0)),
              ("half", HOLD, (Z / 2, 0, 0)), ("rest", REST, (0, 0, 0)), ("down p+", HOLD, (Z, 0, ANGLE)),
              ("rest", REST, (0, 0, 0)), ("down p-", HOLD, (Z, 0, -ANGLE)), ("rest", REST, (0, 0, 0))]
out = open(OUT, "w")
rows, buf = [], b""
start = time.monotonic(); next_send = start
bounds, t0 = [], 0.0
for name, dur, pose in PHASES:
    bounds.append((t0, t0 + dur, name, pose)); t0 += dur
while True:
    now = time.monotonic() - start
    if now >= t0: break
    idx = next(i for i, b in enumerate(bounds) if b[0] <= now < b[1])
    name, pose = bounds[idx][2], bounds[idx][3]
    if time.monotonic() >= next_send:
        cmd.sendall(line({"jsonrpc": "2.0", "method": "dukki.bodySway", "params": {"z": pose[0], "roll": pose[1], "pitch": pose[2]}}))
        next_send += 0.02
    r, _, _ = select.select([sub], [], [], max(0.0, next_send - time.monotonic()))
    if r:
        buf += sub.recv(262144)
        *lines, buf = buf.split(b"\n")
        for l in lines:
            if not l.strip(): continue
            d = json.loads(l)
            if d.get("method") != "robot.state": continue
            s = d["params"]; g = s["safety"]["gravity"]
            row = {"t": now, "i": idx, "phase": name, "g": g, "joints": s["joints"], "targets": s["targets"],
                   "policy": s.get("policy"), "ma": s.get("currents_ma"), "odom": s["odom"]["position"], "yaw": s["odom"]["yaw"], "gyro": s["imu"]["gyro"]}
            rows.append(row); out.write(json.dumps(row) + "\n")
cmd.sendall(line({"jsonrpc": "2.0", "method": "dukki.bodySway", "params": {"z": 0.0, "roll": 0.0, "pitch": 0.0}}))
out.close()

def att(g): return (math.degrees(math.atan2(-g[1], -g[2])), math.degrees(math.atan2(g[0], -g[2])))
def mean(xs): return sum(xs) / max(len(xs), 1)
print("policy states seen:", sorted({str(r["policy"]) for r in rows}), " frames:", len(rows))
print(f"asked {math.degrees(ANGLE):.1f} deg, held {HOLD} s; trunk attitude over the last 1.5 s of each phase (deg), and the change from the rest before it")
print("phase      roll   pitch |  d roll d pitch | hip roll L/R tgt (deg) | hip roll L/R pos | neck | odom mm | height mm  change | knee mA L/R")
prev = None
for i, (a, b, name, pose) in enumerate(bounds):
    sel = [r for r in rows if r["i"] == i and r["t"] >= b - 1.5]
    if not sel: continue
    ro = mean([att(r["g"])[0] for r in sel]); pi = mean([att(r["g"])[1] for r in sel])
    j = [math.degrees(mean([r["joints"][k] for r in sel])) for k in (1, 11, 5)]
    tg = [math.degrees(mean([r["targets"][k] for r in sel])) for k in (1, 11)]
    od = sel[-1]["odom"]; od0 = rows[0]["odom"]
    dist = 1000 * math.hypot(od[0] - od0[0], od[1] - od0[1])
    d = ("%+6.1f  %+6.1f" % (ro - prev[0], pi - prev[1])) if (prev and name != "rest") else "             "
    h = 1000 * mean([r["odom"][2] for r in sel])
    ma = [mean([abs(r["ma"][k]) for r in sel]) for k in (3, 13)] if sel[0].get("ma") else [0, 0]
    dh = ("%+6.1f" % (h - prev[2])) if (prev and name != "rest") else "      "
    print(f"{name:8s} {ro:+6.1f}  {pi:+6.1f} | {d} |   {tg[0]:+6.1f} {tg[1]:+6.1f}      |  {j[0]:+6.1f} {j[1]:+6.1f}  | {j[2]:+5.1f} | {dist:5.0f}   |  {h:6.1f}   {dh} | {ma[0]:4.0f} {ma[1]:4.0f}")
    if name == "rest": prev = (ro, pi, h)
