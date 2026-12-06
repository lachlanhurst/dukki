"""Odometry test: walk a scripted course and compare robotd's contact odometry with tape-measured
toe marks on the floor. Runs on the robot, needs a terminal for the Enter prompts.

    scp scripts/policy/odom_test.py root@microduck.local:/root/
    ssh -t root@microduck.local python3 /root/odom_test.py COURSE [--no-hold]
    ssh -t root@microduck.local python3 /root/odom_test.py custom VX VY VYAW SECONDS
    ssh root@microduck.local python3 /root/odom_test.py wall FILE...      (the wall heading again)
    ssh root@microduck.local python3 /root/odom_test.py compare FILE xLs yLs xRs yRs xLe yLe xRe yRe

Courses (speeds are robot.move commands; Dukki walks about 0.1 m/s at 0.15):
    fwd      vx 0.15 for 10 s, about 1.1 m
    back     vx -0.15 for 6 s
    left     vy 0.2 for 5 s          right   vy -0.2 for 5 s
    turnl    vyaw 1.0 to 360 deg     turnr   vyaw -1.0 to -360 deg  (closed on the IMU heading)
    turnl3   three turns left        turnr3  three right (a heading scale error shows three times)
    outback  fwd 8 s, turn left 180 deg, fwd 8 s
    square   four times: fwd 6 s, turn left 90 deg
    still    nothing: the wall fit's repeatability and the IMU's drift standing
For the wall heading, courses that end facing the way they started (start 0.5 m from the wall):
    wallback turn 180 deg, fwd 5 s, turn 180 deg, fwd 5 s back to the wall
    sidelr   sidestep left 5 s, then right 5 s
    circlel  a walking circle left, vx 0.15 and vyaw 0.5 to 360 deg (radius about 0.3 m;
    circler  start 0.8 m from the wall)     and the same to the right

Walking segments with no yaw command hold the heading they started on, from the IMU: Dukki veers
right walking straight (0.17 rad/s on 05/12/2026, policy-testing.md section 14), which would take
a 1 m walk off the tape. The hold is a small PI turn command, like a driver steering; `--no-hold`
walks open loop to see the veer. Either way the odometry is judged on where the robot ended up.

`--relax` disables and relaxes the robot at the end; without it the robot is left standing on the
walk policy, ready for the next run. The robot enables and stands, then waits with zero commands while you put a tick on the floor at
the middle of each toe (the front edge of each sole), and press Enter. It walks the course, stands,
and waits again for the end ticks.

With only the two toe midpoints (start and end, `xs ys xe ye`, the robot started facing +x) the
report has no tape heading. The ground truth is otherwise the four ticks, measured in any flat floor frame (x and y in metres, e.g. along
a taped line and square to it). Enter them when asked, or later with `compare` and the saved file.
From each pair of ticks: the toe midpoint, and the heading square to the left-to-right toe line.
The model's toe point is 34 mm ahead of each foot site, on the sole's front edge (Dukki's sole runs
-20 to +34 mm along the site's x). The report gives the move from start to end in the start
frame (forward, left, turned) from the ticks, from the odometry's toe points, and the odometry's
trunk alone, and the error.

Stop padd first (or leave the pad alone): pad intents would take over from robot.move.
Ctrl-C disables at once. Every frame is saved to /root/odom_test_<course>_<time>.json.
"""
import json, math, os, select, socket, sys, threading, time

SOCK = "/run/robotd.sock"
TOF_SOCK = "/run/tofd/tof.sock"
TOF_LATENCY_NS = 60e6   # mapd's tof_latency_ms: a frame describes the head 60 ms before it arrives
WALL_MIN_HEIGHT = 0.04  # m above the floor: lower ToF hits are floor, not wall
HZ = 50.0
RAMP = 1.0          # s, ramp up and down for walking segments
TURN_RAMP = 0.5     # s, ramp down for closed turns, shorter so the overshoot is small
TOE = (0.034, 0.0, 0.0)   # toe front-edge middle, in the foot site frame
# Foot sites in their ankle bodies, from the kinematic model robotd uses (alpha robot_walk.xml).
SITES = {"ankle_left": ((0.0, -0.0237879, -0.0140852), (0.0, 0.0, 0.707107, 0.707107)),
         "ankle_right": ((0.0, 0.0237879, -0.0140852), (0.0, 0.0, 0.707107, -0.707107))}

COURSES = {
    "fwd": [("walk", 0.15, 0, 0, 10)],
    "back": [("walk", -0.15, 0, 0, 6)],
    "left": [("walk", 0, 0.2, 0, 5)],
    "right": [("walk", 0, -0.2, 0, 5)],
    "turnl": [("turn", 360, 1.0)],
    "turnr": [("turn", -360, 1.0)],
    "still": [],
    # Courses that end facing the way they started, for the wall heading (start at the wall).
    "wallback": [("turn", 180, 1.0), ("walk", 0.15, 0, 0, 5), ("turn", 180, 1.0), ("walk", 0.15, 0, 0, 5)],
    "sidelr": [("walk", 0, 0.2, 0, 5), ("walk", 0, -0.2, 0, 5)],
    "circlel": [("turn", 360, 0.5, 0.15)],
    "circler": [("turn", -360, 0.5, 0.15)],
    "turnl3": [("turn", 1080, 1.0)],
    "turnr3": [("turn", -1080, 1.0)],
    "outback": [("walk", 0.15, 0, 0, 8), ("turn", 180, 1.0), ("walk", 0.15, 0, 0, 8)],
    "square": [("walk", 0.15, 0, 0, 6), ("turn", 90, 1.0)] * 4,
}


# ---- geometry -------------------------------------------------------------------------------

def qmul(a, b):
    aw, ax, ay, az = a; bw, bx, by, bz = b
    return (aw*bw - ax*bx - ay*by - az*bz, aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx, aw*bz + ax*by - ay*bx + az*bw)


def qrot(q, v):
    w, x, y, z = q
    p = qmul(qmul(q, (0.0, *v)), (w, -x, -y, -z))
    return p[1:]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def toes_world(st, ankle_idx):
    """Each toe's world X/Y: the skeleton's ankle pose, the site in the ankle, then the trunk's
    odometry pose (position from odom, orientation from the IMU, whose yaw odom uses)."""
    out = []
    for name in ("ankle_left", "ankle_right"):
        a = st["skeleton"][ankle_idx[name]]
        spos, squat = SITES[name]
        site_q = qmul(tuple(a["quat"]), squat)
        site_p = [p + r for p, r in zip(a["pos"], qrot(tuple(a["quat"]), spos))]
        toe_trunk = [p + r for p, r in zip(site_p, qrot(site_q, TOE))]
        w = qrot(tuple(st["imu"]["quat"]), toe_trunk)
        out.append((st["odom"]["position"][0] + w[0], st["odom"]["position"][1] + w[1], toe_trunk))
    return out


def pose_from_toes(l, r):
    """Toe midpoint and heading (square to the left-to-right toe line, forward positive)."""
    mx, my = (l[0] + r[0]) / 2, (l[1] + r[1]) / 2
    dx, dy = r[0] - l[0], r[1] - l[1]
    return mx, my, math.atan2(dx, -dy)   # forward = (L->R) turned +90 deg


def move_in(start, end):
    """End pose in the start pose's frame: forward, left (m), turned (rad)."""
    sx, sy, sh = start; ex, ey, eh = end
    dx, dy = ex - sx, ey - sy
    c, s = math.cos(sh), math.sin(sh)
    return dx * c + dy * s, -dx * s + dy * c, wrap(eh - sh)


# ---- wall heading ---------------------------------------------------------------------------

def qmat(q):
    w, x, y, z = q
    return [[1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
            [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
            [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]]


def mv(m, v): return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]
def mm(a, b): return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def wall_points(samples, beams):
    """ToF hits above the floor, in the trunk's level frame: the trunk's roll and pitch taken out,
    its heading kept (x forward, y left, horizontal), so a wall ahead is a line whatever the IMU's yaw."""
    pts = []
    for smp in samples:
        r = qmat(smp["imu_quat"])
        yaw = math.atan2(r[1][0], r[0][0])
        c, s_ = math.cos(-yaw), math.sin(-yaw)
        level = mm([[c, -s_, 0], [s_, c, 0], [0, 0, 1]], r)
        rot = mm(level, qmat(smp["tof"]["quat"]))
        org = mv(level, smp["tof"]["pos"])
        for i, b in enumerate(beams):
            d = smp["distance_mm"][i]
            if smp["status"][i] not in (5, 9) or d <= 0: continue
            rng = d / 1000.0 / b[0]   # the sensor reports distance along its axis
            p = [o + q * rng for o, q in zip(org, mv(rot, b))]
            if smp["height"] + p[2] > WALL_MIN_HEIGHT and math.hypot(p[0], p[1]) < 1.5:
                pts.append((p[0], p[1]))
    return pts


def fit_wall(pts):
    """A line through the points, refitted on the ones within 2 cm. Returns the wall's normal
    direction in the level trunk frame (rad, pointing from the robot to the wall), the distance to
    it, the rms (m) and the points used, or None."""
    use = pts
    for _ in range(4):
        if len(use) < 20: return None
        mx = sum(p[0] for p in use) / len(use); my = sum(p[1] for p in use) / len(use)
        sxx = sum((p[0] - mx) ** 2 for p in use); syy = sum((p[1] - my) ** 2 for p in use)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in use)
        along = 0.5 * math.atan2(2 * sxy, sxx - syy)      # the line's direction
        nx, ny = math.cos(along + math.pi / 2), math.sin(along + math.pi / 2)
        if nx * mx + ny * my < 0: nx, ny = -nx, -ny
        dist = nx * mx + ny * my
        res = [nx * p[0] + ny * p[1] - dist for p in pts]
        use = [p for p, e in zip(pts, res) if abs(e) < 0.02]
    rms = math.sqrt(sum((nx * p[0] + ny * p[1] - dist) ** 2 for p in use) / len(use))
    return math.atan2(ny, nx), dist, rms, len(use)


def wall_report(rec, beams):
    a = fit_wall(wall_points(rec["start"].get("tof", []), beams))
    b = fit_wall(wall_points(rec["end"].get("tof", []), beams))
    if not a or not b:
        print("\nwall: not enough wall in view at the start or end"); return None
    imu = rec["turned_rad"]
    wall = wrap(a[0] - b[0])                 # the robot turned the other way from the wall's normal
    whole = round((imu - wall) / (2 * math.pi))
    wall += whole * 2 * math.pi
    print(f"\nwall: start {math.degrees(a[0]):+.1f} deg at {a[1]:.2f} m (rms {a[2]*1000:.0f} mm, {a[3]} pts), "
          f"end {math.degrees(b[0]):+.1f} deg at {b[1]:.2f} m (rms {b[2]*1000:.0f} mm, {b[3]} pts)")
    print(f"turned: wall {math.degrees(wall):+.1f} deg, IMU {math.degrees(imu):+.1f} deg, "
          f"IMU error {math.degrees(imu - wall):+.1f} deg"
          + (f" ({100 * (imu - wall) / wall:+.1f}% of the turn)" if abs(wall) > math.radians(90) else ""))
    # How far the trunk moved toward the wall: from the wall, the change in its distance; from the
    # odometry, its move along the wall's normal as the start saw it.
    n = rec["start"]["yaw"] + a[0]
    dx = rec["end"]["trunk"][0] - rec["start"]["trunk"][0]
    dy = rec["end"]["trunk"][1] - rec["start"]["trunk"][1]
    odo = dx * math.cos(n) + dy * math.sin(n)
    print(f"toward the wall: wall {1000 * (a[1] - b[1]):+.0f} mm, odometry {1000 * odo:+.0f} mm, "
          f"error {1000 * (odo - (a[1] - b[1])):+.0f} mm")
    return {"start": a, "end": b, "wall_rad": wall, "imu_rad": imu, "toward_wall_m": a[1] - b[1],
            "toward_wall_odom_m": odo}


# ---- report ---------------------------------------------------------------------------------

def report(rec, ticks):
    s, e = rec["start"], rec["end"]
    odo_toe = move_in(pose_from_toes(*s["toes"]), pose_from_toes(*e["toes"]))
    trunk = move_in((*s["trunk"], s["yaw"]), (*e["trunk"], e["yaw"]))
    turned = rec["turned_rad"]
    rows = [("odometry, toes", odo_toe), ("odometry, trunk", trunk)]
    if ticks and len(ticks) == 4:
        # Toe midpoints only, the robot started facing +x: no heading from the tape.
        xs, ys, xe, ye = ticks
        rows.insert(0, ("tape (truth)", (xe - xs, ye - ys, float("nan"))))
    elif ticks:
        xl, yl, xr, yr, xle, yle, xre, yre = ticks
        truth = move_in(pose_from_toes((xl, yl), (xr, yr)), pose_from_toes((xle, yle), (xre, yre)))
        # Whole turns are invisible to the ticks: take the turn count from the IMU's unwrapped heading.
        whole = round((turned - truth[2]) / (2 * math.pi))
        truth = (truth[0], truth[1], truth[2] + whole * 2 * math.pi)
        rows.insert(0, ("tape (truth)", truth))
        sep_s, sep_e = math.dist((xl, yl), (xr, yr)), math.dist((xle, yle), (xre, yre))
        print(f"toe separation, tape: start {sep_s*1000:.0f} mm, end {sep_e*1000:.0f} mm; "
              f"model {math.dist(*s['toes'])*1000:.0f} / {math.dist(*e['toes'])*1000:.0f} mm")
    print(f"\n{'':<18}{'forward m':>10}{'left m':>9}{'turned deg':>12}{'distance m':>12}")
    for i, (name, (f, l, h)) in enumerate(rows):
        if name != "tape (truth)" and not math.isnan(h):
            h = h + round((turned - h) / (2 * math.pi)) * 2 * math.pi
            rows[i] = (name, (f, l, h))
        print(f"{name:<18}{f:+10.3f}{l:+9.3f}{math.degrees(h):+12.1f}{math.hypot(f, l):12.3f}")
    print(f"{'IMU heading':<18}{'':>19}{math.degrees(turned):+12.1f}")
    if rec.get("beams"): rec["wall"] = wall_report(rec, rec["beams"])
    if ticks:
        t, o = rows[0][1], rows[1][1]
        err = math.hypot(o[0] - t[0], o[1] - t[1])
        print(f"\nodometry error: {err*1000:.0f} mm ({100*err/max(math.hypot(t[0], t[1]), 1e-6):.0f}% "
              f"of {math.hypot(t[0], t[1]):.2f} m); forward {1000*(o[0]-t[0]):+.0f} mm, "
              f"left {1000*(o[1]-t[1]):+.0f} mm" + ("" if math.isnan(t[2]) else
              f", heading {math.degrees(o[2]-t[2]):+.1f} deg"))
        if math.hypot(t[0], t[1]) > 0.2:
            print(f"distance scale (odometry / tape): {math.hypot(o[0], o[1]) / math.hypot(t[0], t[1]):.3f}")


def compare(path, nums):
    rec = json.load(open(path))
    ticks = [float(v) for v in nums]
    rec["ticks"] = ticks
    json.dump(rec, open(path, "w"))
    print(f"{rec['course']}: {path}")
    report(rec, ticks)


# ---- robot ----------------------------------------------------------------------------------

def call(method, params=None):
    s = socket.socket(socket.AF_UNIX); s.connect(SOCK); s.settimeout(3)
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}) + "\n").encode())
    buf = b""
    while b"\n" not in buf: buf += s.recv(1 << 20)
    s.close(); return json.loads(buf.split(b"\n")[0])


class Robot:
    def __init__(self):
        model = call("robot.model")["result"]
        names = [l["name"] for l in model["skeleton"]]
        self.ankle = {n: names.index(n) for n in SITES}
        self.sub = socket.socket(socket.AF_UNIX); self.sub.connect(SOCK); self.sub.settimeout(0.002)
        self.sub.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.subscribe", "params": {}}) + "\n").encode())
        self.tell = socket.socket(socket.AF_UNIX); self.tell.connect(SOCK)
        self.buf, self.frames, self.t0 = b"", [], time.monotonic()
        self.cmd = (0.0, 0.0, 0.0)
        self.heading, self._yaw = 0.0, None   # odometry yaw, unwrapped, since the script started
        self.beams = model["tof_beams"]
        self.tof = []
        threading.Thread(target=self._tof_loop, daemon=True).start()

    def _tof_loop(self):
        try:
            s = socket.socket(socket.AF_UNIX); s.connect(TOF_SOCK)
            s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"tof.stream","params":{}}\n')
            for line in s.makefile():
                m = json.loads(line)
                if m.get("method") == "tof.frame":
                    f = m["params"]
                    self.tof.append((f["t_ns"], f["distance_mm"], f["status"]))
                    del self.tof[:-400]
        except OSError as e:
            print("no ToF:", e, flush=True)

    def pump(self):
        try: self.buf += self.sub.recv(1 << 20)
        except (socket.timeout, BlockingIOError): return
        *lines, self.buf = self.buf.split(b"\n")
        for l in lines:
            if not l.strip(): continue
            d = json.loads(l)
            if d.get("method") == "robot.state":
                self.frames.append((time.monotonic() - self.t0, self.cmd, d["params"]))
                yaw = d["params"]["odom"]["yaw"]
                if self._yaw is not None: self.heading += wrap(yaw - self._yaw)
                self._yaw = yaw

    def last(self):
        return self.frames[-1][2] if self.frames else None

    def run(self, seconds, cmd_at=None, until=None):
        """Send robot.move at 50 Hz for `seconds` (or until `until()` is true), pumping state."""
        start = time.monotonic(); nxt = start
        while True:
            t = time.monotonic() - start
            if t >= seconds or (until and until()): return t
            self.cmd = cmd_at(t) if cmd_at else (0.0, 0.0, 0.0)
            self.tell.sendall((json.dumps({"jsonrpc": "2.0", "method": "robot.move", "params":
                               dict(zip(("vx", "vy", "vyaw"), self.cmd))}) + "\n").encode())
            nxt += 1 / HZ
            while time.monotonic() < nxt: self.pump()

    def wait_enter(self, prompt):
        print(prompt, flush=True)
        self.run(1e9, until=lambda: bool(select.select([sys.stdin], [], [], 0)[0]))
        sys.stdin.readline()

    def snapshot(self, seconds=2.0):
        """Average pose over the next two seconds of standing, and the ToF frames in them, each with
        the head pose of the robot.state 60 ms before it (for the wall heading)."""
        n0 = len(self.frames); self.run(seconds)
        fs = [p for _, _, p in self.frames[n0:]] or [self.last()]
        toes = [toes_world(p, self.ankle) for p in fs]
        avg = lambda xs: sum(xs) / len(xs)
        yaw0 = fs[0]["odom"]["yaw"]
        return {"trunk": [avg([p["odom"]["position"][i] for p in fs]) for i in (0, 1)],
                "yaw": yaw0 + avg([wrap(p["odom"]["yaw"] - yaw0) for p in fs]),
                "toes": [[avg([t[k][i] for t in toes]) for i in (0, 1)] for k in (0, 1)],
                "toes_in_trunk": [toes[-1][k][2] for k in (0, 1)],
                "frame": len(self.frames) - 1,
                "tof": self._tof_samples(fs)}

    def _tof_samples(self, fs):
        if not fs or not self.tof: return []
        ts = [p["t_ns"] for p in fs]
        out = []
        for t, dist, status in list(self.tof):
            if not ts[0] + TOF_LATENCY_NS <= t <= ts[-1] + TOF_LATENCY_NS: continue
            p = min(fs, key=lambda q: abs(q["t_ns"] - (t - TOF_LATENCY_NS)))
            out.append({"t_ns": t, "distance_mm": dist, "status": status, "tof": p["frames"]["tof"],
                        "imu_quat": p["imu"]["quat"], "height": p["odom"]["position"][2]})
        return out


def unwrapped_heading(frames, a, b):
    turned, prev = 0.0, frames[a][2]["odom"]["yaw"]
    for _, _, p in frames[a + 1:b + 1]:
        turned += wrap(p["odom"]["yaw"] - prev); prev = p["odom"]["yaw"]
    return turned


HOLD_KP, HOLD_KI, HOLD_MAX = 1.5, 0.5, 0.6   # rad/s per rad, per rad·s, and the cap, rad/s


def drive(robot, course, hold=True):
    for seg in course:
        if seg[0] == "walk":
            _, vx, vy, vyaw, secs = seg
            def k(t):
                if t < RAMP: return t / RAMP
                if t < RAMP + secs: return 1.0
                return max(0.0, (2 * RAMP + secs - t) / RAMP)
            holding = hold and vyaw == 0
            goal, acc, last = robot.heading, [0.0], [0.0]
            def cmd(t):
                turn = vyaw * k(t)
                if holding and k(t) > 0:
                    err = wrap(goal - robot.heading)
                    acc[0] = max(-HOLD_MAX, min(HOLD_MAX, acc[0] + HOLD_KI * err * (t - last[0])))
                    turn = max(-HOLD_MAX, min(HOLD_MAX, HOLD_KP * err + acc[0]))
                last[0] = t
                return (vx * k(t), vy * k(t), turn)
            print(f"  walk vx {vx} vy {vy} vyaw {vyaw} for {secs} s"
                  f"{', holding the heading' if holding else ''}", flush=True)
            robot.run(2 * RAMP + secs, cmd)
            if holding:
                print(f"    heading off by {math.degrees(wrap(robot.heading - goal)):+.1f} deg at the end",
                      flush=True)
        else:
            _, deg, rate, *rest = seg
            vx = rest[0] if rest else 0.0          # an arc: walking forward while it turns
            sign = 1.0 if deg > 0 else -1.0
            goal = math.radians(abs(deg)) - rate * TURN_RAMP / 2   # leave room for the ramp down
            start = robot.heading
            done = lambda: abs(robot.heading - start) >= goal
            print(f"  turn {deg} deg at {rate} rad/s" + (f", walking at {vx} m/s" if vx else ""), flush=True)
            def kt(t): return min(1.0, t / RAMP)
            robot.run(60.0, lambda t: (vx * kt(t), 0.0, sign * rate * kt(t)), until=done)
            robot.run(TURN_RAMP, lambda t: (vx * max(0.0, 1 - t / TURN_RAMP), 0.0,
                                            sign * rate * max(0.0, 1 - t / TURN_RAMP)))
        robot.run(1.5)   # settle between segments


def main():
    if len(sys.argv) > 2 and sys.argv[1] == "wall":
        for path in sys.argv[2:]:
            rec = json.load(open(path)); print(f"\n{rec['course']}: {path}")
            wall_report(rec, rec["beams"])
        return
    if len(sys.argv) > 1 and sys.argv[1] == "compare":
        if len(sys.argv) not in (7, 11):
            sys.exit("compare FILE xLs yLs xRs yRs xLe yLe xRe yRe, or FILE xs ys xe ye (toe midpoints)")
        return compare(sys.argv[2], sys.argv[3:])
    hold = "--no-hold" not in sys.argv
    relax = "--relax" in sys.argv
    sys.argv = [a for a in sys.argv if a not in ("--no-hold", "--relax")]
    name = sys.argv[1] if len(sys.argv) > 1 else "fwd"
    if name == "custom":
        vx, vy, vyaw, secs = (float(v) for v in sys.argv[2:6])
        course = [("walk", vx, vy, vyaw, secs)]
    elif name in COURSES:
        course = COURSES[name]
    else:
        sys.exit(f"course is one of {', '.join(COURSES)} or custom")

    robot = Robot()
    robot.run(0.5)
    print("enable:", call("robot.enable", {"on": True}).get("result"), flush=True)
    rec = {"course": name, "segments": course, "hold": hold, "beams": robot.beams}
    try:
        robot.run(4.5)   # robotd's 2.5 s ramp to home, then settle
        robot.wait_enter("Standing. Tick the floor at the middle of each toe, then press Enter.")
        rec["start"] = robot.snapshot()
        print("toes in the trunk frame (model, m): " + "  ".join(
            "(" + ", ".join(f"{v:+.3f}" for v in t) + ")" for t in rec["start"]["toes_in_trunk"]))
        drive(robot, course, hold)
        robot.run(2.0)
        robot.wait_enter("Done. Tick the end toes, then press Enter"
                         + (" (it will then relax: hold it)." if relax else "."))
        rec["end"] = robot.snapshot()
    finally:
        robot.cmd = (0.0, 0.0, 0.0)
        if relax or "end" not in rec:
            print("disable:", call("robot.enable", {"on": False}).get("result"), flush=True)
            robot.run(1.0)
            print("relax:", call("robot.relax").get("result"), flush=True)
        else:
            print("still standing on the walk policy (robotctl robot, or --relax, to let it go)", flush=True)
        path = f"/root/odom_test_{name}_{time.strftime('%Y%m%d-%H%M%S')}.json"
        keep = ("t_ns", "odom", "imu", "joints", "safety", "move", "frames")
        rec["frames"] = [(t, c, {k: p.get(k) for k in keep}) for t, c, p in robot.frames]
        if "end" in rec:
            rec["turned_rad"] = unwrapped_heading(robot.frames, rec["start"]["frame"], rec["end"]["frame"])
        json.dump(rec, open(path, "w"))
        print("saved", path, flush=True)
    if "end" not in rec: return
    fallen = sum(1 for _, _, p in robot.frames[rec["start"]["frame"]:rec["end"]["frame"] + 1]
                 if p.get("safety", {}).get("fallen"))
    if fallen: print(f"WARNING: {fallen} frames report fallen")
    report(rec, None)
    print("\nMeasure the four ticks in one floor frame (metres): start left, start right, end left, "
          "end right, each as x y. Blank line to do it later with `compare`.")
    try:
        line = input("xLs yLs xRs yRs xLe yLe xRe yRe: ").split()
    except EOFError:
        line = []
    if len(line) in (4, 8):
        compare(path, line)
    else:
        print(f"later: python3 {sys.argv[0]} compare {path} xLs yLs xRs yRs xLe yLe xRe yRe")


if __name__ == "__main__":
    main()
