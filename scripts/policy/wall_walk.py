"""Wall walk: check the odometry's forward distance against the depth sensor, with no tape.

Stand the robot facing a wall about 2 m away, with clear floor between. This levels the head so the
depth sensor looks straight at the wall, reads the distance standing, walks at the wall holding the
heading, stops short of it, and reads the distance again. The wall got nearer by what the robot
really walked; the odometry says what it thinks it walked.

    scp scripts/policy/wall_walk.py root@microduck.local:/root/
    ssh root@microduck.local python3 /root/wall_walk.py [VX] [--stop-m 0.65] [--max-s 12]
    ssh root@microduck.local python3 /root/wall_walk.py --measure     (level the head and read the wall, no walking)

VX is the robot.move forward command (default 0.35). The robot must already be standing on its walk
policy; leave the pad alone. Run map_record.py beside it for the full recording: the figure printed
here is from the middle zones only, and the walking part wants the finer analysis offline. Every
frame is also saved to /root/wall_walk_<vx>_<time>.json. Ctrl-C stops the walk (the robot stands).
"""
import json, math, socket, sys, threading, time

SOCK = "/run/robotd.sock"
TOF_SOCK = "/run/tofd/tof.sock"
HZ = 50.0
RAMP = 1.0                                   # s, up and down
HOLD_KP, HOLD_KI, HOLD_MAX = 1.5, 0.5, 0.6   # heading hold, as odom_test.py
CENTRE = (27, 28, 35, 36)                    # the four middle zones, within 3 deg of the boresight


def qmat(q):
    w, x, y, z = q
    return [[1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
            [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
            [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def median(v):
    v = sorted(v)
    return v[len(v) // 2] if len(v) % 2 else (v[len(v) // 2 - 1] + v[len(v) // 2]) / 2


def call(method, params=None):
    s = socket.socket(socket.AF_UNIX); s.connect(SOCK); s.settimeout(3)
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}) + "\n").encode())
    buf = b""
    while b"\n" not in buf: buf += s.recv(1 << 20)
    s.close(); return json.loads(buf.split(b"\n")[0])


class Robot:
    def __init__(self):
        self.sub = socket.socket(socket.AF_UNIX); self.sub.connect(SOCK); self.sub.settimeout(0.002)
        self.sub.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
        self.tell = socket.socket(socket.AF_UNIX); self.tell.connect(SOCK)
        self.buf, self.frames, self.tof = b"", [], []
        self.cmd, self.head = (0.0, 0.0, 0.0), None
        self.heading, self._yaw = 0.0, None
        threading.Thread(target=self._tof_loop, daemon=True).start()

    def _tof_loop(self):
        s = socket.socket(socket.AF_UNIX); s.connect(TOF_SOCK)
        s.sendall(b'{"jsonrpc":"2.0","id":1,"method":"tof.stream","params":{}}\n')
        for line in s.makefile():
            m = json.loads(line)
            if m.get("method") == "tof.frame":
                f = m["params"]
                self.tof.append((f["t_ns"], f["distance_mm"], f["status"]))

    def pump(self):
        try: self.buf += self.sub.recv(1 << 20)
        except (socket.timeout, BlockingIOError): return
        *lines, self.buf = self.buf.split(b"\n")
        for l in lines:
            if not l.strip(): continue
            d = json.loads(l)
            if d.get("method") == "robot.state":
                p = d["params"]
                self.frames.append((self.cmd, p))
                yaw = p["odom"]["yaw"]
                if self._yaw is not None: self.heading += wrap(yaw - self._yaw)
                self._yaw = yaw

    def send(self, method, params):
        self.tell.sendall((json.dumps({"jsonrpc": "2.0", "method": method, "params": params}) + "\n").encode())

    def run(self, seconds, cmd_at=None, until=None):
        """robot.move and the held head at 50 Hz for `seconds`, or until `until()` is true."""
        start = time.monotonic(); nxt = start
        while True:
            t = time.monotonic() - start
            if t >= seconds or (until and until()): return t
            self.cmd = cmd_at(t) if cmd_at else (0.0, 0.0, 0.0)
            self.send("robot.move", dict(zip(("vx", "vy", "vyaw"), self.cmd)))
            if self.head: self.send("robot.head", self.head)   # resent, or the idle look-around takes the head
            nxt += 1 / HZ
            while time.monotonic() < nxt: self.pump()

    def last(self):
        return self.frames[-1][1]

    def boresight_deg(self, n=25):
        """The depth sensor's boresight above level, from the joints and the trunk IMU."""
        out = []
        for _, p in self.frames[-n:]:
            r, s = qmat(p["imu"]["quat"]), qmat(p["frames"]["tof"]["quat"])
            fwd = [sum(r[i][k] * s[k][0] for k in range(3)) for i in range(3)]
            out.append(math.degrees(math.asin(max(-1.0, min(1.0, fwd[2])))))
        return sum(out) / len(out)

    def wall(self, frames, beams):
        """From the zones within 3.5 deg of level over the last frames: the wall's distance square to it
        from the sensor (m), its angle off square (deg, positive = the left side further), and the spread
        of the returns about the line (mm). A line fitted to the returns seen from above."""
        pts = [(d / 1000.0, d / 1000.0 * b[1] / b[0]) for _, dist, status in self.tof[-frames:]
               for i, b in enumerate(beams) for d in [dist[i]]
               if abs(b[2]) < 0.06 and status[i] in (5, 9) and d > 0]
        if len(pts) < 8: return None
        mx = sum(p[0] for p in pts) / len(pts); my = sum(p[1] for p in pts) / len(pts)
        k = sum((p[0] - mx) * (p[1] - my) for p in pts) / sum((p[1] - my) ** 2 for p in pts)
        ang = math.atan(k)
        res = [(p[0] - mx - k * (p[1] - my)) * math.cos(ang) for p in pts]
        return ((mx - k * my) * math.cos(ang), math.degrees(ang),
                1000 * math.sqrt(sum(r * r for r in res) / len(res)))

    def centre_m(self, frames=1):
        """The wall's distance along the boresight from the middle zones of the last frames, or None."""
        v = [d / 1000.0 for _, dist, status in self.tof[-frames:] for i in CENTRE
             for d in [dist[i]] if status[i] in (5, 9) and d > 0]
        return median(v) if len(v) >= 2 * frames else None


def main():
    args = sys.argv[1:]
    def opt(name, default):
        if name in args:
            i = args.index(name); v = float(args[i + 1]); del args[i:i + 2]; return v
        return default
    stop_m, max_s = opt("--stop-m", 0.65), opt("--max-s", 12.0)
    measure = "--measure" in args
    if measure: args.remove("--measure")
    vx = float(args[0]) if args else 0.35

    robot = Robot()
    robot.run(0.5)
    st = robot.last()
    if st["policy"] != "walk" or st["safety"]["fallen"] or st["safety"]["limp"]:
        sys.exit(f"the robot is not standing on its walk policy (policy {st['policy']}, safety {st['safety']})")

    # Level the head: aim at a point 2 m ahead, and move the point until the boresight is level.
    z = 0.10
    for _ in range(6):
        look = call("robot.look", {"x": 2.0, "y": 0.0, "z": z, "neck_pitch": 0.0})["result"]
        robot.head = {k: look["head"][k] for k in ("neck_pitch", "head_pitch", "head_yaw", "head_roll")}
        robot.run(1.5)
        up = robot.boresight_deg()
        print(f"look z {z:+.3f} m: boresight {up:+.1f} deg above level"
              + (" (clamped)" if look.get("clamped") else ""), flush=True)
        if abs(up) < 0.7: break
        z -= 2.0 * math.tan(math.radians(up))
    print("head held at", {k: round(v, 3) for k, v in robot.head.items()}, flush=True)

    if measure:
        beams = call("robot.model")["result"]["tof_beams"]
        robot.run(2.0)
        t0 = len(robot.tof)
        robot.run(3.0)
        n = len(robot.tof) - t0
        w = robot.wall(n, beams)
        print(f"middle zones: wall {robot.centre_m(n):.3f} m along the boresight ({n} frames)")
        if w: print(f"square to the wall: {w[0]:.3f} m from the sensor; the wall is {w[1]:+.1f} deg off square "
                    f"to the head; returns within {w[2]:.0f} mm of the line")
        return

    rec = {"vx": vx, "stop_m": stop_m, "head": robot.head, "boresight_deg": up}
    try:
        robot.run(3.0)
        n0, t0 = len(robot.frames), len(robot.tof)
        robot.run(2.0)
        start = robot.centre_m(len(robot.tof) - t0)
        if start is None: sys.exit("the middle zones see no wall")
        sp = robot.last()["odom"]["position"]
        print(f"start: wall {start:.3f} m along the boresight", flush=True)
        rec["start"] = {"wall_m": start, "frame": len(robot.frames) - 1, "tof": len(robot.tof) - 1}

        goal, acc, last, stopped = robot.heading, [0.0], [0.0], [None]
        def near():
            if robot.last()["safety"]["fallen"]: return True
            d = robot.centre_m()
            return d is not None and d < stop_m
        def cmd(t):
            err = wrap(goal - robot.heading)
            acc[0] = max(-HOLD_MAX, min(HOLD_MAX, acc[0] + HOLD_KI * err * (t - last[0])))
            last[0] = t
            return (vx * min(1.0, t / RAMP), 0.0, max(-HOLD_MAX, min(HOLD_MAX, HOLD_KP * err + acc[0])))
        print(f"walking at vx {vx} until the wall is {stop_m} m away (at most {max_s} s)", flush=True)
        took = robot.run(max_s, cmd, until=near)
        robot.run(RAMP, lambda t: (vx * max(0.0, 1 - t / RAMP), 0.0, 0.0))
        print(f"walked {took:.1f} s; heading off by {math.degrees(wrap(robot.heading - goal)):+.1f} deg", flush=True)
        robot.run(2.5)
        t1 = len(robot.tof)
        robot.run(2.0)
        end = robot.centre_m(len(robot.tof) - t1)
        ep = robot.last()["odom"]["position"]
        rec["end"] = {"wall_m": end, "frame": len(robot.frames) - 1, "tof": len(robot.tof) - 1}
        fallen = sum(1 for _, p in robot.frames[n0:] if p["safety"]["fallen"])
        if fallen: print(f"WARNING: {fallen} frames report fallen", flush=True)
        if end is not None:
            # Along the heading it started on; the wall is square to that if the robot was put square.
            yaw0 = robot.frames[n0][1]["odom"]["yaw"]
            odo = (ep[0] - sp[0]) * math.cos(yaw0) + (ep[1] - sp[1]) * math.sin(yaw0)
            real = start - end
            print(f"end: wall {end:.3f} m. The wall came {real:.3f} m nearer; odometry says {odo:.3f} m forward "
                  f"({math.hypot(ep[0] - sp[0], ep[1] - sp[1]):.3f} m in all)")
            print(f"odometry / depth sensor: {odo / real:.3f} (odometry reads {100 * (odo / real - 1):+.1f} %)", flush=True)
            rec["moved"] = {"wall_m": real, "odom_m": odo}
    finally:
        robot.cmd = (0.0, 0.0, 0.0)
        robot.send("robot.move", {"vx": 0.0, "vy": 0.0, "vyaw": 0.0})
        path = f"/root/wall_walk_{vx:g}_{time.strftime('%Y%m%d-%H%M%S')}.json"
        keep = ("t_ns", "odom", "imu", "joints", "safety", "move", "frames", "head")
        rec["frames"] = [(c, {k: p.get(k) for k in keep}) for c, p in robot.frames]
        rec["tof_frames"] = robot.tof
        json.dump(rec, open(path, "w"))
        print("saved", path, flush=True)


if __name__ == "__main__":
    main()
