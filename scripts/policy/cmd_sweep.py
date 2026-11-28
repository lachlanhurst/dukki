"""Command sweep: how the walk policy answers small and large commands, for a navigation planner. Runs on the robot.

    scp scripts/policy/cmd_sweep.py root@microduck.local:/var/tmp/
    ssh root@microduck.local python3 /var/tmp/cmd_sweep.py turn [fwd side arc] [--hold 5] [--gap 3] [--out /var/tmp/cmd_sweep.json]

Each set is a list of segments: the command as a step (robotd's own command smoothing, [control] cmd_alpha,
shapes it as it would a pad's), held --hold seconds, then zero for --gap seconds so the stop is recorded too.
A set can be cut down to some of its segments, set:first-last (0-based, inclusive), e.g. arc:0-3. "all" is
every set. Space needed: turn none; side under half a metre either way; fwd about 1.5 m ahead and 1 m back
from the start (it alternates forward and back); arc several metres of curves, so run it in parts.

robot.move is refreshed at 50 Hz the whole time (the deadman is 500 ms). If robotd reports the robot fallen,
the sweep stops: zero command, disable (robotd holds the home pose, standing). Ctrl-C does the same. It does
not relax the servos at the end (a relaxed robot falls over) unless --relax is given. A robot that is
already down (fallen, or gravity not along the trunk's -z) is refused before enabling. The robot.state stream is written to
--out (and as JSON lines to <out>.part as it goes, so a power cut keeps what was recorded), with the segment
schedule, for cmd_sweep_summary.py on the Mac.
"""
import argparse, json, signal, socket, sys, time

# (vx m/s, vy m/s, vyaw rad/s). Signs alternate so the robot ends near where it started. The same list
# drives the simulator's sweep (microduck_rl scripts/dukki_cmd_sweep.py imports it).
SETS = {
    "turn": [(0.0, 0.0, w) for v in (0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1.0) for w in (v, -v)],
    "fwd": [(v, 0.0, 0.0) for v in (0.05, -0.05, 0.1, -0.1, 0.15, -0.15, 0.2, -0.2, 0.3)],
    "side": [(0.0, s, 0.0) for v in (0.05, 0.1, 0.15, 0.2) for s in (v, -v)],
    "arc": [(vx, 0.0, w) for vx in (0.15, 0.3) for v in (0.2, 0.4) for w in (v, -v)],
}
HOME_S, STAND_S = 2.5, 4.0  # robotd's ramp to home after enable, then standing before the first segment
SOCK = "/run/robotd.sock"


def pick(names):
    """[(set name, index, command)] for 'turn', 'arc:0-3', 'all'."""
    out = []
    for name in names:
        if name == "all":
            out += [(s, i, c) for s in SETS for i, c in enumerate(SETS[s])]
            continue
        base, _, span = name.partition(":")
        if base not in SETS:
            sys.exit(f"unknown set {base!r}; sets: {', '.join(SETS)}, all")
        lo, hi = 0, len(SETS[base]) - 1
        if span:
            a, _, b = span.partition("-")
            lo, hi = int(a), int(b or a)
        out += [(base, i, SETS[base][i]) for i in range(lo, hi + 1)]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sets", nargs="+", help=f"{', '.join(SETS)}, all; set:first-last for part of one")
    ap.add_argument("--hold", type=float, default=5.0, help="seconds at each command")
    ap.add_argument("--gap", type=float, default=3.0, help="seconds at zero after each command")
    ap.add_argument("--out", default="/var/tmp/cmd_sweep.json")
    ap.add_argument("--relax", action="store_true", help="relax the servos at the end (hold the robot)")
    args = ap.parse_args()
    plan = pick(args.sets)
    segs, t = [], HOME_S + STAND_S
    for name, i, c in plan:
        segs.append({"set": name, "index": i, "cmd": list(c), "start": round(t, 3), "stop": round(t + args.hold, 3)})
        t += args.hold + args.gap
    total = t
    print(f"{len(segs)} segments, {total:.0f} s: " + ", ".join(f"{s['set']}{s['index']} {s['cmd']}" for s in segs), flush=True)

    def call(method, params=None):
        s = socket.socket(socket.AF_UNIX); s.connect(SOCK); s.settimeout(3)
        s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}) + "\n").encode())
        buf = b""
        while b"\n" not in buf:
            buf += s.recv(65536)
        s.close()
        return json.loads(buf.split(b"\n")[0])

    sub = socket.socket(socket.AF_UNIX); sub.connect(SOCK); sub.settimeout(0.005)
    sub.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.subscribe", "params": {}}) + "\n").encode())
    tell = socket.socket(socket.AF_UNIX); tell.connect(SOCK)
    frames, state = [], {"buf": b"", "fallen": False}
    part = open(args.out + ".part", "w")
    part.write(json.dumps({"segments": segs, "hold": args.hold, "gap": args.gap}) + "\n")
    t0 = [None]

    def pump():
        try:
            state["buf"] += sub.recv(262144)
        except (socket.timeout, BlockingIOError):
            return
        *lines, state["buf"] = state["buf"].split(b"\n")
        for line in lines:
            if not line.strip():
                continue
            d = json.loads(line)
            if d.get("method") != "robot.state" or t0[0] is None:
                continue
            p = d["params"]
            now = round(time.monotonic() - t0[0], 4)
            frames.append([now, p])
            part.write(json.dumps([now, p]) + "\n")
            if p.get("safety", {}).get("fallen"):
                state["fallen"] = True

    def move(c):
        tell.sendall((json.dumps({"jsonrpc": "2.0", "method": "robot.move",
                                  "params": {"vx": c[0], "vy": c[1], "vyaw": c[2]}}) + "\n").encode())

    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    end = time.monotonic() + 1.0
    t0[0] = time.monotonic()
    while time.monotonic() < end:
        pump()
    if not frames:
        sys.exit("no robot.state from robotd")
    g = frames[-1][1]["safety"]["gravity"]
    if frames[-1][1]["safety"].get("fallen") or g[2] > -0.9:
        sys.exit(f"the robot is down (fallen {frames[-1][1]['safety'].get('fallen')}, gravity {g}): stand it up first")
    frames.clear()
    t0[0] = time.monotonic()
    print("enable:", call("robot.enable", {"on": True}).get("result"), flush=True)
    why = "done"
    current = -1
    try:
        nxt = t0[0]
        last_flush = 0.0
        while True:
            el = time.monotonic() - t0[0]
            if el >= total:
                break
            if stop[0]:
                why = "stopped by hand"; break
            if state["fallen"] and el > HOME_S:
                why = f"fallen at {el:.1f} s"; break
            c = (0.0, 0.0, 0.0)
            for k, s in enumerate(segs):
                if s["start"] <= el < s["stop"]:
                    c = s["cmd"]
                    if k != current:
                        current = k
                        print(f"{el:6.1f} s  {s['set']}{s['index']}: vx {c[0]:+.2f} vy {c[1]:+.2f} vyaw {c[2]:+.2f}", flush=True)
            move(c)
            if el - last_flush > 10.0:
                part.flush(); last_flush = el
            nxt += 0.02
            while time.monotonic() < nxt:
                pump()
    finally:
        move((0.0, 0.0, 0.0))
        print("disable:", call("robot.enable", {"on": False}).get("result"), flush=True)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            pump()
        if args.relax:
            print("relax:", call("robot.relax").get("result"), flush=True)
        part.flush()
        json.dump({"segments": segs, "hold": args.hold, "gap": args.gap, "ended": why, "state": frames}, open(args.out, "w"))
        print(f"{why}; wrote {args.out}: {len(frames)} frames", flush=True)


if __name__ == "__main__":
    main()
