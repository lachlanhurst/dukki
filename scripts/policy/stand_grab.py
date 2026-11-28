"""Stand on the walk policy (zero command), let it settle, record robot.state, then disable. Runs on the robot.

    python3 stand_grab.py OUT [settle_s=6] [record_s=5]

Refuses to start if the robot is down. robot.move zero is refreshed at 50 Hz (the deadman). After the
recording, robot.enable off: robotd holds the home pose, standing. Stops early (and disables) if robotd
reports the robot fallen, or on Ctrl-C.
"""
import json, signal, socket, sys, time

OUT = sys.argv[1]
SETTLE = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
REC = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
SOCK = "/run/robotd.sock"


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
st = {"buf": b"", "last": None}
frames = []


def pump(keep, t0):
    try:
        st["buf"] += sub.recv(262144)
    except (socket.timeout, BlockingIOError):
        return
    *ls, st["buf"] = st["buf"].split(b"\n")
    for l in ls:
        if l.strip():
            d = json.loads(l)
            if d.get("method") == "robot.state":
                st["last"] = d["params"]
                if keep:
                    frames.append([round(time.monotonic() - t0, 3), d["params"]])


def move():
    tell.sendall((json.dumps({"jsonrpc": "2.0", "method": "robot.move", "params": {"vx": 0.0, "vy": 0.0, "vyaw": 0.0}}) + "\n").encode())


stop = [False]
signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
end = time.monotonic() + 1.0
while time.monotonic() < end:
    pump(False, 0)
p = st["last"]
if p is None:
    sys.exit("no robot.state from robotd")
g = p["safety"]["gravity"]
if p["safety"].get("fallen") or g[2] > -0.85:
    sys.exit(f"the robot is down (fallen {p['safety'].get('fallen')}, gravity {g}): stand it up first")
t0 = time.monotonic()
print("enable:", call("robot.enable", {"on": True}).get("result"), flush=True)
why = "done"
try:
    nxt = t0
    while time.monotonic() - t0 < SETTLE + REC:
        if stop[0]:
            why = "stopped by hand"; break
        if st["last"] is not None and st["last"]["safety"].get("fallen") and time.monotonic() - t0 > 3.0:
            why = "fallen"; break
        move()
        nxt += 0.02
        while time.monotonic() < nxt:
            pump(time.monotonic() - t0 >= SETTLE, t0)
finally:
    move()
    print("disable:", call("robot.enable", {"on": False}).get("result"), flush=True)
    json.dump({"state": frames, "ended": why}, open(OUT, "w"))
    print(f"{why}; wrote {OUT}: {len(frames)} frames", flush=True)
