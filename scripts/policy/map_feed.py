"""Play a recorded mapping session (map_record.py's state.jsonl and tof.jsonl) back as robotd's and
tofd's sockets, so mapd itself can be run on the Mac against it, with the live viewer on top:

    python3 scripts/policy/map_feed.py SESSION_DIR --dir /tmp/feed [--speed 4]
    mapd --config map.toml --socket /tmp/feed/map.sock --robot-socket /tmp/feed/robotd.sock \
         --tof-socket /tmp/feed/tof.sock --map /tmp/feed/map.json [--set ...]
    python3 scripts/policy/map_view.py --socket /tmp/feed/map.sock

map.toml needs `[map]` with `enabled = true`. The feed answers `robot.subscribe` (honouring its
`hz`) and `tof.stream`, starts the recording's clock when the first subscriber of each arrives, and
sends every message at its recorded arrival time divided by --speed. Stamps inside the messages are
the recording's own, so the map is the same at any speed.
"""
import argparse, json, os, socket, threading, time

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("session")
ap.add_argument("--dir", required=True, help="where robotd.sock and tof.sock are made")
ap.add_argument("--speed", type=float, default=1.0)
ap.add_argument("--loop", action="store_true", help="hold the sockets open at the end instead of closing")
args = ap.parse_args()
os.makedirs(args.dir, exist_ok=True)

start = {"t": None}
gate = threading.Lock()


def clock0():
    with gate:
        if start["t"] is None: start["t"] = time.monotonic()
        return start["t"]


def serve(name, file, subscribe, notification):
    path = os.path.join(args.dir, name)
    if os.path.exists(path): os.unlink(path)
    srv = socket.socket(socket.AF_UNIX); srv.bind(path); srv.listen(4)
    first = json.loads(open(file).readline())["arrival_ns"]

    def client(c):
        try:
            req = json.loads(c.makefile("r").readline())
            if req.get("method") != subscribe: return
            hz = (req.get("params") or {}).get("hz")
            c.sendall((json.dumps({"jsonrpc": "2.0", "id": req.get("id"), "result": {}}) + "\n").encode())
            t0 = clock0(); every = max(1, round(50 / hz)) if hz else 1
            for n, line in enumerate(open(file)):
                if n % every: continue
                m = json.loads(line)
                due = t0 + (m["arrival_ns"] - first) * 1e-9 / args.speed
                wait = due - time.monotonic()
                if wait > 0: time.sleep(wait)
                c.sendall((json.dumps({"jsonrpc": "2.0", "method": notification, "params": m["params"]}) + "\n").encode())
            print(f"{name}: end of the recording", flush=True)
            while args.loop: time.sleep(1)
        except (OSError, ValueError):
            pass
        finally:
            c.close()

    while True:
        c, _ = srv.accept()
        threading.Thread(target=client, args=(c,), daemon=True).start()


for a in (("robotd.sock", os.path.join(args.session, "state.jsonl"), "robot.subscribe", "robot.state"),
          ("tof.sock", os.path.join(args.session, "tof.jsonl"), "tof.stream", "tof.frame")):
    threading.Thread(target=serve, args=a, daemon=True).start()
print(f"feeding {args.session} at {args.speed}x on {args.dir}/robotd.sock and tof.sock", flush=True)
try:
    while True: time.sleep(1)
except KeyboardInterrupt:
    pass
