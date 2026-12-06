"""Record a mapping session for maploc's replay: robotd's state stream and tofd's frames, in the
recorder format `maploc/examples/replay.rs` reads. Runs on the robot, passively (it drives nothing):
someone drives from the pad while it runs, Ctrl-C ends it.

    scp scripts/policy/map_record.py root@microduck.local:/root/
    ssh root@microduck.local python3 /root/map_record.py /root/mapsession-NAME

Writes <dir>/state.jsonl and <dir>/tof.jsonl, one `{"arrival_ns", "params"}` per line, flushed
every second so a power cut keeps what was recorded. The skeleton is dropped from each state (the
replay does not read it, and it is most of the bytes). Replay on the Mac with

    cargo run -p maploc --release --example replay -- <dir> --out map.ppm --export run.json
"""
import json, os, socket, sys, threading, time

out = sys.argv[1] if len(sys.argv) > 1 else time.strftime("/root/mapsession-%Y%m%d-%H%M%S")
os.makedirs(out, exist_ok=True)
lock = threading.Lock()
counts = {"state": 0, "tof": 0}
files = []


def stream(path, method, notification, name, strip=()):
    f = open(os.path.join(out, f"{name}.jsonl"), "a"); files.append(f)
    s = socket.socket(socket.AF_UNIX); s.connect(path)
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": {}}) + "\n").encode())
    last = time.monotonic()
    for line in s.makefile():
        m = json.loads(line)
        if m.get("method") != notification: continue
        p = m["params"]
        for k in strip: p.pop(k, None)
        with lock: f.write(json.dumps({"arrival_ns": time.monotonic_ns(), "params": p}) + "\n")
        counts[name] += 1
        if time.monotonic() - last > 1.0:
            with lock: f.flush()
            last = time.monotonic()


for args in (("/run/robotd.sock", "robot.subscribe", "robot.state", "state", ("skeleton",)),
             ("/run/tofd/tof.sock", "tof.stream", "tof.frame", "tof")):
    threading.Thread(target=stream, args=args, daemon=True).start()

print("recording to", out, "- Ctrl-C to stop", flush=True)
t0 = time.monotonic()
try:
    while True:
        time.sleep(10)
        print(f"{time.monotonic() - t0:6.0f} s: {counts['state']} states, {counts['tof']} ToF frames", flush=True)
except KeyboardInterrupt:
    pass
with lock:
    for f in files: f.flush()
print(f"stopped: {counts['state']} states, {counts['tof']} ToF frames in {out}", flush=True)
