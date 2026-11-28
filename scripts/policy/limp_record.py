"""Torque off (robot.relax: the robot goes limp, hold or lay it down first) and record robot.state for RUN seconds
while joints are moved by hand, printing the hip rolls' range every 15 s. Runs on the robot.

    python3 limp_record.py [seconds=90] [out=/var/tmp/limp_record.json]
"""
import json, socket, sys, time
RUN = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0
OUT = sys.argv[2] if len(sys.argv) > 2 else "/var/tmp/limp_record.json"
def call(method, params=None):
    s = socket.socket(socket.AF_UNIX); s.connect("/run/robotd.sock"); s.settimeout(3)
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}) + "\n").encode())
    buf = b""
    while b"\n" not in buf: buf += s.recv(65536)
    s.close(); return json.loads(buf.split(b"\n")[0])
print("relax:", call("robot.relax").get("result"), flush=True)
sub = socket.socket(socket.AF_UNIX); sub.connect("/run/robotd.sock"); sub.settimeout(0.5)
sub.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.subscribe", "params": {}}) + "\n").encode())
buf = b""; frames = []; t0 = time.monotonic(); note = 15.0
while time.monotonic() - t0 < RUN:
    try: buf += sub.recv(262144)
    except socket.timeout: continue
    *ls, buf = buf.split(b"\n")
    for l in ls:
        if l.strip():
            d = json.loads(l)
            if d.get("method") == "robot.state":
                p = d["params"]; frames.append([round(time.monotonic() - t0, 3), {k: p[k] for k in ("joints", "safety", "policy", "currents_ma")}])
    if time.monotonic() - t0 > note:
        import math
        j = [f[1]["joints"] for f in frames]
        print(f"{note:.0f} s: left hip roll {math.degrees(min(x[1] for x in j)):+.1f} to {math.degrees(max(x[1] for x in j)):+.1f}, "
              f"right {math.degrees(min(x[11] for x in j)):+.1f} to {math.degrees(max(x[11] for x in j)):+.1f}", flush=True)
        note += 15.0
json.dump({"state": frames}, open(OUT, "w"))
print(f"wrote {OUT}: {len(frames)} frames", flush=True)
