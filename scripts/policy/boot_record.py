"""Record robotd's state for the first minutes after every boot, to catch what the robot does the
first time the policy takes it after a power-on. Runs on the robot, from dukki-boot-record.service.

    python3 boot_record.py [seconds=900] [dir=/var/tmp/bootrec] [keep=8]

One gzipped JSON line per robot.state frame, {"t": CLOCK_MONOTONIC seconds (the journal's
short-monotonic clock), "s": robot.state params}, without the skeleton and frames blocks (two thirds
of each frame, and derived from the joints anyway). The file is named after the boot id's first eight
characters, because the clock is wrong until NTP has synced. Flushed every second, so a power cut
keeps all but the last second. A robotd restart is followed: the recorder reconnects. The oldest
recordings beyond `keep` are deleted at start.

Read on the Mac with boot_summary.py (or sitstand_summary.py after gunzip).
"""
import gzip, json, os, socket, sys, time

RUN = float(sys.argv[1]) if len(sys.argv) > 1 else 900.0
DIR = sys.argv[2] if len(sys.argv) > 2 else "/var/tmp/bootrec"
KEEP = int(sys.argv[3]) if len(sys.argv) > 3 else 8
SOCK = "/run/robotd.sock"
DROP = ("skeleton", "frames")

os.makedirs(DIR, exist_ok=True)
old = sorted((os.path.join(DIR, f) for f in os.listdir(DIR) if f.endswith(".jsonl.gz")), key=os.path.getmtime)
for path in old[: max(0, len(old) - (KEEP - 1))]:
    os.remove(path)

boot = open("/proc/sys/kernel/random/boot_id").read().strip()[:8]
out = gzip.open(os.path.join(DIR, f"{boot}.jsonl.gz"), "at", compresslevel=1)
end = time.monotonic() + RUN
last_flush = time.monotonic()


def connect():
    while time.monotonic() < end:
        try:
            s = socket.socket(socket.AF_UNIX)
            s.connect(SOCK)
            s.settimeout(1.0)
            s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.subscribe", "params": {}}) + "\n").encode())
            return s
        except OSError:
            time.sleep(0.5)
    return None


s = connect()
buf = b""
while s is not None and time.monotonic() < end:
    try:
        chunk = s.recv(262144)
    except socket.timeout:
        continue
    except OSError:
        chunk = b""
    if not chunk:  # robotd went away: wait for the next one
        s.close()
        buf = b""
        s = connect()
        continue
    buf += chunk
    *lines, buf = buf.split(b"\n")
    now = time.monotonic()
    for line in lines:
        if not line.strip():
            continue
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if d.get("method") != "robot.state":
            continue
        p = d["params"]
        for k in DROP:
            p.pop(k, None)
        out.write(json.dumps({"t": now, "s": p}, separators=(",", ":")) + "\n")
    if now - last_flush >= 1.0:
        out.flush()
        last_flush = now
out.close()
