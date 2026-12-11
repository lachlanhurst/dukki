#!/usr/bin/env python3
"""Runs ON the robot. Logs what the board is spending while the daemons run together.

Every few seconds it writes one JSON line: each daemon's share of a core, how busy each of the eight
cores is, the processor's temperature and clock speeds, memory left, the NPU's load, and from robotd
the control loop's missed ticks and the servo bus's dropped reads. At the end, or with --summary on
a finished log, it prints the figures that answer "can the board carry all of this at once".
Standard library only; it reads /proc and /sys and asks robotd two questions a sample.

    python3 load_log.py --seconds 600 --out load.jsonl      # e.g. beside an autonomy run
    python3 load_log.py --summary load.jsonl

See docs/vision-setup.md.
"""

import argparse
import json
import os
import socket
import subprocess
import sys
import time

DAEMONS = ["robotd", "mediad", "mapd", "autod", "sayd", "tofd", "expressd", "padd", "microduck-rkaiq"]
TICK = os.sysconf("SC_CLK_TCK")


def read(path, default=""):
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return default


def main_pid(unit):
    out = subprocess.run(["systemctl", "show", "-p", "MainPID", "--value", unit], capture_output=True, text=True)
    pid = out.stdout.strip()
    return int(pid) if pid.isdigit() and pid != "0" else None


def process_seconds(pid):
    """User and system CPU seconds a process has used, every thread together."""
    stat = read(f"/proc/{pid}/stat")
    if not stat:
        return None
    fields = stat.rsplit(")", 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / TICK


def core_ticks():
    """Per core: (busy, total) ticks since boot."""
    cores = []
    for line in read("/proc/stat").splitlines():
        if line.startswith("cpu") and line[3].isdigit():
            n = [int(x) for x in line.split()[1:9]]
            idle = n[3] + n[4]
            cores.append((sum(n) - idle, sum(n)))
    return cores


def ask(path, method):
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(1.0)
        s.connect(path)
        s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method}) + "\n").encode())
        answer = json.loads(s.makefile("r").readline())
        s.close()
        return answer.get("result")
    except (OSError, ValueError):
        return None


def serial_overruns(port="7"):
    for line in read("/proc/tty/driver/serial").splitlines():
        if line.startswith(port + ":") and "oe:" in line:
            return int(line.split("oe:")[1].split()[0])
    return 0


def sample(before):
    now = time.time()
    row = {"t": now}
    cpu = {}
    for name in DAEMONS:
        pid = main_pid(name)
        cpu[name] = process_seconds(pid) if pid else None
    cores = core_ticks()
    if before:
        dt = now - before["t"]
        row["daemon_pct"] = {
            name: round(100 * (cpu[name] - before["cpu"][name]) / dt, 1)
            for name in DAEMONS
            if cpu[name] is not None and before["cpu"].get(name) is not None and cpu[name] >= before["cpu"][name]
        }
        row["core_pct"] = [
            round(100 * (b - b0) / max(1, t - t0)) for (b, t), (b0, t0) in zip(cores, before["cores"])
        ]
    row["soc_c"] = int(read("/sys/class/thermal/thermal_zone0/temp", "0")) / 1000
    row["khz"] = [
        int(read(f"/sys/devices/system/cpu/cpufreq/policy{p}/scaling_cur_freq", "0")) for p in (0, 4)
    ]
    for line in read("/proc/meminfo").splitlines():
        if line.startswith("MemAvailable"):
            row["mem_available_mb"] = int(line.split()[1]) // 1024
    row["npu"] = read("/sys/kernel/debug/rknpu/load").strip()
    health = ask("/run/robotd.sock", "robot.health") or {}
    loop = health.get("control_loop", {})
    row["ticks"], row["missed"] = loop.get("ticks"), loop.get("missed")
    row["throttle"] = health.get("cpu_throttle", {}).get("level")
    row["motors_max_c"] = health.get("motors", {}).get("max_c")
    row["battery_v"] = health.get("battery", {}).get("volts")
    book = ask("/run/robotd.sock", "robot.vetbook") or {}
    row["bus_drops"] = book.get("life", {}).get("bus_drops")
    row["serial_overruns"] = serial_overruns()
    return row, {"t": now, "cpu": cpu, "cores": cores}


def summary(rows):
    rows = [r for r in rows if "daemon_pct" in r]
    if not rows:
        print("no samples")
        return
    minutes = (rows[-1]["t"] - rows[0]["t"]) / 60
    print(f"{len(rows)} samples over {minutes:.1f} min")
    print("share of one core, mean and highest sample:")
    total_mean = 0.0
    for name in DAEMONS:
        values = [r["daemon_pct"][name] for r in rows if name in r["daemon_pct"]]
        if values:
            mean = sum(values) / len(values)
            total_mean += mean
            print(f"  {name:16} {mean:5.1f} %   {max(values):5.1f} %")
    print(f"  {'all of them':16} {total_mean:5.1f} %   (the board has eight cores: 800 %)")
    cores = list(zip(*[r["core_pct"] for r in rows]))
    print("each core busy, mean / highest: " + "  ".join(f"{sum(c) / len(c):.0f}/{max(c)}" for c in cores))
    whole = [sum(r["core_pct"]) / len(r["core_pct"]) for r in rows]
    print(f"whole board busy: mean {sum(whole) / len(whole):.0f} %, highest sample {max(whole):.0f} %")
    temps = [r["soc_c"] for r in rows]
    print(f"processor temperature: {min(temps):.0f} to {max(temps):.0f} °C; throttle level highest {max((r.get('throttle') or 0) for r in rows)}")
    print(f"memory available: lowest {min(r['mem_available_mb'] for r in rows)} MB")
    first, last = rows[0], rows[-1]
    if first.get("ticks") is not None and last.get("ticks") is not None and last["ticks"] >= first["ticks"]:
        print(
            f"control loop: {last['ticks'] - first['ticks']} ticks, {last['missed'] - first['missed']} missed; "
            f"bus reads dropped {last['bus_drops'] - first['bus_drops']}, serial overruns {last['serial_overruns'] - first['serial_overruns']}"
        )
    else:
        print("control loop: robotd restarted during the log, counts not comparable")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long; 0 is until Ctrl-C")
    parser.add_argument("--every", type=float, default=5.0, help="seconds between samples")
    parser.add_argument("--out", help="write the samples here, one JSON object a line")
    parser.add_argument("--summary", metavar="LOG", help="print the summary of a finished log and stop")
    args = parser.parse_args()

    if args.summary:
        with open(args.summary) as f:
            summary([json.loads(line) for line in f if line.strip()])
        return 0

    out = open(args.out, "w") if args.out else None
    rows, before = [], None
    started = time.time()
    try:
        while True:
            row, before = sample(before)
            rows.append(row)
            if out:
                out.write(json.dumps(row) + "\n")
                out.flush()
            if args.seconds and time.time() - started >= args.seconds:
                break
            time.sleep(args.every)
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()
    summary(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
