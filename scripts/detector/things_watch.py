#!/usr/bin/env python3
"""Runs ON the robot. Prints what the things detector sees, one line a look.

It subscribes to mediad's media.detect, the subscription a behaviour on the robot would use, so it
shows the labels, scores and boxes exactly as such a client gets them. Standard library only.

    python3 things_watch.py                 # until Ctrl-C
    python3 things_watch.py --seconds 60 --jsonl looks.jsonl

A subscription runs its own looks beside the console overlay's ([things_detector] enabled), so
while this runs the model is run twice as often as the overlay alone. See docs/vision-setup.md.
"""

import argparse
import json
import socket
import sys
import time


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--socket", default="/run/mediad/media.sock")
    parser.add_argument("--detector", default="things")
    parser.add_argument("--hz", type=float, default=2.0, help="looks a second, seeing or not")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long; 0 is never")
    parser.add_argument("--jsonl", help="also write every look to this file, one JSON object a line")
    parser.add_argument("--quiet", action="store_true", help="print the summary only")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.connect(args.socket)
    request = {
        "jsonrpc": "2.0",
        "id": 1,
        "method": "media.detect",
        "params": {"detectors": [args.detector], "search_hz": args.hz, "track_hz": args.hz},
    }
    sock.sendall((json.dumps(request) + "\n").encode())

    out = open(args.jsonl, "w") if args.jsonl else None
    started = time.time()
    looks = 0
    took = []
    counts = {}
    try:
        for line in sock.makefile("r"):
            message = json.loads(line)
            if "error" in message:
                print(f"mediad refused: {message['error']}", file=sys.stderr)
                return 1
            if message.get("method") != "media.detected":
                continue
            look = message["params"]
            now = time.time()
            looks += 1
            took.append(look.get("took_ms", 0.0))
            for missing in look.get("missing", []):
                if looks == 1:
                    print(f"not running: {missing}", file=sys.stderr)
            seen = look.get("objects", [])
            for thing in seen:
                counts[thing["label"]] = counts.get(thing["label"], 0) + 1
            if out:
                out.write(json.dumps({"t": now, **look}) + "\n")
            if not args.quiet:
                things = ", ".join(
                    "{} {:.2f} [{:.0f},{:.0f} {:.0f}x{:.0f}]{}".format(
                        t["label"],
                        t["score"],
                        t["box_px"][0],
                        t["box_px"][1],
                        t["box_px"][2] - t["box_px"][0],
                        t["box_px"][3] - t["box_px"][1],
                        " cut off below" if t.get("clipped") else "",
                    )
                    for t in seen
                )
                print(f"{now - started:7.1f} s  {look.get('took_ms', 0.0):5.1f} ms  {things or '-'}", flush=True)
            if args.seconds and now - started >= args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()

    if looks:
        took.sort()
        by_label = ", ".join(f"{n} {label}" for label, n in sorted(counts.items(), key=lambda c: -c[1]))
        print(
            f"{looks} looks in {time.time() - started:.0f} s; look time median {took[len(took) // 2]:.1f} ms, "
            f"longest {took[-1]:.1f} ms; seen: {by_label or 'nothing'}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
