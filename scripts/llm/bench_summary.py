#!/usr/bin/env python3
"""The tables of a bench_matrix.sh run: the model, the detector beside it, the voice, the board.

    python3 scripts/llm/bench_summary.py DIR [DIR ...]

DIR is the folder bench_matrix.sh wrote on the robot, copied here. Standard library only.
See docs/llm-setup.md.
"""

import json
import statistics
import sys
from pathlib import Path


def lines(path):
    if not path.exists():
        return []
    out = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if line.startswith("{"):
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return out


def med(values):
    values = [v for v in values if v is not None]
    return statistics.median(values) if values else float("nan")


def pct(values, q):
    values = sorted(v for v in values if v is not None)
    if not values:
        return float("nan")
    return values[min(len(values) - 1, int(q * len(values)))]


def looks(path):
    """Look times and the gaps between looks, milliseconds."""
    rows = lines(path)
    took = [r.get("took_ms", 0.0) for r in rows]
    gaps = [(b["t"] - a["t"]) * 1000 for a, b in zip(rows, rows[1:])]
    return rows, took, gaps


def looks_during(rows, spans):
    """The looks that fell inside any of `spans` (start, end in epoch seconds)."""
    return [r for r in rows if any(a <= r["t"] <= b for a, b in spans)]


def report(folder):
    print(f"== {folder}")
    notes = folder / "notes.txt"
    if notes.exists():
        loops = [l for l in notes.read_text().splitlines() if "ticks" in l]
        if loops:
            print("control loop, first and last reading:")
            print("   ", loops[0].split("loop", 1)[-1].strip())
            print("   ", loops[-1].split("loop", 1)[-1].strip())

    print("\nthe model (each reply the likeliest, cpus 4,5):")
    print(f"  {'':22} {'first token':>12} {'tokens/s':>9} {'reply done':>11} {'worst':>7} {'cores':>6} {'peak MB':>8}")
    for name in ("llm-alone", "llm-detector"):
        runs = [r for r in lines(folder / f"{name}.jsonl") if "summary" not in r]
        if not runs:
            continue
        print(
            f"  {name:22} {med([r['first_token_s'] for r in runs]):>10.2f} s {med([r['tokens_per_s'] for r in runs]):>9.1f}"
            f" {med([r['total_s'] for r in runs]):>9.2f} s {max(r['total_s'] for r in runs):>5.2f} s"
            f" {med([r['cores_busy'] for r in runs]):>6.2f} {max(r['peak_mb'] for r in runs):>8.0f}"
        )

    _, took_alone, gaps_alone = looks(folder / "looks-alone.jsonl")
    _, took_with, gaps_with = looks(folder / "looks.jsonl")
    if took_alone or took_with:
        print("\nthe detector's looks (asked for at 4 a second):")
        print(f"  {'':22} {'looks':>6} {'look median':>12} {'p95':>8} {'longest':>8} {'longest gap':>12}")
        for name, took, gaps in (("alone", took_alone, gaps_alone), ("beside model + voice", took_with, gaps_with)):
            if took:
                print(
                    f"  {name:22} {len(took):>6} {med(took):>9.1f} ms {pct(took, 0.95):>5.1f} ms {max(took):>5.1f} ms"
                    f" {max(gaps) if gaps else float('nan'):>9.0f} ms"
                )

    talks = sorted(folder.glob("talk-*.jsonl"))
    if talks:
        print("\nthe voice beside the model (seconds from asking):")
        print(
            f"  {'':16} {'llm':>5} {'voice':>8} {'reply done':>11} {'first sound':>12} {'worst':>6} {'stalled':>8}"
            f" {'last word':>10} {'voice x real time':>18}"
        )
        for path in talks:
            rows = lines(path)
            summary = next((r for r in rows if r.get("summary") == "talk"), {})
            runs = [r for r in rows if "summary" not in r and "first_sound_s" in r]
            if not runs:
                continue
            speeds = []
            for r in runs:
                for p in r["pieces"]:
                    made = p["ready_s"] - p["began_s"]
                    if made > 0:
                        speeds.append(p["audio_s"] / made)
            print(
                f"  {path.stem[5:]:16} {summary.get('llm_cpus', ''):>5} {summary.get('tts_cpus', '') + ' x' + str(summary.get('tts_threads', '')):>8}"
                f" {med([r['total_s'] for r in runs]):>9.2f} s {med([r['first_sound_s'] for r in runs]):>10.2f} s"
                f" {max(r['first_sound_s'] for r in runs):>4.2f} s {sum(1 for r in runs if r['stall_s'] > 0.05):>3} of {len(runs):<2}"
                f" {med([r['speech_end_s'] for r in runs]):>8.2f} s {med(speeds):>18.2f}"
            )

    load = lines(folder / "load.jsonl")
    if load:
        ticks = load[-1].get("ticks", 0) - load[0].get("ticks", 0)
        missed = load[-1].get("missed", 0) - load[0].get("missed", 0)
        drops = load[-1].get("bus_drops", 0) - load[0].get("bus_drops", 0)
        overruns = load[-1].get("serial_overruns", 0) - load[0].get("serial_overruns", 0)
        seconds = load[-1]["t"] - load[0]["t"]
        temps = [r["soc_c"] for r in load if "soc_c" in r]
        memory = [r["mem_available_mb"] for r in load if "mem_available_mb" in r]
        busy = [sum(r["core_pct"]) / len(r["core_pct"]) for r in load if r.get("core_pct")]
        robotd = [r["daemon_pct"].get("robotd", 0.0) for r in load if "daemon_pct" in r]
        print(f"\nthe board over the {seconds / 60:.1f} minutes:")
        print(f"  control loop: {ticks} ticks, {missed} missed; bus reads dropped {drops} ({drops / max(seconds, 1) * 60:.1f} a minute), serial overruns {overruns}")
        print(f"  processor {min(temps):.0f} to {max(temps):.0f} °C, throttle level highest {max(r.get('throttle', 0) for r in load)}")
        print(f"  board busy: mean {statistics.mean(busy):.0f} %, highest sample {max(busy):.0f} %; robotd {statistics.mean(robotd):.1f} % of a core")
        print(f"  memory available: lowest {min(memory)} MB")
        motors = [r["motors_max_c"] for r in load if "motors_max_c" in r]
        if motors:
            print(f"  hottest motor: {min(motors):.0f} to {max(motors):.0f} °C")
    print()


def main():
    folders = [Path(a) for a in sys.argv[1:]]
    if not folders:
        print(__doc__)
        return 1
    for folder in folders:
        report(folder)
    return 0


if __name__ == "__main__":
    sys.exit(main())
