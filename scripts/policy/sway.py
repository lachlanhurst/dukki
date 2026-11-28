"""Standing sway from robot.state recordings (stand_grab.py): per 2 s window, the gyro's pitch and roll rate
RMS and how much of the pitch-rate power sits at 2 to 3 Hz (the fore-aft wobble seen 27/11/2026 with the CAD
IMU mount at 2.3 to 2.7 Hz). A window "wobbles" when the 2-3 Hz band holds over half the power and its
amplitude is over 0.05 rad/s.

    python3 sway.py a.json [b.json ...]
"""
import json
import sys

import numpy as np

for path in sys.argv[1:]:
    st = json.load(open(path))["state"]
    t = np.array([s[0] for s in st])
    gy = np.array([s[1]["imu"]["gyro"] for s in st])
    grav = np.array([s[1]["safety"]["gravity"] for s in st])
    dt = float(np.median(np.diff(t)))
    n = int(round(2.0 / dt))
    wob, rows = 0, []
    for i in range(0, len(t) - n + 1, n):
        w = gy[i:i + n, 1] - gy[i:i + n, 1].mean()
        f = np.fft.rfftfreq(n, dt)
        p = np.abs(np.fft.rfft(w * np.hanning(n))) ** 2
        band = (f >= 2.0) & (f <= 3.0)
        share = p[band].sum() / max(p[1:].sum(), 1e-12)
        amp = np.sqrt(2) * w.std()
        peak = f[1:][np.argmax(p[1:])]
        is_wob = share > 0.5 and amp > 0.05
        wob += is_wob
        rows.append((share, amp, peak, is_wob))
    g = grav / np.linalg.norm(grav, axis=1, keepdims=True)
    pitch = np.degrees(np.arctan2(g[:, 0], -g[:, 2]))
    r = np.array(rows)
    print(f"{path.split('/')[-1]}: {len(t) * dt:.0f} s; pitch rate RMS {np.degrees(gy[:, 1].std()):.1f} deg/s, roll rate RMS "
          f"{np.degrees(gy[:, 0].std()):.1f} deg/s; IMU pitch {pitch.mean():+.2f} deg (sd {pitch.std():.2f}); "
          f"wobbling windows {wob}/{len(rows)}; 2-3 Hz share median {np.median(r[:, 0]):.2f}, peak freq median {np.median(r[:, 2]):.1f} Hz")
    print("   per 2 s: " + " ".join(f"{'W' if w else '.'}{a * 57.3:.0f}" for _, a, _, w in rows) + "   (W = wobbling; number = pitch-rate amplitude, deg/s)")
