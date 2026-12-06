# Mapping study: why the map refuses its matches, and what fixes it

Work of 05 and 06/12/2026. Sections 1 to 11 were done offline on 05/12 from one recorded pad
session, the mapper's simulator and the physics simulation; sections 12 to 15 are the walk policy
trained not to hop, that policy and the changed mapper on the robot on 06/12, and what the robot
showed. The code is in `../microduck` (branch `dukki`) and microduck_rl (`dukki-j288`); the data is
in `~/not_work/microduck/data/mapping-20261205/` and `mapping-20261206/`.

## 1. Summary

- The map (`mapd`, upstream's `maploc`) refuses most of its matches on Dukki for two reasons that
  add up: the scans are thin, and the odometry reads short at pad speeds.
- **Thin scans.** Standing, the ToF looks 14 to 18° down and the idle glances turn the head a
  median 39°, so a stop sees about 84° instead of the 120° the design assumes. Half the stops of
  the recorded session failed on scan quality whatever the limit on corrections.
- **Odometry reads short.** Against walls seen from both ends of a walk, odometry is 10 to 17 %
  short at pad speeds (4 % at 0.15 m/s against a tape), and the robot ends about 9 % of the distance
  to the right of where odometry puts it. A hop over about 0.8 m is then past the mapper's fixed
  10 cm limit, and that limit never recovers.
- **Why it reads short.** Dukki hops from foot to foot: at each step neither sole is a fixed point
  for a tick or two, and the contact odometry loses the distance covered then. The physics
  simulation shows the same loss with a perfect IMU and no slip (12 to 19 % for the walk policy on
  the robot), so it is the gait, not the floor.
- **Fixes, all switchable and off by default:**
  1. `[odometry] bridge_ticks = 4` in robotd: carry the trunk across each foot change at the pace
     of the stance before it. On the recording the error against walls goes from −8 % to +1 % and
     the sideways error goes with it.
  2. `motion.enabled` in the mapper: a stop's scan also takes the ToF frames from the robot's
     arrival and leaving (the turns on the spot above all). Scans double in size.
  3. `project.max_range_m = 3.0`: the sensor returns walls to 3 m; the mapper drops them at 2 m.
  4. `track_correction_per_m = 0.15`: the limit on a believed correction grows with the distance
     walked since the last one.
- On the recording, accepted stops go from 2 of 31 to 12 to 15 of about 30 and the walls come out
  straight (`replays/map-before-after.png` in the data folder). In simulation over a half-hour
  session the error coming back to a place goes from 18 cm median (42 cm worst tenth) to 6 cm
  (13 cm).
- Raising the head does not help much, in simulation or in the recording. A wider look does, and
  using the frames taken while moving is worth as much as a deliberate head sweep.

**Since then (sections 12 to 15):**

- The hop can be trained out of the walk. nohopF 18493, run D fine-tuned with a cost on the time
  with no sole down, reads within 2 % in simulation with run D's push recovery, and on the robot
  the loss at each foot change is gone. With it the bridge (fix 1) is not wanted. It is in the walk
  slot on trial from 06/12/2026.
- The changed mapper (fixes 2 to 4, with the settings of section 9) is installed on the robot
  from 06/12/2026. In its first session it found itself in a map saved by the old mapper and added
  a room to it in the right place.
- What refuses stops now is mostly one rule: a match needs half of all its scan on mapped walls,
  and a wide scan at the edge of the map cannot have that (section 15).
- Still no ground truth: no taped walk with nohopF, no overhead camera.

Two earlier readings of mine were wrong and are corrected here: that odometry was not part of the
problem (it reads short at speed; my check compared return visits, where a scale error cancels),
and that feet slipping on the floor explained it (the simulation shows it without slip).

## 2. Data and tools

`~/not_work/microduck/data/mapping-20261205/`:

- `mapsession-hardfloor-20261205-114322/`: the pad session, hard floor, 426 s (`map_record.py`).
  31 stops; 105 s of driving, about 27 m and 11.5 turns; median commanded speed 0.22 m/s, up to
  0.5 m/s and 1 rad/s.
- `odom_test_*.json`: the scripted runs of the same morning. `session-bridged/`, `session-25hz/`:
  the session with bridged odometry, and at mapd's 25 Hz.
- `analysis/`: the scripts below and their outputs. `replays/`: exports and maps.
- `blackbox-odom_sim/`: the physics simulation's outputs.

| Tool | Where | What it answers |
|---|---|---|
| `replay` | `../microduck/maploc/examples` | The mapper over a recording, any setting with `--set` |
| `dukki_bench` | same | Mapper variants against a simulated Dukki with ground truth |
| `motion_check` | same | Whether moving frames line up with each stop's standing frames |
| `odom_replay` | `../microduck/odometry/examples` | The odometry re-run over a recording with other rules |
| `odom_sim.py` | `scripts/policy/sim/`, run on blackbox | Odometry against the physics simulation's truth |
| `analysis/hopcheck.py` | data folder | Odometry between stops against walls both stops see |
| `analysis/bridge.py`, `odomrules.py` | data folder | Odometry variants against those walls |
| `analysis/hopres.py`, `ev.py` | data folder | A replay export's matches, sorted and per hop |
| `analysis/manhattan.py`, `walls.py` | data folder | Heading and position from wall directions |
| `analysis/sensor.py`, `floorpitch.py`, `wallpitch.py`, `headup.py`, `head.py` | data folder | The ToF and the head as recorded |
| `analysis/look.py` | data folder | A picture of the ToF returns of chosen time windows |

## 3. The recording re-read

**Refused matches are not a measure of odometry.** Of 31 matched stops (default mapper):

| Outcome | Stops |
|---|---|
| Accepted | 2 |
| Scan did not fit well enough, whatever the limit | 15, of which 7 overlapped nothing in the map |
| Refused only by the 10 cm / 3° limit | 14, of which 9 pinned x, y and heading |

A stop that overlaps nothing reports the corner of the search window (0.57 m, 12°), which is where
the "10 to 54 cm, 4 to 12°" of 04/12 came from. A refused stop is still drawn at its odometry
pose, and the limit is measured from the last accepted match, so one long hop leaves every later
stop outside it.

**Heading is good.** The direction of straight walls at 20 stops, modulo 90°, scatters 2.2° with a
−0.4° trend over the session. The IMU heading is better than the matcher judging it.

**Standing is quiet**: 2 mm of odometry creep and 0.6° of yaw in 214 s of standing.

**The trunk IMU flickers at some headings.** The chip sends three quaternion components as half
floats and the fourth is rebuilt as √(1 − x² − y² − z²) (`duck-control/src/imu.rs:160`). Where that
is near zero it snaps between 0 and about 0.01: 0.9 to 1.5° of roll and yaw with no gyro motion.
It was the "+0.6° drift" and the 1 mm/s creep of the `still` run, and it hit one stop of 24 in the
pad session. Not fixed.

## 4. The head and the ToF

- **Where it points.** Sensor elevation = neck − head pitch − trunk pitch. The home pose (20°, 20°)
  cancels; the walk policy holds the neck at about 9°, so the axis sits 14° down by the joints.
- **The pitch the joints do not show** is between 0 and 3°: +1.6° from wall thickness (19 stops,
  weak), −1° from the hard floor, +3.7 to 5.1° on carpet on 04/12. The floor's own reflection and
  the soles sinking into carpet move the floor figures, so mapd's built-in 3° stays.
- **What the sensor returns** (standing): 56 % of zones floor, 25 % in the obstacle band, 18 %
  nothing valid. Valid returns reach 3 m (81 to 86 % valid between 2 and 3 m; 10 % of all valid
  returns are beyond the mapper's 2 m cut). Noise is 0.5 to 1 % of range with a heavy tail at depth
  edges.
- **Head up** (frames grouped by elevation, standing): with the axis at −5 to −10° instead of −15
  to −20°, 21 zones a frame land in the obstacle band instead of 14, but only 10 to 25 % more
  distinct map cells, because the extra rows stack on the same walls. In simulation a level head
  changes nothing measurable.
- **The sweep.** Head yaw stays within ±26° (5th to 95th percentile); the first glance comes
  3.5 s after stopping.
- **Frames while moving.** 1,561 frames in 105 s. Their obstacle points land a median 1.5 cm from
  what nearby stops saw (60 ms latency fits best) and mark as many obstacle cells as 271 s of
  standing, half of them new. Per stop (`motion_check`), the moving frames within 20 cm double the
  obstacle cells (63 to 131) and widen the scan from 60° to 110°; where they overlap the standing
  scan firmly they sit a median 3.5 cm and 1° from it.
- **Pitch wobble while moving** that the joints and trunk IMU do not explain is about 1.2° a frame
  (floor fit), which is 2 cm of height at a metre: inside the mapper's floor margin. The head IMU
  could remove it; nothing here needs it yet.

## 5. Odometry at pad speeds

**Against walls** (`hopcheck.py`): the same wall seen from both ends of a hop, the hop toward it.

| Hop (s) | Mean commanded m/s | Wall says m | Odometry m | Error |
|---|---|---|---|---|
| 50 to 69 | 0.38 | 1.57, 1.60 | 1.42 | −9, −11 % |
| 109 to 126 | 0.24 | 1.25, 1.23 | 1.03 | −17, −16 % |
| 204 to 222 | 0.34 | 1.19 | 1.03 | −13 % |
| 275 to 299 | 0.23 | 1.64 | 1.47 | −11 % |
| 350 to 362 | 0.20 | 1.32 | 1.27 | −4 % |
| 95 to 109 | 0.20 | 0.61, 0.63 | 0.66 | +8, +5 % (walls 2.2 to 2.9 m away) |

One short hop with a 99° turn (85 to 95 s) read −30 and −46 % and is left out of the means. This
confounds odometry scale with ToF range scale; the taped walk of 05/12 (4 % short at 0.15 m/s) and
the spread between hops over the same ranges say it is the odometry.

**Against the scan matcher**, with the limit loosened so every hop is judged alone: the corrections
average +4 % along the hop and −9 % across it (to the right), 19 cm rms.

**Not the cause**: the anchor switch rule (1, 2 or 3 confirmation ticks give the same distance, on
the robot and in simulation), a time skew between IMU and joints (±40 ms changes little), the ToF's
yaw (squared to a wall by hand it reads within 1.5°), and floor slip (see below).

**The physics simulation** (`odom_sim.py`, run D 15995, the robot's settings, a perfect IMU):

| Command | True m/s | Odometry | Bridged |
|---|---|---|---|
| vx 0.15 | 0.19 | −11.6 % | −7.7 % |
| vx 0.25 | 0.29 | −15.4 % | −8.0 % |
| vx 0.4 | 0.42 | −18.7 % | −8.9 % |
| vx 0.5 | 0.49 | −17.1 % | −7.5 % |
| vx −0.15 | 0.16 | −3.1 % | −1.4 % |
| vy ±0.2 | 0.13 | −5.9 % | −5.2 % |
| vx 0.25 with vyaw ±0.5 | 0.24 | −14.8 % | −7.6 % |
| vyaw ±1.0 | on the spot | 5 mm | 8 mm |

Spread between robots is 1 to 3 %. Sole friction 0.5 and 1.0 give the same; at 0.3 the feet slip
backwards and the two errors cancel. The older walk policy (mpush2 12750) reads −1 % at 0.15 and
−6 to −10 % faster: the loss depends on the gait.

**What happens at a step** (one simulated robot at 0.4 m/s, tick by tick): the trunk drops about
1 cm from one foot onto the other, both soles are off the floor for a tick or two, and the trunk
covers 10 to 19 mm a tick while the odometry credits 0 to 6 mm. The robot's own odometry shows the
same signature: the trunk's advance on the ticks of a foot change is 2.3, 3.0 and 4.1 mm against
3.3, 5.1 and 7.0 mm mid-stance (commands 0.1 to 0.2, 0.2 to 0.3, above 0.3 m/s), which is 6, 9 and
11 % of the distance, and the estimated trunk height swings 102 to 117 mm.

**The bridge** (`Odometry::with_bridge`, `[odometry] bridge_ticks`): on the ticks where another
foot is bidding for the anchor or taking it, advance the trunk by the mean of the last few stance
ticks, in its own frame.

| Measure, recorded session | Built-in | Bridged (4 ticks) |
|---|---|---|
| Error against walls, mean | −7.6 % | +0.7 % |
| Matcher corrections along the hop | +4.3 % | −0.9 % |
| Matcher corrections across the hop | −9.1 % | −0.4 % |
| Matcher corrections, rms | 19 cm | 9 cm |

In simulation it halves the error and leaves a steady −8 %; on the robot's data nothing is left
over. Turning on the spot and standing are unchanged. A crab correction on top of the bridge makes
the recording worse, so the bridge is the whole correction there.

## 6. Changes in `../microduck` (all off by default)

- `odometry`: `with_bridge(ticks)`; `with_switch`, `with_crossing`, `sole_heights`,
  `foot_positions` for the bench (the crossing did not help and is kept only as a probe);
  `examples/odom_replay.rs`.
- `robotd-params`, `robotd`, `robotctl`, `deploy/robotd.toml`: `[odometry] bridge_ticks`
  (default 0) and `bridge_gain` (default 1.0); read at startup, so a change needs robotd restarted.
- `maploc`: `MotionConfig` (frames from the robot's arrival and leaving, within `radius_m` 0.20 of
  the stop, join its keyframe; a robot that turns on the spot and stands again is one stop),
  `OdomCalConfig` (forward scale and crab, for odometry without the bridge),
  `track_correction_per_m`; the simulator's `Sensor`, `OdoNoise`, `Idle`, `Step::Spin`,
  `Step::Idle`; four tests; `examples/dukki_bench.rs`, `motion_check.rs`.
- `mapd`: `--set key=value` for any mapper setting, as the replay takes.

The workspace tests on the Mac (without `configd` and `nfc`) give 2,160 passed and 1 failed, the
`expressd.conf` packaging test that failed before these changes. The existing maploc tests give the
same results as before. Nothing was cross-built for the board.

## 7. The simulated Dukki

`dukki_bench` sets `maploc::sim` to the recording: head 14° down with the idle glances, sensor to
3 m with range-proportional noise, dropouts and mixed zones at depth edges, 0.25 m/s and 1 rad/s,
pad-style hops, and odometry 7 % short with a 9 % drift to the right. Three rooms, the same seeds
for every variant. With today's mapper it reproduces the recording's split (8 % accepted, 45 %
refused by the limit, 47 % on scan quality; the recording: 6, 45, 48).

"Revisit" is the error in the estimated move between two visits to the same place a minute or more
apart: median and 90th percentile, cm.

| Variant | Revisit, 7 min | Revisit, 28 min | Accepted | Map: drawn right, room found |
|---|---|---|---|---|
| Odometry alone | 9, 20 | 18, 40 | | |
| Today | 9, 21 | 18, 42 | 8 % | 0.45, 0.43 |
| Head level | 11, 19 | | 10 % | 0.48, 0.42 |
| Sweep ±0.9 rad at each stop | 10, 20 | 13, 29 | 21 % | 0.47, 0.55 |
| Moving frames, 3 m | 10, 20 | 13, 25 | 23 % | 0.44, 0.63 |
| Odometry put right only | 10, 21 | 15, 37 | 13 % | 0.64, 0.52 |
| Growing limit only | 13, 34 | | 26 % | 0.49, 0.43 |
| Moving frames, 3 m, growing limit | 12, 25 | 12, 25 | 55 % | 0.53, 0.64 |
| Moving frames, 3 m, odometry put right | 7, 20 | 8, 19 | 41 % | 0.70, 0.71 |
| All three | 7, 16 | 6, 13 | 63 % | 0.76, 0.70 |
| Sweep, odometry put right, growing limit | 7, 17 | 6, 19 | 56 % | 0.77, 0.66 |
| A full turn at each stop, all three | 6, 13 | 6, 13 | 85 % | 0.83, 0.76 |
| Today's scans, perfect odometry | 3, 8 | | 21 % | 0.92, 0.60 |

- A growing limit with today's thin scans lets wrong matches in and is worse than no change.
- With perfect odometry and today's scans the mapper still accepts only a fifth of its stops and
  adds error of its own: the scans are the limit there.
- With odometry as a slow walk gives it (4 % short), the sweep and the moving frames alone lift
  acceptance from 11 % to about 46 %.

## 8. The recording through the changed mapper

Accepted stops of about 30; the session has no ground truth, so this counts agreement, not
correctness.

| Mapper | Odometry | Accepted | Failed on scan quality |
|---|---|---|---|
| Default | recorded | 2 | 15 |
| Moving frames | recorded | 4 | 10 |
| Moving frames, 3 m | recorded | 5 | 7 |
| Moving frames, 3 m, growing limit | recorded | 11 | 7 |
| Moving frames, 3 m, growing limit, scale 1.06 and crab −0.12 | recorded | 15 | 8 |
| Default | bridged | 5 | 18 |
| Moving frames, 3 m | bridged | 7 | 8 |
| Moving frames, 3 m, growing limit | bridged | 12 | 8 |

At mapd's 25 Hz state rate the fifth row gives 13. The scale and crab of that row were fitted to
this recording; the bridge was not.

## 9. To try on the robot

The plan as written on 05/12, with what became of each step:

1. A taped fast walk before anything changes: `odom_test.py custom 0.4 0 0 4`, twice. It should
   read 10 to 15 % short. *Not done.*
2. robotd with `[odometry] bridge_ticks = 4`; the same walk again, and `custom 0.15 0 0 8`. If it
   still reads short, raise `bridge_gain` (1.25 is the simulation's figure). *Not done, and not
   wanted with a walk that does not hop (section 12); the bridge stays in the code, off.*
3. mapd with `--set motion.enabled=true --set project.max_range_m=3.0 --set
   track_correction_per_m=0.10 --set track_max_correction_rad=0.0873 --set motion.radius_m=0.35
   --set keyframe.min_hits=2` in its unit's `ExecStart` (section 11 is where these come from), a
   wiped map, and a pad session recorded with `map_record.py`. Turn slowly on the spot at a few
   stops. *Done on 06/12 without wiping the map (sections 14 and 15).*
4. Replay that recording on the Mac with the old and new settings. *Done (sections 13 and 15).*

## 10. Open

- Everything rests on hard-floor sessions. Carpet may differ: the soles may sink.
- No ground truth yet. A taped walk with nohopF (`odom_test.py custom 0.4 0 0 4` and
  `custom 0.15 0 0 8`) gives the odometry's scale; an overhead camera and a tag on the robot would
  let every number here be checked instead of inferred.
- nohopF on the robot: pushes by hand against run D, and standing still after a stop.
- The hit share (section 15): `min_hit_frac` 0.3 on the robot, or the share of the known points
  in the mapper.
- The yaw limit: 5° refused corrections of 6 to 7° from stops with good scores (section 15).
- The growing limit's rate and the bridge's stance count were not tuned beyond a first choice.
- The trunk IMU's quaternion flicker (section 3).
- A wider look at each stop is still worth having (section 7): the idle glances turn the head a
  median 39°.

## 11. More simulation (05/12/2026, evening)

`dukki_bench` gained `--set`, `--odo right|left8|skid` (what the bridge leaves: nothing, or 8 %
short), `--kidnap`, `--clutter` and `--overhang`, and a count of accepted matches that moved the
pose 5 cm or more away from the truth ("wrong"). Outputs are in the data folder's
`analysis/sweeps/`; 8 seeds, 3 rooms, 40 hops unless said.

**Settings** (moving frames, 3 m; the first two rows with odometry put right, the rest with 8 %
left short):

| Setting | Result |
|---|---|
| Growing limit, per metre | 0.05 already takes acceptance from 51 to 66 %; more changes nothing (the search window stops at 40 cm). Wrong accepts 2 % fixed, 4 % at 0.05 to 0.10, 5.5 % beyond |
| Growing limit with today's thin scans | Wrong accepts 5 to 20 %, revisit error 10 to 15 cm: never without the wider scans |
| Heading limit 3° to 5° | Acceptance 65 to 76 %, wrong accepts down a little |
| Obstacle votes (`keyframe.min_hits`) 3 to 2 | Acceptance 65 to 79 %, obstacle cells a stop 109 to 163, no more wrong accepts |
| Moving-frame radius | 0.05 m: 57 % accepted; 0.20: 65 %; 0.60: 75 % |
| Range kept | 2.0 to 3.5 m: room found 0.66 to 0.71, little else |
| Lead and trail time | 5 to 30 s: no difference |

On the recording (bridged odometry, moving frames, 3 m), accepted of 30: fixed limit 7; growing
0.05 or 0.10: 10; with the 5° heading limit: 16; with a 0.35 m radius: 17 (0.6 m: 10, so not
wider); all of those and two votes: 18.

**Lost and found.** Upstream's own scenarios (carried, rebooted in place and elsewhere, sat, carried
while seated, stumbled, laps) all pass with moving frames on. The growing limit alone, on their
narrow scans, fails three of them (a lap ends 12 cm off instead of 7); with moving frames it fails
only the stumble, on heading (4.9° against 4.5°). With the simulated Dukki, after a map of 25 hops
and 12 hops to find itself, tracking within 20 cm of the truth at the end:

| What happened | Today | Sweep | Moving frames | Moving frames, growing limit | A turn at each stop too |
|---|---|---|---|---|---|
| Carried elsewhere | 58 % | 67 % | 83 % | 88 % | 96 % |
| Carried while seated | 50 % | 75 % | 83 % | 88 % | 96 % |
| Sat and stood in place | 38 % | 79 % | 75 % | 96 % | 92 % |
| Stumbled 20 to 30 cm | 29 % | 62 % | 71 % | 92 % | 96 % |

Time spent tracking 40 cm or more off after the event: 8 to 32 % today, 2 to 3 % with moving frames
and the growing limit.

**A less tidy room.** A chair that is somewhere else every few stops, a person standing in view at
one stop in four, and furniture whose lower part stands 8 cm proud of the rest:

| Mapper | Tidy room | Untidy room |
|---|---|---|
| Today | revisit 10, 25 cm; 10 % accepted | 11, 29 cm; 9 % |
| Today, growing limit | 15, 39 cm; 20 % of accepts wrong | 12, 39 cm; 17 % wrong |
| Moving frames, growing limit | 6, 13 cm; 67 %; 4 % wrong | 7, 17 cm; 56 %; 7 % wrong |
| The same, two votes | | 6, 13 cm; 69 %; 5 % wrong |
| A turn at each stop too | | 6, 14 cm; 76 %; 3 % wrong |
| Moving frames, growing limit, odometry not fixed | | 13, 26 cm; 48 %; 11 % wrong |

The two "Today" rows have the furniture only, without the chair and the person. Nothing breaks;
the untidy room costs about ten points of acceptance.

**The bridge against true motion** (`odom-sim-wide.sh` on blackbox; every command from standing,
held 6 s and stopped; error along the true move over the whole run, forward commands and arcs):

| Walk policy, ground | Built-in | Bridge | Gain 1.25 | Gain 1.5 |
|---|---|---|---|---|
| Run D 15995 (on the robot), hard floor | −15 % | −8 % | −4 % | 0 % |
| Run D, soft ground | −12 % | −5 % | −1 % | +4 % |
| Run D, joint friction 1 to 3 | −9 % | −5 % | −1 % | +3 % |
| mpush2 12750 | −6 % | −3 % | +2 % | +6 % |
| fastF 20999 | −24 % | −13 % | −9 % | −6 % |
| gearplay 10000 | −33 % | −15 % | −12 % | −8 % |
| friction 9250 | −41 % | −27 % | −24 % | −21 % |

- The number of stance ticks averaged (2, 4, 8) makes no difference; bridging a second tick before
  the change helps fast walking and hurts sidesteps.
- Starts and stops add nothing; turning on the spot stays within 1.5 cm (2.5 cm for friction 9250).
- Backwards and sideways the bridge changes little for run D (−4 to −2 %, −5 %). For mpush2
  backwards it is wrong: +1 % becomes +12 %.
- On the recording the gain wants to be between 1.0 and 1.25 (walls: +0.5 % at 1.0, +6 % at 1.25;
  without the hop toward the far walls, −4 % and +1 %). A taped walk settles it.
- How short the odometry reads is a property of the walk policy: 6 % to 41 % across five of ours.
  `odom_sim.py` belongs in the checks a walk policy gets before it goes on the robot, and a cost on
  hopping in training would do more than any correction.

## 12. A walk that does not hop (05/12/2026, simulation only)

Run D 15995 fine-tuned for 1,000 iterations on its own last-stage recipe with one added cost
(microduck_rl `tasks/dukki.py` item 20, off by default; `runs/nohop-chain.sh` on blackbox):

| Run | Cost | Weight |
|---|---|---|
| nohopA | time with no sole on the floor (`DUKKI_NO_FLIGHT`) | −20 per second |
| nohopB | the same | −60 |
| nohopC | horizontal speed of the lower sole (`DUKKI_PLANTED_FOOT`) | −5 per m/s |
| nohopD | the same | −15 |

Odometry against true motion (`odom_sim.py`, built-in rule, no bridge; ten robots a command, joint
friction 0.8 to 1.1), and the robot-band evaluations run D had:

| | Run D 15995 | nohopA | nohopB | nohopC | nohopD |
|---|---|---|---|---|---|
| Forward 0.15 / 0.25 / 0.4 / 0.5, % | −11 / −14 / −18 / −17 | −1 / −2 / −2 / −2 | +1 / −1 / −1 / −1 | −11 / −4 / −10 / −9 | 0 / −1 / −2 / −3 |
| Backwards 0.15 / 0.3, % | −4 / −5 | −2 / −3 | (+6) / −2 | −1 / −3 | −1 / −2 |
| Sideways 0.2, % | −5 | −2 | −2, −3 | −3 | −2 |
| No sole down, share of ticks | 4–6 % | 0 % | 0 % | 0–2 % | 0 % |
| Falls to one kick, of 864 | 34 | 67 | 108 | 29 | 55 |
| of those, kicks of 0.7 m/s | 2 | 15 | 20 | 1 | 14 |
| Falls on terrain, hard / soft, of 600 | 18 / 125 | 21 / 134 | 23 / 158 | 11 / 133 | 11 / 161 |
| Speed at 0.15 asked, forward / back, m/s | 0.19 / 0.16 | 0.16 / 0.15 | 0.14 / 0.08 | 0.14 / 0.15 | 0.16 / 0.10 |
| Speed at 0.30 asked, plane, share | 0.97 | 0.85 | 0.65 | 0.87 | 0.83 |
| Forward 0.15 with joint friction ×2, m/s | 0.16 | 0.11 | 0.11 | 0.05 | 0.13 |
| Turn 1.0 / 0.6 asked, rad/s | 0.89 / 0.49 | 0.95 / 0.52 | 0.92 / 0.35 | 0.89 / 0.35 | 0.83 / 0.36 |
| Sidestep 0.2 asked, m/s | 0.13 | 0.13 | 0.11 | 0.12 | 0.10 |

- Either cost removes the hop and with it the odometry loss; the bridge is then not wanted (it
  makes these policies read 2 to 3 % short).
- nohopA is the one to take further: it keeps run D's turning, sidestep and small-command response
  (forward 0.10 from standing answers better, backwards 0.10 worse) and no longer overshoots the
  speed asked. It pays in push recovery, twice the falls to one hard kick and most of the increase
  at 0.7 m/s, and in margin against stiff joints.
- nohopB pays three times the falls and a third of the speed; nohopC keeps the pushes but only
  halves the loss and stalls at 0.15 with stiff joints; nohopD walks backwards and sideways worse
  than nohopA for the same odometry.
**Follow-up** (`runs/nohop-chain2.sh`): nohopE is run D 15995 with half the cost (−10) for 1,000
iterations; nohopF is nohopA trained 1,500 iterations longer at −20 (checkpoint 18493).

| | Run D 15995 | nohopA 16994 | nohopE 16994 | nohopF 18493 |
|---|---|---|---|---|
| Forward 0.15 / 0.25 / 0.4 / 0.5, % | −11 / −14 / −18 / −17 | −1 / −2 / −2 / −2 | −2 / −3 / −3 / −3 | 0 / −1 / −2 / −1 |
| Backwards 0.15 / 0.3, % | −4 / −5 | −2 / −3 | −3 / −3 | −2 / −3 |
| Sideways 0.2, % | −5 | −2 | −3 | −2 |
| Falls to one kick, of 864 | 34 | 67 | 51 | 36 |
| of those, kicks of 0.7 m/s | 2 | 15 | 14 | 4 |
| of those, backwards | 20 | 37 | 40 | 23 |
| Falls on terrain, hard / soft, of 600 | 18 / 125 | 21 / 134 | 23 / 158 | 12 / 138 |
| Speed at 0.15 asked, forward / back, m/s | 0.19 / 0.16 | 0.16 / 0.15 | 0.16 / 0.15 | 0.15 / 0.15 |
| True speed at 0.5 asked, m/s | 0.50 | 0.43 | 0.46 | 0.44 |
| Forward 0.15 with joint friction ×2, m/s | 0.16 | 0.11 | 0.12 | 0.11 |
| Turn 1.0 / 0.6 asked, rad/s | 0.89 / 0.49 | 0.95 / 0.52 | 0.89 / 0.49 | 0.90 / 0.49 |
| Turn 0.4 from standing, left / right, robots answering | 62 % / 17 % | 17 % / 17 % | 50 % / 12 % | 67 % / 88 % |
| Forward / back 0.10 from standing, answering | 33 % / 75 % | 62 % / 42 % | 79 % / 58 % | 83 % / 92 % |
| Sidestep 0.10 from standing, answering | 29 % / 38 % | 29 % / 29 % | 58 % / 71 % | 75 % / 54 % |

- Push recovery comes back with training, not with a lighter cost: nohopF falls as run D does to
  one kick, with the odometry within 2 %. Half the cost (nohopE) loses a little odometry and still
  falls backwards from standing more than run D.
- nohopF also answers small commands from standing better than run D, and walks at the speed
  asked where run D overshoots by a quarter at 0.15 m/s.
- What it gives up: about 12 % of top speed, and speed when the joints are stiffer than the
  robot's (×2 the bench friction; the robot sits at 0.8 to 1).
- nohopF 18493 is the candidate for the robot: `policies/dukki_walk_nohopF_18493.onnx` on blackbox
  (same inputs, outputs and metadata as run D's export). On the robot the checks are the taped
  walks of section 9 with the bridge off, and pushes by hand against run D.

## 13. nohopF on the robot (06/12/2026)

nohopF 18493 in the walk slot (`/var/lib/robot/robotd.toml`, backup `robotd.toml.15995-before-nohopF`),
a fresh onboard map, and a pad session on the hard floor recorded as on 05/12
(`~/not_work/microduck/data/mapping-20261206/mapsession-nohopF-20261206-122102`). The robot's
robotd and mapd are the installed 0.23.2: no bridge, the stock mapper. No falls.

The two sessions were driven alike, by the recordings: 426 and 430 s, 105 and 107 s on a command,
26.9 and 24.2 m of odometry path, about eleven turns, the same spread of speeds. They are not the
same route, and neither has ground truth.

| | 05/12, run D 15995 | 06/12, nohopF 18493 |
|---|---|---|
| Trunk advance at a foot change against mid-stance, 0.1–0.2 / 0.2–0.3 / 0.3–0.4 / above 0.4 m/s asked | 0.27 / 0.60 / 0.64 / 0.45 | 1.14 / 1.37 / 1.37 / 1.22 |
| Odometry speed against speed asked, the same bands | 1.11 / 1.06 / 0.92 / 0.85 | 1.01 / 0.97 / 0.95 / 0.92 |
| Odometry against walls seen from both ends of a hop | −12 % (11 walls) | +3 % (5 walls: −4, +3, +11, −28, +6) |
| Stops accepted, mapper as installed | 2 of 31 | 7 of 33 |
| Stops accepted, moving frames and 3 m, fixed limit | 6 of 30 | 11 of 30 |
| of the rest, refused by the limit alone | 14 | 8 |
| Stops accepted, section 9 settings (growing limit) | 18 of 30 | 18 of 30 |
| Matcher corrections with those settings, rms / median | 22 cm / 20 cm (13 hops) | 10 cm / 5 cm (5 hops) |
| Legs' summed current walking / standing, mA | 1,685 / 1,162 | 1,571 / 850 |

- The loss at each foot change is gone on the robot, as in simulation: the trunk no longer slows
  in the odometry's eyes at the change of foot (first row; `analysis/stance.py`).
- The odometry no longer reads short by an amount this data can show. Five walls and five pinned
  hops put it within a few per cent either way; a taped walk is still the measure.
- The mapper as installed accepts more (7 against 2), and what it refuses for the limit alone
  falls from 14 to 8. With the growing limit the count is the same, but the corrections it makes
  are half the size, and nothing was lost or thrown out (05/12: lost once, two edges rejected).
- What is left is the scans: 11 of 30 stops still fail on overlap with the map (hit share 0.3
  to 0.5), which is the head's narrow look, not the odometry.
- It draws no more current than run D.

## 14. The changed mapd for the board, and a live view (06/12/2026)

**mapd.** Cross-built from `../microduck` `dukki` with the mapper changes of section 6. `scripts/compute/push-daemons.sh mapd` now installs it with a drop-in,
`mapd.service.d/dukki.conf`, that starts it with the settings of section 9 (`MAPD_SET`; empty for
upstream's mapper). Checked on the Mac before the board: the daemon itself, fed the 06/12
recording through `scripts/policy/map_feed.py` at mapd's own 25 Hz state rate, accepted 18 of 29
stops as the replay did, with stops taking up to 49 ms; and it loads the map the installed mapd
saved. Installed on the robot 06/12/2026 12:45 (the stock binary kept beside it as
`/opt/robot/daemon/hand/bin/mapd.0.23.2-stock`); it started with the six settings and resumed the
morning's 33-stop map. Not yet driven.

**Live view.** `python3 scripts/policy/map_view.py --open` on the Mac shows mapd's map in a
browser at the map's own 2.5 cm cells: the grid refreshed once a second, the robot's pose and its
trail four times a second, the stops numbered, whether it is tracking, looking around or lost.
Drag pans, the wheel zooms, F fits, Space follows the robot. It reads `map.stream` and `map.grid`
through an ssh forward of mapd's socket; nothing is installed on the robot. The map itself only
changes when a stop finishes, because mapd inks one stop at a time.

`map_feed.py` plays a recording back as robotd's and tofd's sockets, so mapd and the viewer can be
run on the Mac against any recorded session.

## 15. The changed mapd on the robot, first session (06/12/2026, 12:46)

nohopF walking, the changed mapd resuming the morning's 33-stop map (built by the installed
mapper), 330 s of pad driving, much of it over ground the morning's map did not have. Recording
`mapsession-nohopF-newmapd-20261206-124646`, with mapd's log and the map it ended on.

- **It runs on the board.** No crash, robotd's loop at 50.0 Hz with none missed. An ordinary stop
  takes 60 to 300 ms (median 213 ms); a search of the whole map while lost takes 1.8 to 3.0 s, and
  there were seven of those. About 9 % of a core over the session.
- **It found itself in the old map**, after eight stops: the first relocalisation seen on this
  robot. After that it believed 6 of 16 stops.
- **The join was right.** The map it ended on (`replays/onboard-after-s2.png`) is the morning's
  with a second room on the right that the morning's drive did not enter. Wall directions agree
  across the two sessions: taken mod 90° in the map frame, the morning's stops give 5.6° and this
  session's 5.4°, and this session's long walls (1.5 m and over) sit within about 5° of the
  morning's, stop by stop. Three later stops with good scores wanted 6 to 7° and were refused by
  the 5° limit, which is the size of that spread. (I first read the second room as the first one
  drawn twice; it is a real room.)
- **The same recording from an empty map**: 4 of 26 accepted by the installed mapper, 10 of 21 by
  the changed one. Fewer than the morning's 18 of 30 because of the new ground: most of what was
  refused had less than half its scan inside the known map.

**The hit share.** A match is believed only if half of *all* the scan's points land on mapped
walls (`min_hit_frac` 0.5). Wide scans reach past the edge of the map, so a stop at the edge
fails that with a good fit: of the morning's 11 refusals, 8 had 60 to 84 % of their *known* points
on walls and wanted 2.5 to 16 cm. With `min_hit_frac` 0.3 the replays accept 24 of 30 (morning)
and 13 of 21 (this session); in the simulated room the share of wrong accepts does not move (11.9 %
at 0.5, 11.4 % at 0.3; untidy room 15.3 % and 12.4 %) and acceptance rises 80 to 84 %. Not on the
robot yet. The better rule is the share of the known points, which needs a mapper change.

