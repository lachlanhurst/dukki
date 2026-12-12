# Mapping study: why the map refuses its matches, and what fixes it

Work of 05 and 06/12/2026. Sections 1 to 11 were done offline on 05/12 from one recorded pad
session, the mapper's simulator and the physics simulation; sections 12 to 15 are the walk policy
trained not to hop, that policy and the changed mapper on the robot on 06/12, and what the robot
showed; sections 16 to 19 are what followed the same afternoon and evening: a head sweep at each
stop, the sensor's own quality figures, a wrong relocalisation, and what was done about how a
lost robot finds itself. The code is in `../microduck` (branch `dukki`) and microduck_rl (`dukki-j288`); the data is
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

**Since then (sections 12 to 19):**

- The hop can be trained out of the walk. nohopF 18493, run D fine-tuned with a cost on the time
  with no sole down, reads within 2 % in simulation with run D's push recovery, and on the robot
  the loss at each foot change is gone. With it the bridge (fix 1) is not wanted. It is in the walk
  slot on trial from 06/12/2026.
- The changed mapper (fixes 2 to 4, with the settings of section 9) is installed on the robot
  from 06/12/2026. In its first session it found itself in a map saved by the old mapper and added
  a room to it in the right place.
- What refuses stops now is mostly one rule: a match needs half of all its scan on mapped walls,
  and a wide scan at the edge of the map cannot have that (section 15). The robot's mapd asks for
  0.3 instead from 06/12/2026 16:29 (section 16).
- robotd can sweep the head once at each stop (`[idle] survey_yaw`, section 16), on the robot at
  ±0.9 rad from 06/12/2026 16:37. In the first session with both, from an empty map, a stop
  spanned a median 140° (100° before), mapd believed 30 of the 35 stops made at a new place (6 of
  15 at 12:46), was never lost and closed its first loop on this robot.
- A lost robot left standing more than 10 s joined the map on one view, in the wrong place
  (section 18). The mapper now wants the confirming stop to be somewhere else, and can hold a
  whole-map join on probation and undo it (section 19). Measured on the day's recordings, wrong
  first joins go from 4 of 36 to none. On the robot from 20:07: the first drive after a restart
  joined the map at the second place it stopped and two later stops bore the join out.
- tofd now also reports the sensor's own sigma and signal for each range (section 17). Sigma is an
  honest noise figure, but gating the mapper on it showed no gain in two sessions and it does not
  extend the range, so the gates stay off.
- The robot's map was wiped on 06/12/2026 17:32 and restarted; in the first drive after, 17 of 18
  stops at a new place were believed.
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
pad session. Fixed in code 08/12/2026, not yet on the robot: the bridge carries the chip's
quaternion on the gyro and sends it whole (bridge protocol 4, `hardware.md` section 6.1).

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
- The hit share: 0.3 is on the robot (section 16). The share of the known points, in the mapper,
  is the better rule and is not written.
- The yaw limit: 5° refused corrections of 6 to 7° from stops with good scores (section 15), but
  8° gains nothing in the replays (section 16). Left at 5°.
- Finding itself (section 19): one view is wrong about a quarter of the time where the map has no
  stop near it, so it is no longer trusted alone. What is left in simulation is the mirror image
  of a nearly symmetric room, a half turn out, which geometry cannot tell apart; a camera
  fingerprint of the place, as upstream's design suggests, could. Loosening the lost robot's
  threshold (`wide_min_hit_frac` 0.55, section 16) stays untried.
- Probation (section 19) has borne out one right join on the robot; it has not yet had a wrong one
  to undo there. A join on probation is not marked in the saved map: a restart keeps it.
- The sensor's sigma (section 17): not used. Weighting a match by it, or ground truth to judge a
  gate against, would reopen it.
- The head sweep (section 16): one session on the hard floor. Carpet, where standing still has
  been a narrow window, is not tried. 16 of 40 sweeps were cut short by driving off.
- The growing limit's rate and the bridge's stance count were not tuned beyond a first choice.
- The trunk IMU's quaternion flicker (section 3): fixed in the bridge 08/12/2026, to flash and check on
  the robot.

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
changes when a stop finishes, because mapd inks one stop at a time. From 11/12/2026 the same page
also shows the camera with the detector's boxes on it (`vision-setup.md` section 1); `--no-camera`
gives the map alone.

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


## 16. The hit share on the robot, and a head sweep at each stop (06/12/2026, afternoon)

The code of sections 16 to 18 is `../microduck` `dukki` `dd30959c` (the sweep), `4bd66b18` (tofd's
sigma and signal), `7cc48706` (the mapper's gates on them) and `b5fa25e4` (the relocalisation
fix).

**Settings, tried before the robot.** Two ways, both from the day's recordings: the replay from an
empty map, and mapd itself on the Mac resuming the morning's map and fed the 12:46 session
(`analysis/resume.sh`, which is `map_feed.py` and mapd with `--map`). The second is the robot's
situation in section 15; it starts from a 31-stop copy of the morning's map where the robot had 33,
finds itself after 7 stops instead of 8, and its counts move by about one stop between repeats.
Stops believed:

| Settings | Resumed map | Morning, empty map | 12:46 session, empty map |
|---|---|---|---|
| Section 9's (hit share 0.5, yaw limit 5°) | 7 of 15 | 18 of 30 | 10 of 21 |
| Hit share 0.3 | 9 of 15 | 24 of 30 | 13 of 21 |
| Yaw limit 8° | 7 of 15 | 18 of 30 | 10 of 21 |
| Hit share 0.3 and yaw limit 8° | 9 of 15 | 26 of 30 | 14 of 21 |

- **`min_hit_frac=0.3` is on the robot** from 06/12/2026 16:29, and in `push-daemons.sh`'s
  `MAPD_SET`. It loosens only the match made while tracking, which the correction limit still
  holds; the search of the whole map used while lost has its own threshold.
- **The yaw limit stays at 5°.** Alone it gains nothing. The stops that want 10 to 12° have 13 to
  26 % of their scan on walls: poor matches, which a wider limit would let in.
- **The lost robot's threshold (`wide_min_hit_frac`, 0.6) is a candidate, not a change.** At 0.55
  the resumed run finds itself after 3 stops instead of 7, at a pose the stricter run's refused
  searches then agree with along the same track (they were refused at 55 to 58 %). One session,
  and a wrong join spoils a map: it wants the bench's kidnap runs first.

**A head sweep at each stop.** Upstream's design already has it (`mapping-design.md` section 8):
the autonomous duck stands 4 to 6 s at each goal with the head sweeping ±0.9 rad, and a robot driven
by hand gets only the idle glances. `../microduck` `dukki` now gives the pad-driven robot the same,
as part of robotd's idle look-around and off by default:

| Key in `[idle]` | Default | What |
|---|---|---|
| `survey_yaw` | 0 (off) | How far the head sweeps to each side, rad |
| `survey_s` | 6.0 | The whole sweep: a quarter out, half across, a quarter back |
| `survey_after_s` | 0.8 | Standing still this long before it starts (the glances wait `after_s`, 2 s) |

- One sweep per stop, to a side chosen at random, the head otherwise straight and the beak shut;
  then the glances as before. Each leg is eased, so the head turns at 1.1 rad/s at most with the
  defaults at 0.9 rad: 4° between ToF frames, under a zone's 5.6°.
- It sweeps again only after the robot has moved (walked, fell, was picked up, a scripted move). A
  steered head, or looking around, does not start another. Walking off mid-sweep fades it out like
  a glance, and the next stop starts a whole one.
- Dukki's `robotd.toml` sets `survey_yaw = 0.9`, installed on the robot 06/12/2026 16:37 with all
  seven daemons rebuilt (the old file is beside it as `robotd.toml.before-survey-20261206`). The
  walk policy trained head yaw commands to 1.4 rad, so 0.9 is inside what it has seen.
- **Every daemon that reads `robotd.toml` must be rebuilt with it** (robotd, robotctl, tofd,
  expressd, padd, mediad, mapd). They share one parser that refuses a key it does not know, and
  tofd, mediad and mapd then carry on with their built-in defaults, which for mapd means no map.

In the simulated Dukki (`analysis/sweeps/sweep.sh`: the robot's settings with hit share 0.3,
odometry put right, 8 seeds, 3 rooms, 40 hops; revisit error is median and 90th percentile):

| Look at each stop | Accepted | Wrong accepts | Revisit, cm | Obstacle cells a stop | Span |
|---|---|---|---|---|---|
| Idle glances, tidy room | 88 % | 3.8 % | 5.2, 11.1 | 177 | 160° |
| Sweep ±0.9 rad | 94 % | 3.1 % | 4.6, 10.2 | 284 | 190° |
| Sweep ±1.4 rad | 95 % | 2.5 % | 4.5, 9.9 | 310 | 210° |
| Idle glances, untidy room | 83 % | 4.1 % | 5.8, 13.0 | 203 | 170° |
| Sweep ±0.9 rad | 91 % | 3.4 % | 5.0, 11.6 | 316 | 200° |
| Sweep ±1.4 rad | 94 % | 3.0 % | 4.7, 10.0 | 346 | 220° |

The simulation is kinder than the house: it accepts 88 % where the replays of the robot's own
sessions accept 60 to 80 %, so the sweep should be worth more on the robot than these six points.
The stops in the day's two sessions lasted a median 8 to 9 s (a quarter under 4 s): most are long
enough for the whole sweep, which ends 6.8 s after stopping.

**The first session with both (16:41, hard floor, 620 s, map started empty).** Recording
`mapsession-nohopF-survey-20261206-164149`, with mapd's and robotd's logs and the map it ended on.

- **On the robot:** 53 stops, 45 of the 51 that had something to match believed, against 6 of 16
  at 12:46. That count flatters: a stop longer than 10 s is cut into two keyframes, and the second
  matches the first as a matter of course. Without those, 30 of 35 stops at a new place were
  believed (86 %), against 6 of 15 at 12:46 (40 %). Never lost after the start, and one loop
  closed (stop 16 to stop 30, 6 cm): the first on this robot. A stop took a median 52 ms to process, 322 ms at most; robotd held 50.0 Hz
  with none missed. No falls.
- **The sweep ran:** 40 started, 24 finished; the other 16 were cut short by driving off. The head
  reached 0.85 rad at 0.88 commanded.
- **The robot stood as still.** Trunk gyro while standing, RMS in roll, pitch and yaw: 0.034,
  0.057 and 0.051 rad/s with the head turning fast, 0.052, 0.062 and 0.071 with it held. Odometry
  crept a median 1 mm over a stop, as at 12:46.
- **Each stop sees more.** Keyframes made on the robot by the same mapper, stops at a new place
  only: span a median 100° and 116 obstacle cells at 12:46 (18 stops, glances only), 140° and 163
  now (35 stops), and 150° and 172 for the 27 of those that lasted the whole sweep.

The three sessions of the day from an empty map under the same settings (`analysis/
survey-compare.sh`). They are three different drives, and this one had longer stops, so the
columns are not a controlled comparison; the counts include the second keyframes of long stops,
of which the 16:41 session has most (17 of its 52 keyframes):

| Mapper | 12:21, glances | 12:46, glances | 16:41, sweep |
|---|---|---|---|
| Installed (stock) | 7 of 33 | 4 of 26 | 20 of 59 |
| Section 9's settings, hit share 0.5 | 18 of 30 | 10 of 21 | 38 of 52 |
| The same, hit share 0.3 (as on the robot) | 24 of 30 | 13 of 21 | 46 of 52 |
| The same without the moving frames | | | 38 of 58 |

Of the six stops refused on the robot, three wanted 5 to 7° with 37 to 45 % of the scan on walls
and met the yaw limit; a limit of 8° accepts two more in the replay (48 of 52), 6.5° none. One
wanted 52 cm and 11°, one had 11 % on walls. The yaw limit stays at 5°.

## 17. The sensor's own word on each range (06/12/2026, evening)

Upstream's tofd asks the VL53L8CX for distance and status only; ST's driver is built with every
other output off, to keep an 8 × 8 readout at about 250 bytes on a bus Pollen's HAT shares with a
codec. Dukki's head bus carries the ToF and the BMI088 only. `../microduck` `dukki` now has:

- **tofd**, a build feature `quality` (off by default; `push-daemons.sh` turns it on, `TOF_QUALITY=0`
  for upstream's build): the sensor also reports each range's **sigma** (its own estimate of the
  range's noise, mm) and **signal** (the return's strength, kcps per SPAD), and `tof.frame` carries
  them as `sigma_mm` and `signal_kcps`. A frame without them is the frame it always was on the
  wire, so every other daemon reads either. VL53L8CX only; the VL53L5CX build is unchanged.
- **maploc**, three gates in `project.*`, all off at zero: `max_sigma_mm`, `max_sigma_frac` (sigma
  as a share of the range) and `min_signal_kcps`. A doubted range is dropped whole. Frames that
  report neither pass as before.

On the robot from 06/12/2026 17:10 (tofd only; mapd is unchanged and ignores the new fields). The
frame period is unchanged at 64 ms. Sitting, looking at the floor at 13 to 25 cm, the reported
sigma is 1 mm against a measured frame-to-frame spread of 1.2 to 1.9 mm, and signal falls from
7,300 to 700 kcps per SPAD across that range.

**One driven session** (17:18, 11.7 min, `mapsession-nohopF-quality-20261206-171845`; scripts in
`analysis/quality/`). It is a poor one for the purpose: the robot stood near walls for most of it,
88 % of the valid readings are within 0.5 m and 0.2 % beyond 2 m, and it has 14 stops at a new
place.

- **Sigma does say how noisy a range is.** In 198 windows where the robot stood with its head held,
  each zone's frame-to-frame spread against its reported sigma: rank correlation 0.71 over all
  12,499 zone-windows, and 0.68 to 0.90 inside each range band from 0.35 to 2 m, so it says more
  than the range alone does. In size it runs a little under the measured spread:

  | Range, m | Zone-windows | Measured spread, mm | Reported sigma, mm | Signal, kcps |
  |---|---|---|---|---|
  | 0.35 to 0.5 | 8,094 | 2.1 | 1.0 | 670 |
  | 0.5 to 0.75 | 1,061 | 4.3 | 3.4 | 197 |
  | 1.0 to 1.5 | 303 | 5.2 | 4.3 | 87 |
  | 1.5 to 2.0 | 33 | 7.7 | 7.9 | 34 |

- **It picks out the readings that jump.** 2.7 % of the readings the sensor calls valid are more
  than 15 mm or 2.5 % of range from their zone's median while nothing moves. Many are zones beside
  a strong near surface that report a faint return at about its range: signal 70 to 150 where the
  surface itself gives 700 to 1,500, sigma 5 to 10 mm, status 5. What a gate would drop:

  | Gate | Readings dropped | Jumps dropped |
  |---|---|---|
  | Sigma above 0.75 % of range | 11.3 % | 94.6 % |
  | Sigma above 1 % of range | 8.4 % | 87.6 % |
  | Sigma above 1.5 % of range | 4.8 % | 62.6 % |
  | Sigma above 6 mm | 6.0 % | 77.2 % |
  | Signal below 50 kcps | 3.2 % | 38.6 % |
  | Signal below 120 kcps | 10.4 % | 87.0 % |
  | Status 9 dropped | 2.3 % | 15.6 % |

  A gate on signal alone is no use for a map: signal falls with range (34 kcps at 1.5 to 2 m), so
  it would take the far walls first. Sigma as a share of range is the candidate. Beyond 1 m it
  does much less (jumps 7.7 % to 4.4 % at 1 to 2 m), on few readings.
- **Whether the map gains is not shown.** From an empty map with the robot's settings, stops at a
  new place believed: no gate 9 of 14, sigma above 1 % 10 of 13, 0.75 % 8 of 10, 1.5 % 7 of 12;
  with returns kept to 4 m, 10 of 14 and 9 of 12. All within the noise of 14 stops. The gate at
  1 % does take a quarter of the obstacle cells out of a keyframe (72 to 55, median) for 8 % of
  the readings, which fits those readings being scattered, but there is no ground truth to say
  the cells were false.
- **Not on the robot.** The gates are in its mapd from 17:26 and off.

**A second session, an ordinary drive** (17:37, 5.4 min, from the wiped map,
`mapsession-nohopF-freshmap-20261206-173749`): 57 % of the valid readings beyond 0.5 m, 3.5 %
beyond 2 m.

- **On the robot** (no gate, the relocalisation fix of section 18 in): 17 of 18 stops at a new
  place believed; keyframes at a new place span a median 150° with 166 obstacle cells. The robot
  fell once, walking forward at 0.37 m/s with the head straight; mapd called itself lost and
  found itself two stops later in a search nearby, confirmed by a stop 0.5 m on.
- **Sigma by range, every valid reading:**

  | Range, m | Readings | Sigma, mm (median, 90th pct) | As a share of range (median, 90th pct) | Signal, kcps |
  |---|---|---|---|---|
  | 0.08 to 0.5 | 120,503 | 2, 3 | 0.49 %, 0.79 % | 373 |
  | 0.5 to 1.0 | 118,533 | 4, 10 | 0.67 %, 1.41 % | 135 |
  | 1.0 to 1.5 | 26,291 | 6, 16 | 0.50 %, 1.33 % | 57 |
  | 1.5 to 2.0 | 12,713 | 8, 21 | 0.47 %, 1.23 % | 33 |
  | 2.0 to 3.0 | 9,335 | 12, 26 | 0.50 %, 1.1 % | 18 |
  | 3.0 to 4.5 | 882 | 16, 29 | 0.50 %, 0.87 % | 11 |

  Sigma grows with range and stays about half a percent of it. The far returns are few (0.3 % of
  readings beyond 3 m), not noisy by the sensor's account, so sigma does not stand in for the 3 m
  cut: what is missing out there is returns, and a gate cannot add those.
- **The gate costs more on an ordinary drive.** Sigma above 1 % of range drops 15.5 % of the
  readings inside 3 m (0.75 %: 26.6 %; 1.5 %: 6.6 %), most of them between 0.5 and 1 m, where the
  floor is seen at a shallow angle.
- **Stops believed, from an empty map** (`analysis/quality/gates-freshmap.txt`): no gate 15 of 17;
  sigma above 0.75 % 17 of 17, 1 % 13 of 17, 1.5 % 13 of 17, 2 % 14 of 17; signal below 50 kcps 8
  of 15. Not ordered by the gate, so noise. The share of a believed match's obstacle cells that
  other stops saw as clear floor does fall, 4.0 % to between 1.3 and 2.5 % with a sigma gate (3.6 %
  at 2 %), which fits the gate taking scattered readings out; on 17 matches it is a hint.

**Where this leaves it.** Sigma is an honest measure of each range's noise and it marks most of
the readings that jump. Two sessions show no gain in stops believed from gating on it, and it does
not extend the range. Not useful enough to use: the gates stay off (agreed with the user,
06/12/2026). tofd keeps reporting both values, which costs nothing
measurable and puts them in every recording from here on. What would settle it is ground truth
(a known wall, or the overhead camera of section 10), or using sigma to weight a match rather than
to drop readings.

Counting note for every table from here on: stops at a new place only (`analysis/ev2.py`); the
second keyframes of long stops are left out.

## 18. A wrong relocalisation, and why (06/12/2026, 17:18)

The robot was restarted in a 78-stop map (the 16:41 session's and 25 stops driven after it) and
left standing about 30 s. mapd found one candidate place for the first 10 s of that stop, the
next 10 s "agreed", and it joined the map there: 1.3 m out in floor the map has never seen. The
user saw it was wrong. Three stops made elsewhere straight after were refused wanting 16 to 32 cm
and 9 to 11°, and the stops after those matched the wrongly placed ones.

- **The mechanism.** A relocalisation needs a second stop to agree with the first
  (`mapping-design.md` section 4). A stop longer than `keyframe.max_frames` (150 frames, 10 s) is
  closed and a fresh keyframe opened on the same spot, and that keyframe counts as the second
  stop. Its odometry pose was 1 cm from the first's. So one view confirmed itself. The simulator
  shows the same with upstream's settings: a lost robot standing 32 s relocalises alone
  (`maploc/tests/sim.rs`, `standing_long_in_one_place_...`). The head sweep makes it more likely
  on Dukki, because stops are now held longer. The 12:46 relocalisation was not of this kind: its
  two stops were 0.75 m apart.
- **The fix**, in `../microduck` `dukki`: `reloc_apart_m` and `reloc_apart_rad` (both 0 by
  default, which is upstream's behaviour). When set, an earlier candidate only confirms a stop
  that is that far from it or turned that far, by odometry; a same-place candidate waits, and
  the log says "a stop somewhere else must agree". On the robot from 17:26 at 0.3 m and 1 rad
  (`MAPD_SET`).
- **The map** was put back to the 79 keyframes it had before that boot
  (`wrong-reloc/prune_map.py`; the full wrong map is kept on the robot as
  `/root/map.json.wrong-reloc-full-172601`).
- **What the fix does not cure.** mapd on the Mac, resuming that 79-keyframe map and fed the
  session (`analysis/wrong-reloc.sh`): as it was, it joins twice, both times confirmed from the
  same spot, at two other places than the robot's own run chose; with the fix it joins nowhere in
  29 stops, because no two stops in different places agree. While the robot stood on one spot the
  search alternated between two places 3.4 m apart. So single views are ambiguous in this map,
  and a robot restarted in it stays lost rather than wrong. Why they are ambiguous is open: the
  map's size, the wider scans, or the map itself.

## 19. How a lost robot finds itself: more than one view, and a second look (06/12/2026, evening)

Two things were open after section 18: why one view of the map fits several places, and that the
mapper never doubts a join once made.

**A bench with a reference.** `maploc/examples/reloc_bench.rs` runs the mapper over a whole
recorded session and keeps its map and where it was at every instant. Then it splits the session's
stops in two, alternately. One half stays in the map; a mapper that has just been switched on,
lost, with that half-map, is fed the session from each stop of the other half onwards, with the
depth frames of the map's own stops left out. So it never sees a view the map was built from, and
the map covers the place from standpoints a stride or two away. Where it says it is, against
where the reference had it, is the score (wrong: more than 0.35 m or 20° out). The four nohopF
sessions of the day give 36 trials of eight stops (`analysis/reloc/policies.sh`). With every stop
left in the map, 126 of 128 trials join in the right place, which checks the bench.

The reference is the mapper's own tracking, not truth. Two joins it called wrong were each
followed by ten stops believed with 70 to 88 % of the scan on walls: there the reference was out,
not the join. Read the "wrong" columns as an upper bound.

**Why one view fits several places.** One stop's own best place in the map, where the search
offered one:

| | Right | Wrong |
|---|---|---|
| The map had a stop within 0.6 m and 60° of it | 34 | 1 |
| It did not | 33 | 13 |

Where the map has seen the place from nearby, one view is right 97 % of the time. Where it has
only seen it from further off, the search still offers a place that passes every gate, and 28 % of
those are wrong. In the simulated rooms (`dukki_bench --kidnap reboot`, new) every wrong join is
179 to 180° out: the far corner of a room that is nearly its own mirror image.

**What the mapper does now** (`../microduck` `dukki`, all off by default):

| Setting | What |
|---|---|
| `reloc_apart_m`, `reloc_apart_rad` | The stop that confirms a candidate must be this far from it or turned this far (section 18) |
| `reloc_confirm_stops` | How many such stops must agree before a whole-map join; 2 as shipped |
| `reloc_probation_stops` | After a whole-map join, this many later stops must be believed against the map as it was before the join, or the join is undone |
| `reloc_probation_strikes` (2), `reloc_probation_patience` (6) | Undone after this many stops the old map wants more than 0.25 m or 8° away, or this many stops with nothing to bear the join out |

- An undone join takes the island's stops back out of the map, leaves the robot lost, and is not
  offered again while that island lasts.
- A break in the odometry during probation (picked up, a fall, standing up from a sit) ends it,
  since the stops that follow are in another frame. The join is kept if a stop has already borne
  it out and none has told against it, and undone if nothing has yet. At first any break undid it;
  on the robot's first run on its own (06/12/2026, 21:15) a nap eleven seconds after a right join,
  already borne out by a stop and a closed loop, threw the join away and left the robot lost.
- On probation, tracking matches only against the map as it was: the island's own stops sit where
  the join put them and would agree with it, right or wrong (as stops 87 to 90 did in section 18).
- On probation a believed match may move the stop up to 0.25 m and 8°. Without that a right join a
  few degrees out is refused at every stop after it: one trial had four in a row wanting 6° with
  nine tenths of the scan on walls, against the 5° limit.

**What probation has to go on.** Stops after a join, matched against the map as it was:

| | Stops | Believed | A refused one wants (median) |
|---|---|---|---|
| The join was right | 203 | 71 % | 0.10 m, 6° |
| The join was wrong | 41 | 15 % | 0.41 m, 12° |

A wrong join is seldom contradicted outright, because it mostly sits where the map knows little
(a quarter of the scan, median). What marks it is that nothing bears it out, hence the patience.

**The policies** (36 trials; time is tracking after a join):

| Policy | First join right | Wrong | Never | Stops to join, median by session | Time in the wrong place | Joins undone |
|---|---|---|---|---|---|---|
| As shipped | 32 | 4 | 0 | 2 to 3 | 14.7 % | |
| Stops apart | 36 | 0 | 0 | 3 to 8 | 0.0 % | |
| Stops apart, three must agree | 33 | 0 | 3 | 4 to 10 | 0.0 % | |
| Stops apart, probation | 36 | 0 | 0 | 3 to 8 | 0.6 % | 2 of 38, both right |
| As shipped, probation | 32 | 4 | 0 | 2 to 3 | 12.5 % | 2 of the 4 wrong, no right ones |

- Stops apart is what removes the wrong joins. It costs about a stop.
- A third agreeing stop doubles the wait and three trials never joined in eight stops; nothing in
  these 36 trials shows it buying anything over two. In the simulated mirror rooms it does not
  help either. Left at two.
- Probation undoes about one right join in twenty (it is then found again) and catches the wrong
  joins the map does not itself go on to bear out. In simulation it undid 0 to 2 joins in 48.
- The real wrong join of section 18, replayed: with stops apart there is no join in 68 stops,
  with or without probation.

**For the robot:** `MAPD_SET` gains `reloc_probation_stops=2` beside the stops-apart settings.
Simulator tests cover the third stop, a join borne out, a join undone and not taken again, and a
carry during probation (`maploc/tests/sim.rs`).

**On the robot (20:07).** mapd installed with these settings and restarted on the 26-stop map of
17:37, so the robot was lost as at boot. One pad drive of 160 s on the hard floor
(`mapsession-probation-20261206-200732`, with the map as it was before):

| Time | Stop | mapd |
|---|---|---|
| 20:08:27 | 27 | A short stop where the robot stood up: 40° seen of the 60° a search needs |
| 20:08:45 | 28 | Whole-map search, one candidate: a later stop must agree |
| 20:08:48 | 29 | The same candidate, from the same place (the long stop's second keyframe): refused as confirmation, a stop somewhere else must agree |
| 20:09:02 | 30 | A stop somewhere else agrees: joined, on probation |
| 20:09:11 | 31 | Believed against the old map: hit share 0.68, moved 0.11 m and 3° |
| 20:09:20 | 32 | Believed, hit share 0.76: the join is borne out |
| 20:09:30 to 20:10:08 | 33 to 36 | All believed, hit share 0.79 to 0.97, corrections under 5 cm; one loop closed with 1.6 cm left over |

- Stop 29 is the case of section 18, live: this time it confirmed nothing.
- From the first candidate to the join took 17 s, and the join was borne out 18 s later.
- That the join was right is the mapper's own word (six stops in a row believed against the map
  from before the restart, and a loop closed); the driver, watching, judged it to work well. There
  is no ground truth.
- A search of the whole map took 1.8 to 2.6 s on the board; a tracked stop 40 to 150 ms.
- Nothing was undone in this drive. The undo has run only in simulation and in replays.

## 20. What every stop saw and the map did not have (08 to 09/12/2026)

Twenty minutes on its own by the stairs (08/12, `stairs6-auto-20261208-223107`, `autod` walking
planned routes) and two things the driver saw: routes kept being planned into a couch on legs,
which the duck then stopped for; and things about 5 cm high were sometimes stopped for and
sometimes walked into. It fell twice, at the same place, over the lip of something tall beside
the stairs. The recording has both, and a third thing behind the first.

| What | Measured on that run | Setting |
|---|---|---|
| The floor seen under a tall thing voted it off the map | The couch: two to five stops saw its body, twelve to twenty the floor between its legs | mapd `project.tall_m=0.15` |
| The straight line between two stops was drawn as floor walked on | 35 of 61 walks strayed over 0.10 m from the line, up to 1.6 m; the lines wiped 108 cells of wall, none of them under the track really walked | mapd `walked_straight=1.1` |
| The floor reads 2 cm low near the robot | Median walking, 0.15 to 0.45 m off, over four recordings (05/12 to 08/12): -1.8 to -2.6 cm. With the floor margin on top, nothing under 5 to 6 cm was an obstacle | autod `--floor-offset-m 0.02` |

Of the 120 places the gate stopped the duck that night, the map had a wall within 0.25 m of 39;
of the 1,029 grid cells two stops or more had called an obstacle, 395 were walls. How each
setting works, and the replays behind them, are in `../microduck`:
`docs/design/mapping-design.md` section 2.2 and `docs/design/autonomous.md` section 7. All three
are off in upstream's defaults and on in `scripts/compute/push-daemons.sh` (`MAPD_SET`,
`AUTOD_ARGS`).

**Replayed** (`maploc --example replay` with `MAPD_SET`'s settings, with and without the two new
ones; `--save` writes the map):

| Recording | Obstacle cells two stops or more saw that are walls | Track walked near stops the planner would still walk |
|---|---|---|
| 08/12 `stairs6-auto` | 38 % to 57 % | 98 % to 95 % |
| 07/12 `mapsession-auto8` | 38 % to 59 % | 96 % to 92 % |
| 07/12 `mapsession-auto6` | 62 % to 79 % | 91 % to 92 % |
| 09/12 `couch1-auto` (ran with them) | 45 % to 67 % | 95 % to 91 % |

Tracking is no worse: about as many stops are kept and no more are lost. The floor offset,
replayed over the 08/12 run, has the gate inside its stop distance 1.9 s before the first fall.
The second it would not have stopped: the duck had turned on the spot beside the lip and stepped
onto it from the side, under the sensor's view.

**On the robot (09/12, 19:32).** autod and mapd installed with all three, the map wiped, ten
minutes on its own from where it sat (`couch1-auto-20261209-193242`):

| | 08/12, first ten minutes | 09/12 |
|---|---|---|
| Stops for something standing | 49 | 39 |
| Stops a minute of walking asked for | 15.8 | 11.5 |
| Stops at a place it was stopped three times or more | 77 % (whole run) | 33 % |
| Falls | 2 in the whole 20 minutes | 0 |
| Walked | 56 m | 61 m |

- One run each, from different places: fewer stops and far fewer at the same place again is what
  the changes were for, and no more than that is shown.
- Two long lines and an L shape are on the new map where the same recording mapped as before
  has open floor. Whether each is a piece of furniture has not been checked against the room.
- Ten of the 39 stops were for something under 8 cm. About five were for one or two weak returns
  4 to 6 cm up at 0.4 to 0.6 m, which look like the floor; two of those came in where the offset
  fades out (0.35 to 0.45 m).
- 22 of the 39 stops have a wall within 0.25 m on the map (17 as the mapper was).

**Open.**

- Low things are still not walls on the map: only the gate has the offset. The planner routes
  over them and the gate stops the walk.
- A thing beside the feet after a turn on the spot is under the sensor's view (the second fall).
- The map file about doubles with the tall and open cells (1.5 to 3 MB at 64 stops). A map from
  before has none: wipe it for the settings to count.
- The line between stops is not drawn for walks before a restart of mapd (the way walked is not
  saved).
- The simulator's stops are placed too well to lose the couch, so the vote is held by unit tests
  (`maploc/src/keyframe.rs`, `grid.rs`) and the replays above.
- Bearing away from a stair edge at 0.8 rad/s has still not run in a walk: each of the three
  times the duck has met the edge since, it was turning.

## 21. A head that sits lower than its joints say (11 to 12/12/2026)

With the walk policy softJ on trial (`policy-testing.md` section 16) the duck on its own was "seeing a lot of obstacles that are not there". It was not the policy: back to back on one pack, softJ and nohopF were stopped 10.0 and 7.6 times a minute. It was the gate's floor offset of section 20, under a head that does not point where its joints say.

**What was measured.**

- Replaying those runs with and without `--floor-offset-m 0.02`: 26 of 48 obstacle stops of softJ's first run happen only with the offset, and 33 of 35 and 17 of 20 in the pair. Of those, 24 and 15 were early stops in front of something real and 9 and 2 had nothing ahead at all.
- Walked by hand over a metre of bare floor, the same robot showed no phantom under any rule: the floor read 23 mm low, as when the offset was sized. In the runs on its own the floor read 17 mm higher and 1 to 2° steeper.
- The head board's IMU (a BMI088, switched on for this: `[head_imu]` in `robotd.toml`, recorded by `map_record.py` into `head_imu.jsonl`) says why. At rest the head sits further down than the joint chain puts it, by a different amount each time the robot is switched on: 2.1 to 6.9° over seven recordings. The joints read the same throughout. Heat was ruled out (the run with the head board hottest had one of the smallest tilts); what sets it is not known.
- So the fixed 2 cm stood for two numbers, a tilt and a distance, and the tilt moves.

**Three rules tried in its place.** Each was scored by replay through the real gate (`obstacle_replay.rs`) on the same recordings, as times inside the stop distance while walking.

| Rule | What it does | Result |
|---|---|---|
| Vertical faces only (a prototype) | The offset's extra returns count only where the surface rises 25° or more from the zone below | Rejected: at 8 by 8 zones a 4 cm thing is one zone tall, and the floor's own returns slope 21 to 27° by selection |
| The frame's own plane, autod `--floor-plane-m 0.025` | A plane is fitted to each frame's floor returns; a return within 0.45 m that stands 2.5 cm out of it is an obstacle | Quiet where the head is tilted. About a quarter of frames have no clean plane and fall back to the joints, which is where its false stops come from |
| The kinematics corrected, autod `--floor-derived-m 0.035` with `--head-imu-mount` | Up, to the depth sensor, from the head IMU against the trunk IMU and the joints; the floor's distance from the sensor's own floor returns | The quietest in both head conditions |

The derived rule gives true heights, so its threshold is set by the floor's own noise. Walking, the whole floor's reading moves together from frame to frame (the middle of the band by 9 mm at 0.1 to 0.3 m, 17 mm at 0.3 to 0.5 m). The head IMU is steady in about 5 % of walking frames and explains almost none of that, so the rule takes the floor's distance from the frame itself whenever that is within 3 cm of the slow measure.

| Recording | No floor rule | Offset 0.02 | Plane 0.025 | Derived 0.035 |
|---|---|---|---|---|
| On its own, head 4.4° down (11.9 min) | 51 | 75 | 65 | 59 |
| On its own, head 6.9° down (9.2 min) | 88 | 125 | 83 | 52 |
| On its own, head 2.9° down (10.9 min) | 49 | 66 | 69 | 68 |
| The pair, softJ and nohopF | 19, 22 | 60, 44 | 15, 20 | 13, 20 |
| Clear floor, by hand | 4 | 8 | 9 | 11 |
| A thing about 6 cm high, by hand | 0 | 6 | 7 | 13 |

The 6 cm thing is inside the reaction distance from 0.6 m under the plane and the derived rule alike; the offset had it only inside 0.25 m.

**Live.**

| Run (softJ, a fresh map each, 12/12) | Rule | Head further down | Obstacle stops a minute | Median walk between stops | Falls |
|---|---|---|---|---|---|
| 00:29, 10.9 min | Plane 0.02 | 2.9° | 4.8 | 0.81 m | 1, not explained |
| 01:24, 11.9 min | Derived 0.035, plane 0.025 behind it | 4.4° | 2.7 | 1.04 m | 1 |
| 11:05, 9.2 min | Plane 0.025 | 6.9° | 4.4 | 0.62 m | 0 |

The head was at a different tilt in each, so the live rows are not like for like; the replay table is. The fall in the derived run: the duck stopped with something 5 cm from its beak, turned away, walked off turning and went over sideways 2.4 s later. The derived rule had the thing 0.4 s before the plain gate; the plane would have had it 0.8 s before that.

**The mount.** `scripts/policy/head_imu_mount.py` solves the head IMU's axes in the depth sensor's from recordings: at rest over open floor, the floor plane's normal by the sensor against up by the IMU, fitted as a rotation. Dukki's is `0.09076,0.00183,0.99583,0.00917` (w, x, y, z; the IMU is mounted upside down), 0.9° median residual over five recordings. It is poorly pinned about the vertical, because the head hardly rolls or pitches in a walk.

**On the robot:** autod `--floor-derived-m 0.035 --head-imu-mount=0.09076,0.00183,0.99583,0.00917 --floor-plane-m 0.025` (`push-daemons.sh`), the offset at 0. The rules themselves and their arguments are in microduck `docs/design/autonomous.md` section 7.

**Open.**

- Nothing 3 to 4 cm high has been recorded. That is where the plane and the derived rule would differ, and where the fall happened.
- A recording with the head swept in pitch and roll, to pin the mount.
- Why the head sits low, and by a different amount each time.
- The mapper still takes the head from the joints. Section 22 looked at whether that hurts the map: it does not.

## 22. Odometry that reads long, and a heading the map could not take back (12/12/2026)

"Sometimes the odometry isn't quite right, and the map shows walls in offset places." mapd corrects the robot's place against the map only at a stop, and only when the stop's scan fits (30 % of it on known walls) and the correction asked for is within 10 cm plus 10 cm a metre walked since the last one believed, and 5°. A stop that is refused is drawn where odometry had the robot. So the question was what makes stops ask for more than that.

### 22.1 Not the head tilt

Replays from an empty map (`maploc` `replay.rs`, Dukki's settings) with the mapper's pitch allowance at its 3° and at more:

| `project.pitch_offset_rad` | New-place stops believed, run of 11:05 (of 27) | Run of 01:24 (of 20) |
|---|---|---|
| 3° (as it is) | 18 | 12 |
| 4.5° | 11 | 8 |
| 6° | 12 | 10 |
| 7.5° | 8 | 7 |

About 1 % of the cells a stop marks as obstacle are walked through in the next 30 s at any of them, so no floor is being drawn as wall. A 7° tilt moves a wall row by 2 % at most. The 3° stays.

### 22.2 The walk policy

The same replays, by walk policy:

| | softJ (5 runs) | nohopF (6 runs) |
|---|---|---|
| New-place stops believed | 62 of 88 (70 %) | 108 of 138 (78 %) |
| Correction of a believed stop, median | 13.5 cm | 5.6 cm |
| A hop on the map against the same hop by odometry | 12.9 % shorter | 1.4 % shorter |
| Position error over a hop, median | 13.4 cm | 5.6 cm |

Every softJ run had its hops 8 to 22 % short. The map is built partly from odometry, so this overstates it; two measures that do not use the map:

- **Things straight ahead.** Over stretches of straight walking at something standing, how fast the depth sensor has it coming against how fast odometry says the robot goes: softJ's odometry reads 10.2 % long (90 %: 6.3 to 15.6, 11 stretches), nohopF's 5.3 % (2.4 to 8.0, 26 stretches).
- **A wall walk.** `scripts/policy/wall_walk.py` levels the head at a wall about 2 m off (`robot.look`, then `robot.head` resent so the idle look-around does not take the head), reads the wall standing, walks at it holding the heading, stops when it reads 0.65 m and reads again. `--measure` only reads.

| Wall walk, 0.35 command | softJ 19492 | nohopF 18493 |
|---|---|---|
| Wall, start to end | 1.867 to 0.526 m | 1.845 to 0.529 m |
| The robot went | 1.340 m | 1.316 m |
| Odometry | 1.463 m | 1.381 m |
| Odometry reads long by | 9.2 % | 4.9 % |
| Speed by odometry | 0.27 m/s | 0.24 m/s |

One walk each, and the sensor's returns scatter by 3 cm at the far end, so each is good to about 2 points. Against a tape the sensor read 0.449 m for 0.44 and 1.82 m for 1.79, which is the span 1 to 2 % long: the 5 % the two share is the odometry's, not the sensor's, and the figures above are if anything 1 to 2 points low. nohopF has never had a taped walk: on 06/12 five walls put it within a few per cent either way at pad speeds (section 13). In simulation nohopF reads within 2 % and softJ 2 % short. Why the robot differs, and whether the error grows with speed, is not known.

### 22.3 A forward scale

`odom_cal.forward_scale` (the robot goes this many times the forward distance odometry says) in the replays: softJ's position error over a hop goes from 13.4 cm at 1.0 to 8.6 at 0.9, 7.0 at 0.87 and 5.5 at 0.84; nohopF's is 5.6 cm at 1.0 and at 0.95, and 7.3 at 0.9.

A run on its own with softJ and 0.9 on the robot (12:04, 10.2 min, a fresh map, no fall), and its recording replayed both ways:

| The same recording | Scale 0.9 | Scale 1.0 |
|---|---|---|
| New-place stops believed, of 24 | 18 | 15 |
| Correction of a believed stop, median | 9.5 cm | 20.6 cm |
| Position error over a hop, median | 10.1 cm | 18.0 cm |
| The same as a share of the hop | 8 % | 16 % |

8 % of the hop is nohopF's level (9 %). The map still has the hops 3 % shorter than the scaled odometry, so 0.87 would sit nearer the middle.

### 22.4 What spoiled the second half of that run

For its first 20 stops the live map and the replay agree to 3 cm. Then (12:10:29) the mapper believed a weak fit, 44 % of the scan on known walls, that turned its heading 5° left: exactly the limit. The next three stops fitted well (62 to 67 %) and each asked for 7 to 12° back to the right, over the limit, so each was refused and drawn at the wrong heading. In the last five minutes 11 of 18 stops were believed, and 6 of the 7 refused were refused for the turn. The live map ended 0.3 to 1.0 m and 11 to 16° from the replay, which had not believed that one fit and never again met a stop asking for more than 5°.

So one doubtful match at the limit is enough, because the same limit then keeps the map from taking it back. Replays of all twelve runs with the limit (`track_max_correction_rad`) wider:

| Heading limit | softJ at 0.9: believed | hop error | nohopF at 1.0: believed | hop error |
|---|---|---|---|---|
| 5° (as it is) | 70 % | 9.0 cm | 78 % | 5.6 cm |
| 8° | 77 % | 8.9 cm | 79 % | 6.4 cm |
| 12° | 79 % | 8.9 cm | 86 % | 7.2 cm |

More stops believed is not the same as more stops right, and there is no ground truth in any of this. Not changed.

Over that run odometry's heading drifted against the map by about 2° a minute, in step with time and not with how far the robot had turned; over the other runs it is 0 to 2° a minute with no pattern. The mapper takes that up a degree or two a stop.

### 22.5 On the robot, and open

mapd runs with `odom_cal.forward_scale=0.9` while softJ is the walk policy (`push-daemons.sh` `MAPD_SET`); with nohopF it comes out again.

- The heading limit at 8°, and the scale at 0.87, on the robot.
- The robot's journal is capped at 20 MB and had lost the first five minutes of a ten-minute run's logs by its end: copy the logs during a long run, or raise the cap.
- Why softJ's odometry reads long on the robot: a stance foot that slips, or which foot the odometry holds to as the other lands softly. A taped walk at several speeds, both policies.
- Not tried, and outside what the mapper does now: heading from the house's own right angles (the wall directions in one stop's scan give the heading to within a quarter turn, with no drift); placing the last few stops together, so that three good fits outvote one weak one; not drawing a refused stop; the forward scale and the gyro's drift as unknowns the map solves for; printed tags on the walls, read by the camera, as the ground truth all of this lacks.

## 23. Knowing where it is between the stops: a particle filter (12/12/2026)

Everything up to here corrects the robot's place at a stop and carries odometry between two of them. This section tries the other way: a particle filter against the map, fed by the depth sensor while the robot walks. The design is in microduck `docs/design/mapping-design.md` section 3.1; the code is `maploc::mcl` and the mapper's `walk` settings, off unless `walk.enabled=true`.

### 23.1 The filter by itself, on the recordings

`maploc` example `mcl_replay` runs the mapper over a recording for the map and for which stops it believed, then the filter over the same recording from the first stop, on raw odometry. It is scored where the robot arrives at a believed stop after a walk of 0.3 m or more: how far is the filter from the place the mapper finally gave that stop, beside odometry carried from the stop before. The map it weighs against is the final map without the stop being walked to. Twelve autonomy recordings: six with softJ (mapper's forward scale 0.9) and six with nohopF (1.0).

| | softJ, 71 arrivals: median | at 90 % | over 30 cm | nohopF, 86 arrivals: median | at 90 % | over 30 cm |
|---|---|---|---|---|---|---|
| Odometry from the stop before | 8.6 cm | 21.1 cm | 3 | 5.7 cm | 20.1 cm | 4 |
| Filter, every return, running free | 6.7 cm | 93.3 cm | 14 | 4.8 cm | 296.6 cm | 22 |
| Filter, every return, put back at each believed stop | 5.7 cm | 20.1 cm | 5 | 4.3 cm | 33.4 cm | 11 |
| Filter, tall returns only, running free | 4.6 cm | 128.6 cm | 11 | 3.8 cm | 13.6 cm | 2 |
| Filter, tall returns only, put back at each believed stop | 4.1 cm | 21.6 cm | 5 | 3.7 cm | 17.5 cm | 3 |

- Fed every return and left to itself the filter lost the robot for good in two runs. One was after a fall, where the mapper was lost too for four minutes. The other had no fall: between 181 and 202 s it walked off, ended up to 6 m and 76° out, and all the while its guesses agreed with one another to 2 to 6 cm. A filter's spread is not its error.
- The returns that misled it were the floor, read as a low wall under a head tilted further than its joints say (section 21). Returns 15 cm or more over the floor (`project.tall_m`) are never that. With only those and running free, ten of the twelve runs are nearer than odometry at the median, one is a little further (6.9 cm against 5.8), and the twelfth is the fall.
- It does not find itself after a fall. That stays the mapper's job (section 19), and the filter is put back where the mapper finds the robot.
- Its heading is a little worse than the gyro's: 5.2° against 3.9° at 90 % for softJ, 3.8° against 3.0° for nohopF.
- Each guess carries its own forward scale for the odometry. Started at the mapper's 0.9, the softJ runs end at 0.83 to 0.94 (the wall walk of section 22.2 says about 0.90), the nohopF runs at 0.88 to 1.02.
- About 0.02 ms a frame at 400 guesses on the Mac. More guesses (1,000), half the motion noise, or a frame counted as one return in place of three change nothing that matters.

### 23.2 In the mapper

With `walk.enabled` the filter's place as a stop begins is where the stop's match is looked for and what its correction is measured from; a stop whose match is not believed is drawn there, not where odometry had it; a believed stop puts the guesses back around itself; and the pose mapd gives out between stops is the filter's. When the filter has the robot further from odometry's prediction than a match may move a stop, it is set aside for that stop and its guesses are redrawn at odometry's place.

Besides the stops believed, each replay now prints how well the map's stops agree with one another, whatever placed them: each stop's wall cells, where another stop has looked, land on that stop's walls or on floor it saw clear (`replay.rs`, "agreement"). The same twelve recordings, mapper as on the robot:

| | softJ: off | on | nohopF: off | on |
|---|---|---|---|---|
| New-place stops believed | 70 % | 66 to 68 % | 78 % | 76 to 82 % |
| Correction at a believed stop, median | 7.9 cm | 3.5 cm | 5.6 cm | 3.5 cm |
| Wall cells on another stop's walls | 79.3 % | 78.9 to 79.9 % | 82.5 % | 83.2 to 85.4 % |
| Wall cells on floor seen clear | 10.6 % | 10.0 to 10.4 % | 9.6 % | 7.2 to 8.8 % |

The ranges are two replays that differ only in the seed of the filter's random draws: a few points either way is noise. So on these recordings the filter halves what a believed stop has to be moved by, which is the pose the brain walks on being that much nearer, and leaves the map about as it was. In the simulator, a room mapped with a true odometry and then walked with one 12 % long: 10.0 cm off on arriving without the filter, 4.4 cm with it (`maploc/tests/sim.rs`).

### 23.3 On the robot

mapd with `walk.enabled=true` beside the settings of section 22.5, softJ walking, the map wiped before each run, autod as it was.

| | Run of 13:28, heading limit 5° | Run of 14:39, heading limit 8° |
|---|---|---|
| Length | 10.5 min, about 68 m | 9.8 min, about 60 m |
| Falls | 0 | 0 |
| Matched stops believed | 27 of 36 | 23 of 27 |
| Refused with 60 % or more of the scan on walls | 3, wanting 6 to 12° | 0 |
| Filter's place taken / set aside | 32 / 5 | 32 / 0 |
| Stops for an obstacle | 47 | 25 |

The first run ended as the run of section 22.4 had: three stops that fitted well, each refused for the turn it asked for. At the first of them the filter wanted 8° the same way and was set aside by the same 5°. So the second run had the limit at 8° (`track_max_correction_rad=0.14`), and nothing was refused for a turn or set aside. The two runs went different ways about the house, so their stop counts are not to be compared.

Each recording replayed with the filter off and on, at both limits:

| Run | | Off, 5° | Off, 8° | On, 5° | On, 8° |
|---|---|---|---|---|---|
| 13:28 | Wall cells on another stop's walls | 79.5 % | 81.3 % | 82.6 % | 84.5 % |
| | on floor seen clear | 10.6 % | 9.6 % | 7.5 % | 7.0 % |
| | New-place stops believed (of 25) | 19 | 20 | 19 | 21 |
| 14:39 | Wall cells on another stop's walls | 77.5 % | 72.9 % | 80.1 % | 81.2 % |
| | on floor seen clear | 9.5 % | 13.7 % | 6.7 % | 7.1 % |
| | New-place stops believed (of 20) | 13 | 13 | 15 | 16 |

On both the map agrees with itself about 3 points better with the filter. The wider limit helps with the filter and, without it, made the second map worse: a filter that has watched the walls all the way to the stop is some reason to believe a large turn, and odometry alone is not. Two runs, and the seed moves these by a few points.

### 23.4 As it stands, and open

mapd runs with `walk.enabled=true` and the heading limit at 8° (`push-daemons.sh` `MAPD_SET`). To go back, push mapd with those two out of `MAPD_SET`; a map saved with the filter on may hold edges an older mapd does not read, so keep or wipe the map accordingly.

- The dashboard draws the filter's pose as the robot's, and shows nothing else of it: whether it was taken or set aside, its spread and its scale are in mapd's journal, one line a stop.
- autod has only been watched, not measured, on a pose that now moves a little between stops.
- The filter's own scale could replace the hand-set `odom_cal.forward_scale`; it is not fed back.
- Heading: the filter is a little worse than the gyro. Heading from the house's right angles (section 22.5) would suit it as an extra witness.
- There is still no ground truth. The agreement of a map with itself says it is sharp, not that it is right.
- Both robot runs were logged by following the journals into files as they went (`/root/start_walk_run.sh` on the robot), which is the way round the 20 MB journal.

