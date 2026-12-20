# Policy testing on the robot

The first runs of a trained policy on the assembled Dukki, 21 and 22/11/2026: what was tested, what was measured, and what each finding means for the robot's settings and for training. The walk policy at zero command is also what the robot stands with, so most of the tests are stands.

From 19/12/2026 the walk slot holds bodyA 20991 on trial: softJ 19492 taught to lean its body when asked while it stands, and softJ in every other measure (section 17). From 12/12/2026 the walk slot held softJ 19492, nohopF 18493 fine-tuned to put its feet down softly (section 16), with nohopF kept beside it as the way back. From 06/12/2026 the walk slot held nohopF 18493 on trial: run D 15995 fine-tuned not to hop from foot to foot, so that robotd's odometry stops reading short (section 14.13). Before it, and still the reference, the robot ran the walk policy run D 15995 (run `2026-12-01_02-59-22_dukki-walk-freshD-s4`, microduck_rl `dukki-j288`; section 14.6) for walking and for standing still, with robotd's leg filter at 0.84 and head filter at 0.5, the IMU median off and kd 0.07 (section 2). The stand-up policy softer 10750 is kept for getting up after a fall only (robotd's `policy.stand_only_to_get_up`, section 13; the policy itself, section 14.8). It stands still after stopping on carpet and on a hard floor, gets itself up and hands back to the walk policy, and sits and stands on the sit-stand policy still50 11749 (sections 9 and 14.10). Why the robot is more restless than the simulation, and why its falls lean backwards, are still open (section 15). Sections 3 to 12 trace how it got here, from 21/11/2026; section 13 is the shake after stopping, 26/11/2026; section 14 is left against right, stiffer joints and a policy that sees its joints' recent history, 28 to 29/11/2026, then joint friction under load, run D on the robot, a softer get-up and sit-stand rise trained at the robot's friction, 30/11 to 02/12/2026, then a sit-stand that shuffles less, a higher jump and faster walking, 02 to 04/12/2026.

## 1. Setup and tools

The robot runs robotd from microduck `dukki`; `scripts/policy/robotd.toml` is a copy of its settings as installed, which since the upstream 0.23.0 merge is robotd's user layer, `/var/lib/robot/robotd.toml`, over the template in `/etc/robot/robotd.toml` (`compute-setup.md` section 5.8). Before that it was `/etc/robot/robotd.toml`. Policies are exported to ONNX on the training host with microduck_rl's `scripts/export.py` and copied to `/opt/robot/policies/dukki/` on the robot. Every one exported so far is also kept in `policies/` in this repository, with its training run (`policies/README.md`).

Robot tests, `scripts/policy/`, copied to the robot's `/tmp` and run there over ssh:

- `stand_test.py N` enables the walk policy at zero velocity (after robotd's 2.5 s ramp to home), runs N seconds, then disables and relaxes, recording the whole state stream to `/tmp/stand_test.json`. A pushed stand is 60 s with hand pushes from front, back and sides for the first 40 to 45 s and hands off after; an unpushed stand is 60 s hands off.
- `walk_test.py [vx] [seconds] [vy] [vyaw]` sends `robot.move` at 50 Hz (robotd's deadman is 500 ms): 4 s standing, a 1 s ramp to the command, the command for the given time, a 1 s ramp down, 4 s standing. It reports the heading turned, from the gyro (robotd's odometry is wrong for Dukki). The standard test is 0.15 m/s for 6 s on the floor or a mat, about 0.7 m.
- `obs_replay.py` rebuilds the policy's 61 inputs from a recording and runs the ONNX on them. Its actions match the ones recovered from robotd's targets exactly (error 0.0000 rad) only when the inputs and the filter values are right, which makes it a check on both.
- `com_check.py` compares the torques the joints hold in still stances with what the model, posed the same way, needs: the centre of mass fore and aft against the model's (section 8). It runs from a microduck_rl checkout.
- `record.py [seconds]` records the state stream to `/tmp/pad_session.jsonl` while someone drives the robot from the pad; `sitstand_summary.py` (run on the Mac against the copy) lists each sit and rise with its tilt, peak body rate and any fall.
- `fall_cycles.py [N]` drops a standing robot limp (policy and torque off), waits 3 s, and turns the policy back on to get up, N times, recording to `/tmp/fall_cycles.json`. `flip_record.py [seconds]` records the trunk gyro and gravity while the robot is turned by hand and prints per-second peaks (the IMU range check, section 11.3).
- `speed_record.py [seconds] [out]` records robotd's state stream and the head ToF while someone drives the robot from the pad, writing every message to `<out>.part` as it goes so a power cut keeps the data. `stop_summary.py` (on the Mac) reads one or more recordings and reports how still the robot stands after each stop: the twist rate in the first second and later, stands of 5 s or more, the fore-aft sway from 2 s on and which leg targets swing, and the stops grouped by what came before (section 13).
- `stand_summary.py` prints, per 5 s, the action change per tick, the gyro and the worst tilt, the restless seconds (action change above 0.03 rad a tick) and robotd's loop timing. `timeline.py` is a per-second view; `obs_compare.py` compares the robot's inputs with the simulation's.
- `cmd_sweep.py` runs sets of step commands on the robot (turning on the spot, forward and back, sideways, arcs), each held a few seconds and then stopped, recording the state stream; `cmd_sweep_summary.py` (on the Mac, from a microduck_rl checkout) reports what each command got, how fast it rose and what the robot coasted after the stop, and reads microduck_rl's simulated sweep too (section 14.1). `leg_track.py` reads a `cmd_sweep.py` recording and compares the legs joint by joint, the right mirrored onto the left: the mean and RMS of target minus joint, the commanded torque against the direction of motion (a friction measure), and the current (section 14.3). `limp_record.py` records the joints with the servos off while someone moves them by hand, for the travel checks in `hardware.md` section 12.
- `odom_test.py COURSE` checks robotd's contact odometry against the floor (the map's refused matches, December 2026). It stands the robot and waits for pencil ticks at the middle of each toe, walks a scripted course (`fwd`, `back`, `left`, `right`, `turnl`, `turnr`, `outback`, `square` or `custom vx vy vyaw s`, turns closed on the IMU heading), stands and waits for the end ticks. Given the four ticks measured in any floor frame it reports forward, left and turned from the tape, from the odometry's toe points (the model's toe is 34 mm ahead of the foot site) and from the odometry's trunk, and the error. Needs a terminal (`ssh -t`) and the pad left alone; recordings go to `/root/odom_test_*.json`, and `odom_test.py compare FILE ...` reports one later.

Simulation tests, `scripts/policy/sim/`, run from a microduck_rl checkout on the training host with microduck_rl's `scripts/dukki_eval.py` setup (training randomisation kept, pushes off):

- `walk_profile.py` runs the robot's walk test on 32 simulated robots and counts falls and which way they go, with switches for the task (the backlash model for gear play), a turn command, joint friction, kd, robotd's filters, an IMU pitch error and an ankle calibration error.
- `sitstand_sweep.sh` runs microduck_rl's `scripts/dukki_sitstand_eval.py` on a sit-stand checkpoint with and without gear play at set joint frictions (section 9).
- `stand_sweep.py` stands and walks 8 robots each with one change from training (delays, noise, friction, gains, calibration offsets, gear play) and reports how much the policy moves.
- `obs_dump.py`, `stand_specific.py` and `inair.py` were one-off comparisons (sections 5.1, 5.3 and 5.4).
- `standup_from_robot.py` places simulated robots in a pose recorded on the robot (`stuck_faceup_*.json`) and runs a stand-up checkpoint from it; `stuck-sweep.sh` runs it robot-like. `collision_check.py` lists what collides and what sinks into the floor in a pose, `lying_check.py` how the model lies face up and face down at home pose, and `expert-check.sh` runs the stand-up's behaviour-cloning teacher on its own (section 11). `lean_sim.py` is the ankle-lean test in desktop MuJoCo and compares `lean_test` recordings with the model (it needs no GPU and runs on the Mac); `lean_warp.py` runs it in training's simulator (section 12.1). `walk_profile.py` also takes a fixed IMU roll and hip yaw zero errors (section 12.2). `sweep_warp.py` runs microduck's `joint_sweep` in training's simulator with the trunk held in the air, each robot at a set multiple of the bench friction, and writes `joint_sweep`'s format for `sweep_summary.py` (section 12.2); it needs no GPU.

## 2. The robot's settings

| Setting | Value | Why |
|---|---|---|
| Walk policy | softJ 19492 from 12/12/2026 (section 16), with mapd's `odom_cal.forward_scale=0.9`; nohopF 18493 before it, on trial from 06/12/2026 (section 14.13); run D 15995 before that. Each also stands still | Run D, from 01/12/2026: trained from scratch with joint friction drawn around the robot's own; it answers small commands that mpush2 ignored (section 14.6). mpush2 12750 before it (gearplay 10000's recipe fine-tuned on soft ground with bigger pushes; section 13), gearplay 10000 before that (section 8) |
| Stand slot | stand-up softer 10750, for getting up only (`policy.stand_only_to_get_up = true`) | From 01/12/2026: run `2026-12-01_20-34-20_dukki-standup-softer-kp1-kdr`, gentle 10250 fine-tuned for a softer get-up (section 14.8). Gentle 10250 before it (run `2026-11-25_16-21-13_dukki-standup-gentle-kp1-kdr`); doing the standing too, that one shook after every stop on carpet (section 13) |
| kp | 1.0 N·m/rad (`bus.bridge_kp_per_gain = 0.005` × gain 200) | What the Dukki policies train at; robotd's default gave 2.0 |
| kd | 0.07 N·m·s/rad (`bus.bridge_kd`) | Standing went from restless to still (section 5.7); inside the 0.05 to 0.08 gearplay trained with |
| IMU median | off (`bus.bridge_imu_median = false`) | It made the IMU about 20 ms later than training allows; section 6 |
| Leg filter | 0.84 (`policy.legs_lowpass`) | With the walk policy standing: 0.8 and below shake after stopping on carpet, 0.85 sways fore and aft on a hard floor (section 13.6). 0.7 with 9250 and gearplay 10000 (section 5.6) |
| Head filter | 0.5 (`policy.head_lowpass`) | 0.6 made no difference |
| Action scale | 1.0; `voltage_adapt` off; `idle_head` off | As trained; voltage scaling cut the actions to 78% on 6S |
| Sit-stand policy | 9248, handing over to the walk policy 1.5 s into the rise (`policy.sitstand_rise_s`) | 7749 fell over backwards rising; section 9 |
| Other policy slots | `"none"`, but for the jump skill | The defaults are Pollen's alpha networks |
| Pad | `[pad_drive]`: forwards 0.3, backwards 0.2, sideways 0.2 m/s, turning 1.0 rad/s | Inside the walk policy's trained range; `compute-setup.md` section 5.8 |
| Limp-fall | on | Bench safety net |

## 3. Matching the robot to training, 21/11/2026

The first stands found several settings where robotd differed from the training environment: kp was 2.0 rather than 1.0, the action scale 0.9, battery-voltage scaling on (`7.4 / clamp(9.5)` scaled every action to 78% on the 6S pack), the idle look-around on (its head roll is past the trained range), and the battery constants were 2S. All were fixed (microduck `dukki` 27cdade and the robotd.toml above). Every policy input was then checked against the training layout by rebuilding it from the recording (`obs_replay.py`), and kp and kd against the servos' own torque reports: reported torque over position error gives 0.8 to 1.0 N·m/rad at a one-tick lag, and of the kd values tried, 0.05 explains the torque best. No unit errors.

Unfiltered, the walk policy stuck, jerked and ran away standing; the user caught it several times and once powered it off. robotd's target low-pass (legs 0.7, head 0.5), which Pollen uses at runtime on policies trained without it, steadied it. Pollen trained with the filter once (their microduck_rl 9cc8fc1a) and reverted it the next day; a Dukki walk policy trained with the leg filter (microduck_rl 03da4392) learned to stand still for every slow command, so the policies train unfiltered and the robot filters.

Not the cause of the runaway: servo gear play (0.2 to 0.8° per joint, measured with `scripts/joint_scope/play.py`, none outside the servos), loop timing (section 6), IMU mounting, or sole compliance (the gyro spikes were the user sliding the robot). Joint friction is: each joint broke free at 1.5 to 4.7 times the BAM bench fit's torque, where training randomised friction by only ±10%.

## 4. Choosing the walk policy

Every candidate was judged on the robot by a pushed 60 s stand. Simulation's metrics favoured the calmer policies each time, and each time the robot disagreed.

| Policy (microduck_rl run, checkpoint) | Trained with | On the robot |
|---|---|---|
| 8500 (`dukki-walk-headroll15`) | friction ±10% | Ran away unfiltered |
| 9250 (`dukki-walk-friction`, 43081b3a) | per-joint friction 1 to 3 times the bench fit | With the filters and the IMU median on: 0 falls in three pushed stands, worst tilt 15 to 16° |
| 9500 (`dukki-walk-robust`, 827a9112) | + encoder offsets ±2°, kp spread ±15% | Calmer standing, fell backwards under pushes |
| 10249 (`dukki-walk-lownoise`) | + action std 0.05, no entropy bonus | Fell backwards under pushes |
| 10000 (`dukki-walk-lownoise-nospread`, dbbbb194) | low noise, no offsets or kp spread | Calmest quiet stand, fell backwards under pushes (worst 93°) |
| 10750 (`dukki-walk-slowwalk2`, 371d60d9) | friction 1 to 5 times, fine speed reward, slow-walk commands, action-rate penalty halved | Three backward falls in a pushed stand, three times as twitchy (section 7) |
| 10000 (`dukki-walk-gearplay`) | gear play, friction 1 to 3 → 1 to 4 times, kd 0.05 to 0.08, fine speed and yaw rewards, slow-walk and turn-in-place commands | Walks straight and backwards, turns, pushes as 9250; runs on the robot (section 8) |

Calmer training cost push recovery on the robot every time. Push recovery decides; a calm quiet stand only breaks ties.

## 5. Why the robot is restless and the simulation is not

Standing on the desk, 9250 kept making corrections the simulation never does. From a recording on 22/11 against 8 simulated stands:

| | Robot | Simulation |
|---|---|---|
| Action change per tick (legs) | 0.085 to 0.09 | 0.007 (0.000 without sensor noise) |
| Joint angle spread | 0.03 to 0.15 rad | 0.003 rad |
| Gyro spread | 0.5 to 1.1 rad/s | 0.018 rad/s |

No input group drives it alone: holding any one of gyro, gravity, joint positions, joint velocities or the last action at its mean in a replay cuts the action change by only 10 to 30%. The whole loop of policy, servos and body keeps itself moving on the robot and settles in simulation.

### 5.1 Simulation sweep

9250 in simulation, one change from training at a time (`stand_sweep.py`):

| Change | Stand: action change, gyro spread | Walk 0.15 m/s |
|---|---|---|
| None | 0.007, 0.018 | normal |
| Servo command delay 15 to 30 ms (training: 5 to 10) | unchanged | slightly more sway |
| Every sensor one tick late | unchanged | normal |
| kp 0.6, kd 0, friction 3 to 5 times, foot friction 0.4, gear play, the servo's own speed reading | unchanged | kd 0: falls over and over; friction 3 to 5 and kp 0.6: more sway |
| Sensor noise ×4 | 0.030, 0.076 | normal |
| Encoder offsets ±5° / ±8° | 0.016, 0.084 / 0.044, 0.28 | normal |
| Command delay 40 to 50 ms | unchanged | 6 falls |
| Gyro and gravity 20 / 40 / 60 ms late | unchanged / unchanged / 1 fall | normal / more sway / 9 falls, action change 0.167 |

Only large encoder offsets make the simulated stand restless, and ±8° gives half the robot's motion. Nothing reproduces it.

### 5.2 Calibration

`scripts/joint_scope/flatfeet.py` checks the leg calibration with the robot limp and both soles pressed flat on a table: each sole's down, carried through its leg's joints with the MJCF's kinematics, must agree with the other's and with the IMU's. The soles are the bottom faces of the foot collision meshes, flat to 0.3° in the home pose; the MJCF's `*_foot` sites are rolled about 5° from them and must not be used. Over five readings in different crouches and leans:

| | Mean ± spread |
|---|---|
| Left against right, pitch | −0.3 ± 2.2° |
| Left against right, roll | +1.3 ± 0.9° |
| Both feet against the IMU, pitch | −3.7 ± 2.1° |
| Both feet against the IMU, roll | +3.8 ± 1.4° |

The legs agree with each other to within the readings' spread. The IMU and the legs disagree by about 5° in the same way for both feet: either the IMU mount (section 12 of `hardware.md`) or a common error in the jig's zeros. Set exactly in simulation (left hip roll ±3.4°, IMU pitch ±5°, combined), these errors do not disturb the stand or the walk, and training already randomises the IMU mount by up to 6°.

### 5.3 Rotor position against the output encoder

The policy and the servo's own position loop both use the rotor-derived multi-turn position; the output encoder is read only at power-up, to seed it, and by robotd to pick the joint's turn. Read limp, at zero current:

| | Encoder minus rotor |
|---|---|
| Straight after power-up | within ±0.75° on every joint |
| After 25 minutes of stands | up to 3.1° (left hip roll −3.1°, right knee +2.8°, neck pitch +2.4°) |
| After one walk | changed by up to ±2.5° either way (left hip roll −3.1° to −0.9°, right knee +2.8° to +0.3°) |

It wanders rather than growing, and does not track the restlessness. Which of the two is right after use is still open: pressing joints against their hard stops at power-up and after a session would tell. Unitree's own deployment example feeds the J288's policy the output encoder (section 10); `j288-testing.md` section 17 found the output encoder shifts by 0.6 to 1.4° with held torque, which the rotor does not.

### 5.4 In the air, and on other surfaces

Held by the trunk with the feet off the table (pick-up detection off for the test), the policy was dead still for 15 s: action change 0.001, no joint moved more than 0.3°, the targets 1 to 3.7° from the joints and the joints not breaking free. The restlessness needs the feet on the ground.

After a power cycle the robot stood dead still on the bare desk and on a grippy mat, braced as the simulation braces: both hip rolls pushing their feet towards the centreline 8 to 12° past where they sit (friction under the soles holds them), the knees 6 to 9° off target under the weight. Taps on the back of the head swayed it up to 10° and it was still again within 1 to 2 s on both surfaces. The surface made no difference.

### 5.5 Which way it falls

Every fall of every policy with the IMU median on was backwards: under pushes, in walks and in stands. The simulation's falls have no preferred direction. After the median came off (section 6), the first fall was forwards.

### 5.6 The leg filter decides the standing state

Unpushed 60 s stands, 9250, back to back in one session so the drift, temperatures and battery were the same:

| Legs / head | Restless seconds | Falls |
|---|---|---|
| 0.85 / 0.6 | about 48 of 60 | 0 |
| 0.85 / 0.5 | 56 of 59 | 1 |
| 0.7 / 0.5 | 3 of 60 (settling after the ramp) | 0 |

With the morning's three still stands at 0.7, the leg filter decides whether the robot stands still or keeps itself moving. 0.85 passes 10 to 20% more of the 5 to 11 Hz motion than 0.7, and that is enough: the robot's balance loop has little margin at those frequencies, and the simulation's has plenty (it stands still even unfiltered).

The filter costs walking under friction. 9250 on the walk test in simulation, head at 0.5:

| Leg filter | Falls of 32 at 1 to 3 times friction | at 3 to 5 times |
|---|---|---|
| 1.0 (none) | 0 | 7 |
| 0.85 | 0 | 4 |
| 0.7 | 0 | 8 |
| 0.5 | 0 | 23 |
| 0.35 | 1 | 28 |

### 5.7 kd

kd 0.07 in place of the trained 0.05, with the IMU median off and legs 0.7:

| | kd 0.05 | kd 0.07 |
|---|---|---|
| Unpushed stand | restless for the first 20 s, then still | still all 60 s (0 restless seconds) |
| Pushed stand | 1 fall (forwards, at the end, after hard pushes) | 2 falls (backwards, early), then a second run with 0 falls, worst 16.6° |
| Walk test | finished, worst tilt 14.9°, restless before and after | finished, worst 10.8°, still before and straight after |

In simulation more kd does nothing at normal friction and costs walks at high friction (falls of 32 at 3 to 5 times: kd 0.05 15, 0.07 19, 0.10 23, with robotd's filters), and the legs move more slowly (joint speed 1.95, 1.53 and 1.16 rad/s walking). On the robot 0.07 is the best setting found.

### 5.8 Body motion ahead of the joints

With both feet planted, the trunk's pitch rate is the sum of each leg's pitch joint rates. In the restless stands the gyro's pitch rate leads that sum, taken from the rotor positions, by about 34 ms (correlation 0.6 to 0.7, five recordings). A rigid robot cannot do that. Something lets the body move before the servos register it: gear play under load, the frame flexing, or the soles. The simulation's backlash variant did not reproduce the restlessness, so its play is not that something. Measuring where the give is (push the trunk with the servos holding home and compare gyro, rotor and output encoder) is the next step (section 15). Section 8 found that the backlash model, with more friction, does reproduce the backward falls, and that training with it fixed walking backwards on the robot.

## 6. Timing and the IMU median

robotd's tick, from its own timestamps over about 10,000 ticks on 22/11: 20.0 ms, 1% at or under 19.1 ms and 1% at or over 20.9 ms, the longest 21.3 ms, no missed ticks and no repeated frames.

Since microduck `dukki` 532a4e29 robotd publishes each tick's latencies in `robot.state`'s `loop.timing`. With the policy running:

| | Median | 95% under | Worst |
|---|---|---|---|
| Oldest servo reading when the bridge built the sample | 1.1 ms | 1.4 ms | 2.7 ms |
| IMU block's age then | 5.0 ms | 8.0 ms | 10.6 ms |
| Sample request to answer | 3.5 ms | 4.6 ms | 7.0 ms |
| robotd, sample in hand to command written (inference included) | 1.0 ms | 1.2 ms | 2.1 ms |

With the bridge's 2.8 ms from command to servo (`hardware.md` section 5.5) a servo acts on a reading about 6 to 8 ms old, inside the 5 to 10 ms training models. The joint velocities, the bridge's position difference over about 15 ms, lag the true rate by 5.6 ms; training's difference over one 20 ms tick lags by 10.

The IMU did not fit. robotd ran the gyro and gravity through a median of the last three ticks, Pollen's spike rejection, which holds a smoothly changing reading back by about one tick. With the block's age and the chip's own filtering the policy saw body motion about 25 to 30 ms late, past the 0 to 20 ms training randomises, and the policy is sensitive to IMU lag (section 5.1: 40 ms sways, 60 ms falls). Four recordings with the median off showed no wild blocks for it to reject: the bridge checksums every frame and robotd counts stale blocks. The jumps it would have clipped are real fast motion, during the jitter and at foot strikes. About 9% of the gyro's motion is above 15 Hz without the median (3% with it), vibration faster than the loop aliasing into it.

`bus.bridge_imu_median = false` (microduck 532a4e29) turns it off:

| Legs 0.85, unpushed | Median on | Median off |
|---|---|---|
| Restless seconds | 59 of 60 | 29 of 60, including 10 s after a tap |
| Falls | 1 | 0 |

The walk test with the median off, legs 0.7, kd 0.05, was the first to finish: 6 s at 0.15 m/s and the slow-down, worst tilt 14.9°, the trunk staying slightly forward throughout where every earlier walk drifted back and fell backwards. In a pushed stand it recovered from harder pushes than before; its one fall, at the end, was forwards.

With the median off the robot's IMU delay is about 5 to 15 ms, inside training's range, so this needs no retraining. Averaging the IMU's 120 Hz samples over each tick on the bridge would remove the aliasing for about 5 to 8 ms of lag, if it turns out to matter.

## 7. Walking and friction

Walk tests on the robot, 9250, 0.15 m/s:

| Settings | Result |
|---|---|
| Legs 0.7, median on, late in a long session (already restless standing) | Fell backwards about 2 s into the walk |
| Legs 0.7, median on, fresh after a power cycle | Walked the 6 s, fell backwards in the slow-down |
| Legs 0.85, median on | Fell backwards 3.5 s in |
| Legs 0.7, median off, kd 0.05 | Finished, worst tilt 14.9° |
| Legs 0.7, median off, kd 0.07 | Finished, worst tilt 10.8°, about 0.7 m in a straight line |

0.7 m over the 7 s of commanded walking is about 0.1 m/s for the 0.15 asked, as in simulation (0.103 m/s). robotd's odometry reported 0.87 m backwards for that walk and is wrong for Dukki.

In simulation 9250 falls in the walk test only when the joint friction is above what it trained with: none of 32 at 1 to 3 times the bench fit, 4 to 8 at 3 to 5 times, 23 at 4 to 6 times, mostly at the end of the walk and in the slow-down, as on the robot. An IMU pitch error of ±4° changes nothing.

Fine-tunes from 9250 to handle the higher friction (switches in microduck_rl `dukki-j288` 371d60d9, `tasks/dukki.py` item 8; runs on the training host):

| Run | Changes | Result in simulation |
|---|---|---|
| `dukki-walk-friction5` | friction 1 to 5 times from the start | Stopped walking at every command by 250 iterations |
| `dukki-walk-slowwalk` | friction 1 to 5 times (meant to ramp from 1 to 3 over 1000 iterations; see below), a fine speed reward (weight 1), 20% slow-walk commands | Stopped walking by 9750 |
| `dukki-walk-slowwalk2` | friction 1 to 5 times (the same), fine speed reward weight 2, 50% slow-walk commands at 0.1 to 0.3 m/s, action-rate penalty −0.5 in place of −1.0 | Walks slowly (0.13 to 0.16 m/s for 0.15) and backwards, no falls of 32 at 3 to 5 times friction, 1 at 4 to 6 times; stopped turning in place and veers 0.1 to 0.3 rad/s |

Why the first two stopped: the stock speed reward scores the instantaneous speed with a std of 0.32 m/s, and a stepping body's speed swings within each stride by about as much as a slow command, so at 0.15 m/s standing still keeps 80% of the reward and so does 9250's walk. Higher friction makes stepping dearer through the action-rate penalty, the largest cost of walking, and the policy stops. The fine reward scores the speed error averaged over 1 s with std 0.1, so a slow walk earns well above standing; Pollen fixed their turning dead zone the same way, with a fine yaw term added beside the stock one (their microduck_rl 4048a3ea). Even then it stopped until the action-rate penalty was halved.

The friction ramp in the slowwalk runs did not ramp. The env resets, and so runs the curriculum, before the runner loads the checkpoint and restores the step counter; the ramp took its start from the counter at 0, saw it jump to the checkpoint's step, and sat at its end range from the first iteration (the logs show `Curriculum/randomize_joint_friction_ramp` at 5.0 throughout). All three runs therefore trained at 1 to 5 times friction from the start. Fixed in microduck_rl: a jump in the counter between calls now restarts the ramp.

The original friction run was already drifting to standing at 1 to 3 times friction: 9250 walks 0.094 m/s at the 0.15 command, its 10000 0.046 and 10750 0.013. 9250 is a point on that slope.

slowwalk2's 10750 fell three times, backwards, in a pushed stand on the robot, with an action change of 0.2 to 0.56 a tick against 9250's 0.05 to 0.18. In simulation it is 30% twitchier than 9250 and spends 21% of its walking time with a joint above 18.6 rad/s, the fastest speed in the J288 bench identification, against 17%. Halving the action-rate penalty cost more on the robot than friction did. Keep it at −1.0.

What carried over from Pollen's microduck_rl (`develop` and branches to 10/11/2026): the fine yaw term and a turn-in-place command bucket for dead zones; their policies also walk slowly (0.2 m/s commanded, 0.09 achieved) and one would not start from standing at 0.2; their servo model's command delay (15 to 30 ms) is part of what the policy expects, and a test harness without it stood still; and they train on rough terrain with gear play, where these runs used flat ground without it.

## 8. Gear play, and the policy the robot runs now

The wrap-up tests of 9250 on the robot, with the current settings, 22/11/2026:

| Test | 9250 |
|---|---|
| Turn in place 0.5 rad/s | Did not move at all |
| Turn in place 1.0 rad/s | On the spot, 264° in 6 s (0.77 rad/s; simulation 0.96) |
| Forwards 0.3 m/s | Steady, worst tilt 12°, veered left about 0.28 rad/s |
| Sideways 0.2 m/s | Steady, turned left about 0.25 rad/s |
| Backwards 0.2 m/s | Fell backwards within 1 to 2 s, twice |
| Pushed stands at kd 0.07 | 2, 0 and 2 falls, all backwards |

On the polyurethane soles, fitted in place of the TPU ones the same evening, 9250 walked forwards at 0.15 m/s in a circle to the left, 177 to 265° in 6 s over three walks, its hip yaws lopsided by 6 to 8° (sum of left and right) where the TPU walks were balanced. The grippy soles hold each foot, so every twist at a hip turns the body; the TPU let the feet slip straight. A pushed stand on them fell once, backwards.

Two suspects for the backward falls did not hold up:

- The centre of mass. `scripts/policy/com_check.py` takes the torques the ankles hold in 27 still stances (kp times target minus position) and compares them with what the model, posed as the robot stood, needs. The real centre of mass is 5.1 mm (spread 2.7) behind the model's with the trunk's tilt from the IMU, or about 3 mm ahead with the tilt the legs give (section 5.2). Training randomises the trunk's centre of mass by ±15 mm, but that is the trunk body's own (310 g of 1,154 g), with ±10 mm on each head body: the whole robot's moves fore and aft by 2.7 mm typically (standard deviation) and 7.2 mm at most. 5.1 mm behind is further back than 98% of trained robots, so this suspect was dismissed too quickly (corrected 23/11/2026). The model's centre of mass at home is 10.6 mm ahead of the end of the soles' flat face and 30 mm behind the toe edge, so the backward margin is the small one. The ankle-lean test (section 12.1) then found the centre of mass where the model has it, to about 0.5 mm, and training's gear-play model leaning and tipping as the robot does.
- The ankles' zeros. A mirrored ±4° error on both ankles, about the IMU-against-legs disagreement, in simulation: no falls forwards or backwards.

Gear play and high friction together do reproduce it. 9250 in the walk test (`sim/walk_profile.py`) at the robot's settings (kd 0.07, robotd's filters), falls of 32:

| Model | Friction | Standing | Forwards 0.15 | Forwards 0.3 | Backwards 0.2 |
|---|---|---|---|---|---|
| No play | 1 to 3 times | 0 | 0 | 0 | 0 |
| No play | 3 to 5 times | 0 | 4 to 8 | | 4 |
| Backlash model (±1° hinge after each servo) | 1 to 3 times | | | | 0 |
| Backlash model | 3 to 5 times | 9 to 13 | 18 to 22 | 32 | 21 |

With both, most falls lean backwards and many come in the first second or two, as the robot settles from the start pose, like the robot after homing. Both are on the robot: friction 1.5 to 4.7 times the bench fit, and more give than the 0.2 to 0.8° inside each servo (section 5.8). The policies had trained without play and at 1 to 3 times friction. The backlash model's ±1° (2° in all) was set for the XL330 and is more than the J288's own play; it may stand in for the other give.

Two fine-tunes from 9250 on the backlash task, `Mjlab-Velocity-Flat-Backlash-Dukki`, both with friction ramping 1 to 3 → 1 to 4 times over 1000 iterations (the ramp fixed; section 7) and each joint's kd drawn in 0.05 to 0.08 per episode (`DUKKI_KD_RANGE`):

| Run | Also | Result |
|---|---|---|
| `dukki-walk-backlash` | nothing else | Falls in the gear-play test fell 60 to 80% (11249: 4, 6, 6, 4 of 32), but it stopped walking slowly by 9750 and stopped walking at all by 11249 |
| `dukki-walk-gearplay` | fine speed reward (weight 2, std 0.1 m/s), fine yaw-rate reward (`DUKKI_FINE_ANG_VEL`, weight 1.5, std 0.3 rad/s), 30% slow straight walking at 0.1 to 0.3 m/s, 20% turning in place from 0.2 rad/s (`DUKKI_TURN_IN_PLACE`) | Kept walking at every speed; 10000 walks 0.10 m/s at the 0.15 command, 0.29 at 0.3, 0.14 backwards at 0.2, and turns 1.00 rad/s at 1.0. Turning in place stopped from 10250 as friction neared 4 times, and slow walking faded by 11000 |

Gearplay 10000 in the gear-play test: 5, 10, 25 and 22 falls of 32 (standing, forwards 0.15, 0.3, backwards), against 9250's 9 to 12, 18 to 22, 32 and 21. On the robot it did better than that suggests:

| On the robot, polyurethane soles | 9250 | Gearplay 10000 |
|---|---|---|
| Forwards 0.15 m/s | Circles left, 177 to 265° in 6 s | Nearly straight, 26° right; hip yaw sum −1.7° |
| Backwards 0.2 m/s | Falls within 1 to 2 s | Walks, trunk level, no falls, still at once after |
| Turn in place 1.0 rad/s | 264° in 6 s (0.77 rad/s, TPU soles) | 387° (1.13 rad/s), worst tilt 6.3° |
| Forwards 0.3 m/s | Veered left 0.28 rad/s (TPU soles) | Steady, worst tilt 13.6°, 31° right over the walk |
| Pushed stand, kd 0.07 | 1 fall (2, 0, 2 on TPU) | 1 fall, backwards, early, then recovered every push |
| Action change walking | about 0.14 a tick | about 0.10 |

The robot runs gearplay 10000 since (`scripts/policy/robotd.toml`; the 9250 configuration is on the robot as `/etc/robot/robotd.toml.9250`). robotd clamps more of its targets at the stops than 9250's, mostly neck pitch (its upper stop, +34° real) and left hip roll; training clips its targets the same way.

The trade-off the two runs show: with sticky, gappy joints the policy can be steady by moving less, or keep moving and stay exposed. The anti-standing rewards held it in the middle until friction neared 4 times. Turning in place is the first thing it drops: at a 1.0 rad/s command a tight yaw reward pays standing still and turning badly about the same.

The walking wrap-up of gearplay 10000, polyurethane soles, the same evening:

| Command | On the robot | Simulation, 1 to 3 times friction |
|---|---|---|
| Turn in place 0.5 and 0.6 rad/s | No motion at all | 0.01 rad/s at 0.5 |
| Turn in place 0.7 rad/s | 0.60 rad/s | |
| Turn in place 0.75 rad/s | 0.78 rad/s | 0.22 rad/s |
| Turn in place 1.0 rad/s | 1.13 rad/s | 0.75 rad/s |
| Forwards 0.15 m/s turning 0.3 rad/s | 0.21 rad/s, 73° over the walk | |
| Forwards 0.15 m/s turning 0.6 rad/s | 0.72 rad/s, 248° | |
| Sideways 0.2 m/s | Steady, 29° left over the walk (9250: 58°) | |
| Pushed stand | 1 fall, backwards, at 12.5 s, then recovered every push | |

Turning in place has a dead zone below about 0.6 to 0.7 rad/s, the policy's own (the simulation shows it too, and a little wider); walking, it turns at any rate. 0.7 rad/s is slow enough for turning on the spot, so the dead zone stays, and `[pad_drive]` in `robotd.toml` maps the right stick to ±1.0 rad/s. The pushes the robot does not recover from are hard sideways ones: they spin it 30 to 90° and it then falls backwards. Left for later.

## 9. Sit-stand

Dukki's sit-stand policy runs in robotd's `sitstand` slot, which takes a posture flag: sit, or stand. Since 22/11/2026 it is driven from a PS4 controller through `padd` (Cross toggles sit and stand; `compute-setup.md` section 5.8). robotd runs the rise on the sit-stand network for `policy.sitstand_rise_s` and then hands over to the walk policy. The default 1.0 s is for Pollen's alpha network; Dukki's runs at 1.5 s (microduck `dukki` da3e241a made the time a setting). Recorded with `record.py` and summarised with `sitstand_summary.py`.

| Policy, robotd | Sits | Rises |
|---|---|---|
| 7749 (run `*_dukki-sitstand-stops-kp1-kd0p05`), legs 0.7 | 4 of 4, smooth, settled in about 2 s | 0 of 3: leant forward 10° and started up, then about 0.3 s in its targets swung to ±3 to 5 rad and it threw itself over backwards, 100 to 120° of tilt at about 8 rad/s |
| 7749, leg filter off | 1 of 1 | 1 of 1, but violently: about 10 rad/s, too fast for the trunk IMU's gravity estimate (it read the robot as upside down, and robotd called a fall that did not happen) |
| 9248 (below), legs 0.7 | 8 of 8, pitch within +2 to +18°, settled in 1 to 4 s | 8 of 8, no falls; pitch −19 to +9° on the first, +1 to +14° after; peak body rate 5 to 8 rad/s |

7749 was trained before the walk's friction and gear-play findings. In simulation, at the robot's kd 0.07, pushes off, its rise from seated stands or fails on joint friction, with or without gear play (`sim/sitstand_sweep.sh`; reached of about 700):

| Model, friction | 7749 sit from standing | 7749 stand from seated | 9248 sit from standing | 9248 stand from seated |
|---|---|---|---|---|
| No play, 1 times | 99.9% | 94% | 36% | 99% |
| No play, 3 to 5 times | 57% | 5.5% | 19% | 6.6% |
| Backlash model, 1 times | 99.5% | 98% | 78% | 100% |
| Backlash model, 2 times | 92% | 91% | 55% | 99.7% |
| Backlash model, 3 times | 61% | 12% | 25% | 88% |

The failures above 3 times end with the head on the ground, like the robot's. 9248 is 7749 fine-tuned the way the walk was: `Mjlab-SitStand-Flat-Backlash-Dukki` (microduck_rl 34b9e7b4), friction ramping 1 to 3 → 1 to 4 times over 1000 iterations, kd 0.05 to 0.08, action noise 0.05 and no entropy, 1500 iterations (run `2026-11-22_18-31-58_dukki-sitstand-gearplay-kp1-kdr`). It rises at friction where 7749 cannot, and on the robot it is the first sit-stand that works. Its sitting from standing scores worse in simulation (25 to 78% against 61 to 99.9%), but on the robot it sat every time.

The leg filter is part of it: unfiltered, 7749 rose instead of falling backwards, and the 0.7 filter's lag is something the fine-tune's extra friction may have stood in for. The robot keeps the filter at 0.7 and runs 9248 (`scripts/policy/robotd.toml`; 7749 is still installed).

9248 is a working fallback, not the finished article: a peak of 5 to 8 rad/s is a quick, jerky rise. The next step is a softer one.

## 10. Unitree's reinforcement-learning deployment example

Unitree published a deployment example for a small biped with 14 J288 or S288 servos and the LSM6DSV16X (support site, "Multi-Motor Reinforcement Learning Deployment Example", 16/10/2026). Its policy contract is the same 61 inputs as robotd's, and its code says it was ported from robotd (it carries "the original robotd control.rs target filter", off by default).

- For the J288 the policy's joint positions are the output encoder, the joint velocities the servo's own speed reading; the rotor position is a diagnostic option. Targets still go through the rotor position, aligned to the output encoder once, at the first command. For the S288 it is the reverse: rotor positions, and the output encoder for calibration, diagnostics and protection only.
- The S288 policies were trained with BAM's M1 model (gain profile `s288_m1_bam`, contract `rigid_rotor_pd_m1`). The J288 training code is not public.
- Calibration holds each joint by hand at the model's zero and reads the output encoder, with a direction test per servo. The IMU's gyro bias is averaged at startup; its mount is configured, not measured.
- Deployment limits target changes to 7 rad/s, ramps into the policy over 8 to 12 s, and offers a friction feed-forward (a torque in the direction of intended motion, a tanh step of up to 0.2 N·m, off until identified), which cancels friction on the robot rather than training around it.

## 11. Getting up after a fall, 23/11/2026

The stand-up policy (microduck_rl `Mjlab-StandUp-Flat-Backlash-Dukki-Distill`) runs in robotd's `stand` slot, which robotd also uses for standing still whenever the speed command is near zero, and which `limp_fall` hands a fallen robot to once it has landed and been posed. `standing_gain_ratio = 1.0` keeps it at the gain it trained at (`scripts/policy/robotd.toml`). Tests are `stand_test.py N keep` with the robot lying down (robotd ramps the joints to home where it lies, then the policy has it; `keep` leaves the policy running at the end, because disabling ramps to robotd's home pose, which does not hold Dukki up), and `fall_cycles.py`, which drops a standing robot limp and lets it get up again.

### 11.1 The stand-up with gear play, 7499

Stand-up stops 6000 fine-tuned with the walk's recipe (gear play, friction 1 to 3 times ramping to 1 to 4, kd 0.05 to 0.08, no calibration spread), run `2026-11-23_10-09-23_dukki-standup-gearplay-kp1-kdr`. In robot-like simulation 7499 got up 94.5, 79 and 95% of the time from face down, face up and sitting with each joint at 1 to 4 times friction (6000: 93, 68 and 84%). On the robot face down worked 2 of 2. Face up failed 2 of 2 the same way: one roll attempt, then dead still on its back, rolled about 33° onto its left side, with the left hip roll at its stop and the head turned 70°. The inputs were right: the recorded observations replayed through the ONNX matched robotd's actions to 0.0005 rad.

### 11.2 The thighs went through the floor

The stand-up and sit-stand models (the groundcontact MJCF and its backlash twin) collided only the parts Pollen's Onshape export gave collision geoms: the soles, `hip_l`, the lower legs, the head shells and jaw, and a box for the battery. The trunk shells, thighs, the feet above the soles, the hip and neck brackets and the J288 housings outside the head passed through the floor. In the robot's stuck pose the simulated left thigh sank 25 mm into the floor and the robot rolled on to 70° and got up; on the robot that thigh props it at 34°. microduck_rl now gives those parts collision twins of their meshes (`dukki_constants.add_body_contact`, `DUKKI_BODY_CONTACT=0` reverts), with three body pairs excluded where the hulls overlap in ordinary poses. With it the simulated robot holds the robot's stuck pose (gravity −0.83, +0.55, +0.03 against the robot's −0.83, +0.56, 0.00) and 7499 gets up from it 0 to 9% of the time, many frozen like the robot. From a plain face-up start 7499 fell from 79% to 16% (1 to 4 times friction). Face down at home pose matches the robot; face up the simulated robot lies flat where the real one reads about 13° more upright, not yet explained. Tools: `sim/standup_from_robot.py` (any recorded pose in simulation), `sim/collision_check.py`, `sim/lying_check.py`, `sim/stuck-sweep.sh`.

### 11.3 The expert was the obstacle

The stand-up learns partly by copying Pollen's `alpha_stand` on frames tilted more than 20°, added on 23/10/2026 to get past a head-propped trap. `alpha_stand` learnt its face-up roll on the same thigh-less model: on the corrected one it gets up 10.5% of the time from face up (gear play, 1 to 4 times; 60.5% on the old model), face down unchanged at 95% (`sim/expert-check.sh`). A fine-tune of 7499 on the corrected model with the copying still on reached only 27% face up (8500). With the copying off (`DUKKI_STAND_EXPERT_COEF=0`) and half the starts face up (`DUKKI_STANDUP_MIX=0.10,0.15,0.25,0.50`), 250 iterations later it got up from every start, run `2026-11-23_16-32-59_dukki-standup-nobc-kp1-kdr`:

| Checkpoint, robot-like, gear play | Face down, 1 to 4 times | Face up, 1 to 4 times | Sitting, 1 to 4 times | Stays up at 3 times |
|---|---|---|---|---|
| 8500 (expert on) | 95 / 93% | 27 / 26% | 91 / 87% | 57 to 74% |
| 9250 (expert off) | 100 / 98% | 100 / 99% | 100 / 99% | 89.5 to 90% |

Got up / stays up. 9250 was best of the run (9750 and 9999 no better) and is in the `stand` slot. Its face-up roll whips the head, spins the trunk onto its front and stands in about 0.5 s, peaking at 14 to 17 rad/s, past the trunk gyro's old ±500 dps range (about 10 rad/s), so the gyro went to ±2000 dps (`hardware.md` section 6.1, bridge protocol 3).

### 11.4 9250 on the robot

| Surface | Get-ups | Clean | Shook or fell backwards after rising |
|---|---|---|---|
| Hard floor | 3 (face up, side, face down) | 3 | 0 |
| Carpet | 8 | 4 | 4 |

Every rise worked: face down in 0.28 to 0.36 s, face up in 0.56 to 0.68 s, from its side in 0.58 s, peaking at 7 to 15 rad/s. The gravity estimate followed the gyro through the rolls (frame-to-frame error 0.01 to 0.09 at 10 to 14 rad/s) and robotd called no false falls. A clean rise is dead still within a second (leg targets change 0.0004 rad a tick, under a third of what 7499 drew in the hip rolls). On carpet half the rises were followed by a shake, the trunk twisting at 3 to 9 rad/s each way and the leg targets changing 0.2 to 0.3 rad a tick; two of those fell backwards about half a second after rising, and `limp_fall` and a second rise recovered them. The carpet's pile lets the feet sink and twist, which training's hard floor never does. Twice `limp_fall` cut a recovery short: once at 26° of a slow backward lean the policy might have caught (training keeps control to 70°), and once in the middle of a roll, when the fall verdict cleared for a moment. Stuck on its side once was the robot against a wall.

## 12. Where the weight sits, and left against right, 23 to 24/11/2026

### 12.1 The ankle-lean test

No policy: the servos hold home at kp 4 N·m/rad and both ankles turn at 1°/s until the robot tips over its heels, then over its toes (microduck `duck-control/examples/lean_test.rs`, robotd stopped; `sim/lean_sim.py` and `sim/lean_warp.py` run it in desktop MuJoCo and in training's MuJoCo Warp; recordings in `scratch/lean/`). At the policy's 1 to 2 N·m/rad the legs give and the model buckles before the soles' edge, so the test is stiffer on purpose. Two runs each way, the robot turned round between them. Ankle readings, deg:

| | Settled lean (IMU) | Tips backwards at | Tips forwards at |
|---|---|---|---|
| Robot | −1.2 to +0.3 | −0.5 to −0.9 | about +9, after a 4° roll at +3.5 |
| Training's simulator, `Velocity-Flat-Dukki` | 0.0 | −2.1 | +12.2 |
| Training's simulator, `Velocity-Flat-Backlash-Dukki` | −2.4 | −1.1 | +8.4 (most +9 to +9.7), after the same roll |
| Desktop MuJoCo, flat boxes under the soles | +0.3 | −4.9 | +13.2 |

The forward roll comes as the ankle torque passes through zero: the gear play changing sides (no loose screws were found, and the soles are flat). Training's gear-play model matches the robot, with the centre of mass where the model has it (the forward fall puts it within 0.5 mm, give or take 2.3 mm for each degree of IMU error) and no IMU correction: the 1° the IMU reads behind the legs, standing, is the play held to one side. The sole meshes round off at the heel (0.15 mm up 5 mm in from the face's end), and training's simulator stands on them as the robot does, as if the heel were about 5 mm shorter than a flat face; desktop MuJoCo instead rocks on the meshes' deepest vertices, which is why `lean_sim.py` uses flat boxes, and why its figures are not the robot's. So the static model is right, and the policies the robot runs (walk gearplay 10000, sit-stand 9248, stand-up 9250) all trained on the gear-play model: the backward margin is that small on the robot and in their training alike, and the backward falls and the carpet need another explanation.

### 12.2 Turning on the spot, left against right

With the pad's daemon stopped, `walk_test.py` sent exactly mirrored commands (gearplay 10000, robot settings of section 2, hard floor). Turn rates, rad/s:

| | Left | Right |
|---|---|---|
| On the spot, ±1.0 (two runs each, the order swapped) | +1.14, +1.16 | −0.57, −0.58 |
| Walking 0.15 m/s, ±0.5 | +0.41 | −0.39 |
| Simulation, on the spot, ±1.0 (32 robots) | +0.71 | −0.68 |
| Simulation, walking 0.15 m/s, ±0.5 | +0.41 | −0.22 |
| On the spot after the left leg was rebuilt (24/11/2026) | +1.13 | −0.99 |

0.10 m/s with 0.5 rad/s is inside the policy's dead zone: robot and simulation both stand still. In simulation (`sim/walk_profile.py`, new switches `IMU_ROLL_DEG` and `HIP_YAW_BIAS_DEG`) neither a hip yaw zero error of 1.5 to 3° nor the 2.3° of roll the IMU reads standing reproduced the lopsided turn: the zeros moved it by up to 0.15 rad/s the wrong way, the roll by about a fifth of the gap the right way.

`joint_sweep` (microduck `duck-control/examples/joint_sweep.rs`, robotd stopped, robot held in the air, robotd's gains) swings a joint and then its mirror twin ±15° at 0.5 and 2 Hz; `scripts/policy/sweep_summary.py` compares the sides. The left hip yaw dragged when its toe turned outwards (negative): 0.05 to 0.074 N·m against about 0.015 the other way, rising past −5°, and it reached only −9 to −10° of a −15° target; the right was even (about 0.02 to 0.04 N·m). With the left leg taken off the hip yaw, and again with only its mount and bearing refitted, the left was even (0.019 / 0.016 N·m) and reached −13.8°: the servo was clean and the drag was in the leg assembly above the bearing. Rebuilt, the left matched the right (toe outwards 0.035 against 0.043 N·m, reach 12.1 against 11.4°) and right turns on the spot came up from −0.57 to −0.99 rad/s. At kp 1 a servo has no integral action, so a steady drag of 0.05 N·m costs about 3° of travel, and turning on the spot sits at the edge of the policy's dead zone, where that shortfall halved the right turns.

The ankles, knees and hip pitches swept even left to right (friction 0.015 to 0.025 N·m each; the knees and hip pitches resist lifting the hanging leg more than lowering it, the same on both sides). The hip rolls are not yet swept.

How the sweeps compare with training's friction (25/11/2026): `sweep_summary.py` also gives a fit-free friction loss, the motor's mean power over the cycles divided by the mean speed, and `sim/sweep_warp.py` runs the same sweep in training's simulator at known multiples of the bench fit. The robot's joints lose 0.016 to 0.029 N·m in the air (hip yaw, ankle, knee and hip pitch, both sides); the simulation loses 0.013 to 0.021 at 0.5 times the bench fit, 0.023 to 0.031 at 1 times and 0.034 to 0.043 at 1.5 times. The assembled joints, unloaded, are about 0.8 to 1.1 times the bench fit, at the bottom of training's 1 to 4 times range; friction under load is not measured. The robot's joints also lag the target by one more 20 ms tick than the simulation's, the order of the recording rather than the servos. Before the rebuild, the left hip yaw's mean loss was the same as the right's (0.023 N·m): its drag was a tight spot over part of the swing, not more friction overall.

## 13. Shaking after a stop, 26/11/2026

The robot walked well, but after it stopped its head, and often its whole body, shook left and right for seconds at a time, mostly on carpet. The robot then ran walk mpush2 12750 and, in the `stand` slot, stand-up gentle 10250, with legs 0.7, head 0.5 and kd 0.07. Each test was a few minutes of walking and stopping from the pad, recorded with `speed_record.py` and read with `stop_summary.py`. The measure here is the trunk's twist (yaw) rate, from 1 s after each stop: its median over half-second windows, and the share of half-seconds above 0.6 rad/s, called shaking.

### 13.1 What it was

The shake was the whole robot twisting on its feet at about 5.5 to 7 Hz, with the hip yaws still and the hip pitches, knees and ankles of the two legs scissoring against each other; the leg targets swung ±20 to 30° while the joints moved ±5 to 8°. It came after stopping on carpet. On a hard floor the robot wobbled for a second after a stop and then stood still. The idle look-around did not start it.

### 13.2 robotd's settings, on carpet

All with gentle 10250 doing the standing, as it then did (section 13.4):

| Setting (others: legs 0.7, head 0.5, kd 0.07) | Twist from 1 s, median rad/s | Shaking | Falls |
|---|---|---|---|
| Legs 0.6 | 2.36 | 100% | 1 |
| Legs 0.7 | 0.95 | 76% | 0 |
| Legs 0.85 (two runs) | 0.06, 0.09 | 36%, 33% | 0, 1 |
| Legs 1.0 | 0.10 | 36% | 1 |
| Legs 0.85, head 0.7 | 0.68 | 52% | 0 |
| Legs 0.85, head 0.2 | 0.05 | 26% | 0 |
| Legs 0.85, kd 0.10 | 1.61 | 58% | 9 |
| Legs 0.85, kd 0.05 | 0.17 | 40% | 2 |

The leg filter mattered most. The shake's frequency rose as the filter's lag fell, from about 5.5 Hz at 0.6 to 7 Hz at 1.0, which points to a loop between the policy and the legs rather than a resonance of the carpet. The head filter mattered less: a quicker head (0.7) was worse, a slower one (0.2) a little better. Servo damping was worse both ways from the 0.07 the policies were tuned on, against the idea that more damping inside the servo would calm the loop. On a hard floor at legs 0.85 the same setup stood still (0.04 rad/s, 0% shaking).

### 13.3 In simulation and training

Simulation did not shake. microduck_rl's `scripts/dukki_stillness_eval.py` stands, walks, stops and stands again, per floor group, with robotd's filters. Softer ground, lighter contact damping, extra delay, friction, a twisting hinge in each sole and more gear play left the simulated robot still after a stop, or made it fall. Only soft shear in the soles (two springy slides under each foot, microduck_rl `dukki_terrain.py` section 7) kept it twisting, and then without the robot's dependence on the filter. Three fine-tunes of mpush2 12750 tried to train the shake out:

| Fine-tune (microduck_rl) | Change | Outcome |
|---|---|---|
| Carpet, to 13500 | sole twist and shear on half the robots, robotd's filter drawn per episode (legs 0.6 to 1.0) | No stiller after a stop; turning on the spot fell from 0.51 to 0.19 rad/s at a 1.0 command |
| Feet squeeze, to 13500 | a penalty on the feet pushing against each other while standing (`DUKKI_FEET_SQUEEZE`) | The policy hardly squeezes (0.05 to 0.15 N, 1% of its weight): halved, nothing else changed |
| Stand gain, to 14000 | a penalty on how much the action changes for small sensor noise at zero command (`StandGainPPO`) | Weight 10 lost standing balance; weight 3 took 45% off the gain, and its 13500 went on the robot (section 13.4) |

### 13.4 The stand slot was doing the standing

robotd runs the `stand` slot whenever the command is below 0.05, so every stand in section 13.2 was gentle 10250, the stand-up policy, holding the robot still. The one early run with the slot off had the walk policy stand at legs 0.7, shook (82%), and hid this. With the slot off at legs 0.85, on carpet:

| Standing still | Twist from 1 s | Shaking | Stands of 5 s or more, twist 1 to 5 s after (rad/s) | Falls |
|---|---|---|---|---|
| Stand-up gentle 10250 | 0.09 | 33% | 0.09, 1.36, 2.0 | 1 |
| Walk stand-gain 13500 | 0.02 | 14% | 0.02 to 1.25 (6) | 2, sideways, from a shake that grew |
| Walk mpush2 12750 | 0.03 | 0% | 0.02 to 0.07 (7) | 0 |

The walk policy stands still where the stand-up policy shakes, and lowering its gain made it worse. Without the stand slot, though, the robot cannot get up after a fall.

### 13.5 The stand slot for getting up only

robotd's `policy.stand_only_to_get_up` (microduck `dukki` 5bcc2571) keeps the stand slot for getting up. The stand-up policy has the robot only when the policy takes it while it is not upright: a limp-fall hand-back, or Start with the robot on the floor. Once it has been upright and still for `safety.limp_fall_standup_resume_ms` (1 s), standing still goes to the walk policy. A robot already on its feet, at Start or after a bus hiccup, goes straight to the walk policy.

On carpet the walk policy then stood as with the slot off (1% shaking). Pushed over three times, the robot went limp, landed in 0.56 to 0.72 s, got up and was handed to the walk policy 2.1 to 2.8 s after the hand-back. The leg targets jump 5 to 8.5° in the tick of the handover, the walk policy's own standing pose, and the trunk barely moves (0.1 to 0.2 rad/s in the second after).

### 13.6 The leg filter with the walk policy standing

On the hard floor, the walk policy standing at legs 0.85 swayed fore and aft at about 2.3 Hz, all the time: its ankle targets swung ±7 to 10° and the ankles followed ±2 to 3°. At legs 0.8 on carpet it drifted its head back and opened its ankles over 1 to 3 s, with the head command at zero, and then the twisting shake began. With the walk policy standing and the stand slot for getting up only:

| Legs | Carpet: shaking from 1 s | Carpet: stands of 5 s or more, twist 1 to 5 s after (rad/s) | Hard floor: fore-aft rate from 2 s, median rad/s | Hard floor: seconds swaying (above 0.2) |
|---|---|---|---|---|
| 0.7 | 82% | | 0.01 | 0% |
| 0.8 | 28% | 0.27 to 1.27 (9) | 0.04 | 0% |
| 0.84 | 5% | 0.03 to 0.06 in 6 of 12; 0.10 to 0.82 in the rest, short bursts that die out | 0.02 | 0% |
| 0.85 | 0 to 1% | 0.02 to 0.09 | 0.51 | 100% |

0.84 is the setting that stands still on both floors. The window is narrow, so a change in the robot, the soles or the floor may need it moved, and a walk policy whose standing holds across a wider range of the filter would be better (section 15). The first second after a stop still wobbles, as it always has, and the few stops that kept shaking at 0.85 came after walking backwards.

## 14. Left against right: stiffer joints and a policy with a memory, 28 to 29/11/2026

The robot sidesteps left about twice as fast as right and veers right walking straight, about 0.1 rad/s; in simulation it does neither. Standing, each joint sits short of its target by its load divided by kp (the hip rolls by 13 to 15° at kp 1.0, 0.23 to 0.25 N·m), and the two legs differ by 2 to 3.5° on several joints. These tests asked whether stiffer joints, or a policy that can tell how its own joints are responding, would even it out. Neither did. Robot recordings are in `scratch/cmd_sweep/`, `scratch/cmd_sweep_kp2/` and `scratch/push_kp2/`; the training and evaluation scripts are on the training host under `runs/` (`kp-chain.sh`, `hist-chain.sh`, `friction-check.sh`).

### 14.1 The command sweep

`cmd_sweep.py` on mpush2 12750 with the robot's settings, in a 1 m clear space (28/11/2026). From standing it did not turn on the spot at all up to +0.8 rad/s left or −0.6 right; ±1.0 gave ±1.04. It did not sidestep below 0.15 m/s, and at 0.15 went 0.11 left against 0.05 right. Forward 0.05 and back 0.1 did nothing, +0.1 gave 0.13. Walking straight it veered right about 0.1 rad/s, and arcs at 0.15 m/s with ±0.4 rad/s turned +0.39 and −0.49. microduck_rl's `scripts/dukki_cmd_sweep.py` at the robot's friction (0.8 to 1.1 times the bench fit) found the same dead zones. Each sweep ends about 110° left of where it started, so the robot needs turning back between runs.

### 14.2 Stiffer joints

Three fine-tunes of mpush2 12750 on its recipe, 1500 iterations each, differing only in the gains: kp 1.0, 1.5 and 2.0 N·m/rad (kd 0.05, 0.07 and 0.08, each randomised around that), each evaluated at its own gains. At the last checkpoint (14249), in simulation:

- kp 1.5 halved the standing errors (hip roll −8.5° to −3.4°); kp 2 left about 3° on the hip rolls and almost none on the hip pitches.
- kp 2 answered small commands best at the robot's friction: a 0.4 rad/s turn on the spot started 58% of the time left and 83% right, back 0.1 m/s 50%, sideways −0.15 m/s every time, and a 1.0 rad/s turn at 1 to 3 times friction reached 0.86.
- But kp 2 also drifted left on its own (+0.11 rad/s at 0.15 m/s with even friction), turned +0.28 rad/s while sidestepping right, turned right more slowly than left at ±1.0 (−0.81), and fell 13 times in 32 walking backwards at 3 to 5 times friction, against 6 or 7 at kp 1.
- With the right leg at 2 or 3 times friction, which reproduces the robot's standing posture and its right veer (section 14.4), no gain reduced the veer, and kp 1.5 veered more (−0.15 and −0.23 rad/s against −0.03).

kp 2 14249 on the robot (exported as `policies/dukki_walk_gain_kp2_14249.onnx`): policy gain 400 × `bridge_kp_per_gain` 0.005, `bridge_kd` 0.10, `standing_gain_ratio` 0.5, the jump's `gain_ratio` 0.5, 28/11/2026:

| | kp 1.0, mpush2 12750 | kp 2.0, 14249 |
|---|---|---|
| Smallest turn on the spot that turns, left / right, rad/s | +1.0 / −0.8 | +0.8 / −0.4 |
| Turn on the spot ±1.0, rad/s | +1.04 / −1.04 | +1.02 / −0.78 |
| Back 0.15 m/s | −0.18 | nothing |
| Sidestep | left about twice right | left about twice right, and it turns away from the step (+0.35 rad/s stepping right) |
| Arcs at 0.15 m/s, ±0.4 rad/s | +0.39 / −0.49 | +0.14 / −0.69 |

Forward speeds were right at both gains. Pushed for a minute at kp 2 it fell backwards once, at 18 s, and was up again by 21 s. In simulation kp 2 turned +1.05 and −0.81 for ±1.0, as the robot did, so the uneven full turns are the network's own; the sidestep and the right veer, which the simulation does not have, come from the robot, and stiffness did not remove them. The robot went back to kp 1.0 and mpush2.

### 14.3 Joint by joint

`leg_track.py` on recordings at kp 2: 8 s each of walking at 0.15 m/s and turning ±1.0 on the spot, in 2 m of clear floor. The hip yaws, rolls and pitches and the ankles track alike on both sides. The right knee does not. Left / right mirrored, mean target minus joint (deg), mean current (mA) and the commanded torque against the direction of motion (N·m, a friction measure):

| | Walking 0.15 m/s | Turning left | Turning right |
|---|---|---|---|
| Before the right knee was rebuilt: target minus joint | −4.4 / −6.2 | −2.7 / −6.7 | −3.9 / −6.4 |
| current | 345 / 442 | 256 / 438 | 315 / 449 |
| against motion | 0.20 / 0.30 | 0.18 / 0.19 | 0.16 / 0.24 |
| After: target minus joint | −4.2 / −6.3 | −3.9 / −5.8 | −5.2 / −5.1 |
| current | 350 / 438 | 321 / 397 | 366 / 405 |
| against motion | 0.26 / 0.25 | 0.20 / 0.21 | 0.16 / 0.19 |

The right knee sags about 2° more and draws about 90 mA more walking forwards and turning left, before the rebuild and after it. What it loses against motion is a different matter. Averaged over a second (a leaky average, which takes out where each leg is in its stride), the left knee minus the right walking forwards was −0.05 to −0.06 N·m at 0.1 and 0.15 m/s at kp 1.0 (the command sweep of section 14.1) and −0.09 at kp 2 before the rebuild, and +0.01 after it; turning right, −0.08 before and −0.04 after. So the right knee did lose more under load, though not in the air (on 25/11 the knees swept evenly, section 12.2), and the rebuild took most of that away. Standing still it is the left knee that carries more (−5.9 against −4.6°), and both knees then draw about 1.8 A per N·m commanded, the J288's 0.56 N·m/A, so the current follows the commanded torque and the knees' servos agree; walking, the ratio is skewed by timing and means little. The knees' and ankles' stops were checked as a result, and mirror each other to about 1° (`hardware.md` section 12).

What is left after the rebuild is a difference in torque, not in friction, and it comes from the policy. Rechecked 29/11/2026 after the right knee's mounting screws were changed for shorter ones (in case the longer ones touched the servo's body), at kp 1.0 and driven from the pad (`scratch/knee_screws/`):

- In the air (`joint_sweep`, ±15°), the knees lose the same, 0.023 left and 0.022 N·m right at 0.5 Hz, as on 25/11 with the longer screws (0.026 and 0.023).
- Turning on the spot, they lose the same against motion (0.15 and 0.13 N·m left turn, 0.16 and 0.17 right), but the right knee draws 311 to 369 mA against the left's 221 and sits 2 to 5° further from its target.
- On a kitchen scale, one foot at a time with the other on a spacer of the same height, the two feet carry about the same weight.
- Standing, both knees sit at the same angle (−1.3 and −1.4°, the hip pitches both at −28.9°), but the policy aims the right knee 12° away from where it sits against 7° for the left, and the right ankle 4.4° against 1.1°, while the left hip pitch works harder. A standing leg can carry the same weight with different shares between hip, knee and ankle, pressing more through the toe or the heel, and the gearbox's stiction lets whichever share the policy chose persist.
- The policy does the same in simulation, on a model whose two sides mirror exactly: the kp 1.0 run of section 14.2 stands with its knees 9.5° and 6.4° from target, there the left working harder.

So the right knee works harder than it needs to because of how the policy shares the work, not because it is loaded or stiff. Swapping or replacing the servo would not change that; a policy trained with the mirror loss might.

### 14.4 Current as an input, and a short memory

Would giving the policy the servos' currents let it learn the friction and allow for it? No. The J288's current is its own position loop's torque, kp × (target − position) − kd × speed, with position and speed on the rotor side, and the policy already sees all three in each frame: its last action is the target. In simulation the current would add nothing it does not have; on the robot it would add a sensor's noise and offsets. Friction shows only over time, as a joint moving less than its torque should have moved it. The walk policies see a single frame (61 inputs, no memory), so they cannot measure it, and training's per-joint friction (1 to 4 times the bench fit) teaches them one gait that copes with the whole range rather than one that adapts.

So the test was a memory: microduck_rl's `DUKKI_HISTORY` gives the policy the last 4 or 8 ticks of joint positions, joint speeds and actions (187 or 355 inputs). mpush2 12750 was widened to take them, with the new inputs at zero weight, so it started out acting exactly as mpush2 (checked in simulation to 3 × 10⁻⁷ rad), and fine-tuned on the recipe of the kp 1.0 run in section 14.2, which serves as the control (runs `*_dukki-walk-hist4` and `*_dukki-walk-hist8`). The left against right friction check (`friction-check.sh`) puts one leg at 2 or 3 times friction; with the right leg sticky the control veers right, as the robot does. At 14249:

| | Control, one frame | 4 frames | 8 frames |
|---|---|---|---|
| Veer at 0.15 m/s with the right leg at 2 / 3 times friction, change from even friction, rad/s | −0.09 / −0.09 | −0.07 / −0.11 | −0.03 / −0.07 |
| Turn ±1.0 walking 0.15 m/s, rad/s | +1.12 / −0.97 | +1.10 / −1.10 | +1.03 / −1.08 |
| Heading drift at 0.5 m/s, deg per 7 s | 50 | 48 | 30 |
| Sidestep 0.2 m/s from standing, left / right, m/s | +0.125 / −0.096 | +0.114 / −0.101 | +0.080 / −0.109 |
| At the robot's friction: a −0.6 rad/s turn on the spot starts | 92% | 96% | 42% |
| At the robot's friction: a +0.10 m/s sidestep starts | 88% | 54% | 25% |
| Falls on the terrain, of 600 | 28 | 22 | 17 |
| Falls walking backwards at 3 to 5 times friction, of 32 | 7 | 12 | 7 |

A memory barely touched the sticky leg's veer. 8 frames made turns while walking even and halved the heading drift, but it stopped answering small commands from standing, where the robot's dead zones already are, and sidestepped faster right than left, the opposite of the robot. A checkpoint of the 4-frame run (13750) turned on the spot at 0.81 rad/s at 1 to 3 times friction against the control's 0.45, but its last checkpoint fell back to 0.44, so that was the checkpoint, not the memory. Neither went to the robot, which would also need robotd to stack the frames. These runs had no straight-walking term (microduck_rl's `DUKKI_STRAIGHT` was off), so nothing paid the policy to use the memory to cancel a small veer; that combination is untried. The code is not kept (it stays uncommitted on the training host).

### 14.5 Joint friction under load, 30/11/2026

Training draws each joint's friction between 0.8 and 4 times the bench fit; only the joints in the air had been measured, at 0.8 to 1.1 times (section 12.2). This compares the robot walking with the simulator at known multiples, from recordings already held: turns on the spot at ±1.0 driven from the pad on 29/11 (`scratch/knee_screws/short_screws_1.jsonl`, 11 s after the first 1.5 s of each turn) and the command sweep of 28/11 (`scratch/cmd_sweep/`, turns, forward and back at 0.15 and 0.20 m/s, sidesteps at 0.20, 1.5 to 2.5 s each, before the right knee was rebuilt). All on mpush2 12750 at kp 1.0.

microduck_rl's `dukki_fast_probe.py --track` (new, uncommitted) writes what robotd's state stream holds, per tick and per leg joint: the reading, the target and the motor torque. `runs/friction-load.sh` on the training host runs the same commands with every joint at 0.5, 0.75, 1, 1.5, 2, 3 and 4 times, 24 robots each. `scratch/friction_load/leg_friction.py` then treats both the same way: speed from the readings, the torque the servo was asked for when it took the reading (kp × (the previous tick's target − reading) − kd × speed), and the loss, the mean of torque × speed over the mean speed. That torque matches the servo's own current on the robot (correlation 0.94, ratio 0.93) and the motor torque in the simulator (0.8 to 0.9, ratio 1.03 to 1.09), at the same one-tick offset in both, so the two records are paired alike. The loss is friction plus whatever work on the load does not cancel over a stride; the second is the same in both only as far as the gait is.

- The one multiple that fits all ten leg joints best is 0.75 to 0.85 over all the recordings, and 0.5 to 1.2 for any single one. The misfit is 0.023 N·m RMS at the best fit, 0.024 at 1 times, 0.031 at 1.5 and 0.043 at 2. So 0.75 cannot be told from 1, 1.5 is a worse fit, and 2 is ruled out.
- Per joint, over all the recordings, left / right: hip yaw 0.5 or less / 1.5, hip roll 0.5 to 0.75 / 0.6 to 0.85, hip pitch 0.6 / 1.3, knee 0.8 to 0.95 / 0.9 to 1.0, ankle 0.5 or less / 1.2. Each is good to about half a multiple. The right leg is the stickier one at the hip yaw, hip pitch and ankle, which agrees with the right veer (section 14.1); no joint reaches 2. The hip rolls, never swept in the air, are among the freest.
- What the policy does at each multiple says the same. With every joint at the same multiple, mpush2 turns +1.0 at 1.07, 1.06, 1.05, 0.85, 0.59, 0.12 and 0.01 rad/s for 0.5, 0.75, 1, 1.5, 2, 3 and 4 times (right turns: 1.04 at 1, 0.99 at 1.5, 0.93 at 2, 0.12 at 3), and at 4 times it falls 13 times in 24 walking forwards at 0.15 m/s. The robot turned at 1.05 to 1.19.

So under load the robot's joints sit at about 0.8 to 1 times the bench fit on average, and between 0.5 and 1.6 joint by joint: the bottom edge of what training draws from, whose middle is 2.4. Limits: every joint had the same multiple in the simulator; the recordings are short; the friction law's shape under load is taken as fitted and only scaled; and the gaits do not match exactly (walking back at 0.15 m/s the simulator shuffles where the robot walks). Why training without high friction gave policies that fell backwards on the robot (section 8) is not explained by this: the friction there was standing in for something else.

### 14.6 Run D on the robot, 01/12/2026

Run D 15995 replaced mpush2 12750 in the walk slot on 01/12/2026. It is a walk policy trained from scratch on mpush2's recipe with the mirror loss, a critic that sees the physics, and joint friction drawn around what section 14.5 measured: a level the whole robot shares, 0.6 to 1.4 times the bench fit, times each joint's own 0.7 to 1.4, with one or two leg joints stiffer again in a quarter of the episodes. The runs, the simulation's judging and the robot's command sweep are in `policy-fresh-run-plan.md` section 10.

On the robot, same settings as mpush2 (section 2): it turns on the spot from 0.6 rad/s both ways (mpush2: nothing below 0.8 to the right and 1.0 to the left), walks backwards from 0.10 m/s (mpush2: from 0.15), and sidesteps evenly, 0.11 and 0.09 m/s for 0.20 asked, without turning as it goes. Its top turn rate is lower, 0.93 and 0.82 rad/s for 1.0 asked against 1.04. Walking backwards at 0.15 and 0.20 m/s it turns right at about 0.25 rad/s, which mpush2 did not. Pushed by hand, the user judged it at least as good as mpush2; no recording was taken.

### 14.7 The other policies at the robot's friction, 01/12/2026

Sit-stand 9248, the get-up (gentle 10250) and the jump (11000) all trained on an even draw per joint from 1 to 4 times the bench friction (sit-stand and jump from 1 to 3, ramped to 1 to 4), above the 0.5 to 1.6 the robot's joints measured under load (section 14.5). Blackbox `runs/eval-skills-friction.sh` ran each in simulation with every joint at one multiple, with each joint drawn in 0.8 to 1.1, and with the training draw: gear play, hard floor, kd 0.07, legs filter 0.84, pushes off, 256 robots a row (512 for the jump), one evaluation each. Outputs in `runs/eval/skills_friction/`.

| Measure | 0.5 times | 1 times | 0.8 to 1.1 | 2 times | 3 times | 1 to 4, as trained |
|---|---|---|---|---|---|---|
| Sit-stand: rose from seated | 100% | 100% | 99.9% | 100% | 86% | 94% |
| Sit-stand: peak trunk rate rising, median rad/s | 9.3 | 9.0 | 8.8 | 8.2 | 8.3 | 7.8 |
| Sit-stand: sat from standing, within 15 mm of the seat | 79% | 77% | 76% | 50% | 31% | 46% |
| Get-up: stays up, worst of face down, face up and sitting | 99.6% | 99.6% | 99.2% | 99.6% | 87% | 98.8% |
| Get-up: peak trunk rate from face down, median rad/s | 9.3 | 8.8 | 9.0 | 7.4 | 7.1 | 7.1 |
| Get-up: rise speed from sitting, median m/s | 0.38 | 0.35 | 0.36 | 0.29 | 0.21 | 0.26 |
| Jump: jumped once | 99.4% | 99.8% | 99.8% | 99.6% | 75% | 96.5% |
| Jump: centre of mass rise, median mm | 33.8 | 32.9 | 33.2 | 30.4 | 26.2 | 27.7 |
| Jump: heading change, median | 14° | 14° | 14° | 9° | 9° | 10° |

None of the three is hurt by the robot's lower friction: each succeeds at least as often at 0.5 to 1.1 times as on the draw it trained on, and all three fall off at 3 times. The motions do come out more energetic at the robot's friction than on the training draw, by 15 to 25% on trunk rate, 20% on jump height and about 40% on the rise from sitting, but the fast sit-stand rise is the policy's own: it is 8.2 rad/s at 2 times as well. Friction alone is not a reason to retrain these. A gentler rise or get-up is a reward question; a fine-tune for one should use run D's friction draw, since below 2 times the rise does not need the force that 3 to 4 times demands.

### 14.8 A softer get-up, 01/12/2026

Two fine-tunes of gentle 10250 on blackbox, 1,500 iterations each, on gentle's recipe (section 11: whole-body contact, no expert, soft ground on half the robots) with run D's friction draw in place of 1 to 4 times, and a stronger cost on trunk rotation while rising. Gentle charged the squared rate above 6 rad/s at weight 5; "softer" charges it above 4 rad/s at weight 5, "softest" above 3 rad/s at weight 10. Scripts `runs/finetune-standup-softer.sh`, `runs/softer-chain.sh`, `runs/eval-softer.sh`; outputs in `runs/eval/softer/`. Simulation only, robot-like (gear play, kd 0.07, legs filter 0.84), 256 robots per start, one evaluation per checkpoint. Each joint's friction drawn in 0.8 to 1.1, hard floor, medians:

| Measure | Gentle 10250 | Softer 10750 | Softer 11749 | Softest 10750 | Softest 11749 |
|---|---|---|---|---|---|
| Peak trunk rate from face down, rad/s | 8.9 | 7.2 | 7.9 | 8.3 | 8.3 |
| Peak trunk rate from face up, rad/s | 7.2 | 6.5 | 7.1 | 7.4 | 8.5 |
| Peak trunk rate from sitting, rad/s | 6.4 | 4.3 | 4.3 | 3.8 | 3.8 |
| Peak yaw rate from face up, rad/s | 5.7 | 3.9 | 4.1 | 3.9 | 5.9 |
| Rise speed from sitting, m/s | 0.36 | 0.23 | 0.26 | 0.29 | 0.29 |
| Time to upright, face down / face up / sitting, s | 0.24 / 0.72 / 0.22 | 0.32 / 0.94 / 0.40 | 0.30 / 0.86 / 0.38 | 0.32 / 1.37 / 0.26 | 0.32 / 1.24 / 0.30 |
| Stays up, worst start | 99.2% | 99.2% | 98.8% | 97.3% | 99.6% |
| Stays up on soft ground 0.06 and 0.09, worst start | 98.0% | 97.7% | 97.7% | 98.0% | 98.4% |
| Stays up with every joint at 2 times, worst start | 99.2% | 99.2% | 98.8% | 82% | 96% |
| Stays up with every joint at 3 times, worst start | 84% | 38% | 43% | 2% | 5% |

Softer 10750 is the gentlest across the three starts and as reliable as gentle up to 2 times friction and on soft ground; with more training its face-down and face-up peaks drift back towards gentle's. The stronger cost did not buy more: softest takes almost twice as long from face up and is calmer from sitting, but its peaks from face down and face up are no lower than gentle's, and from face up it fails more often at 2 times. Both lose most of the 3 times row, which the new friction draw no longer trains (the robot's joints measured 0.5 to 1.6 times, section 14.5). The peak rate is one instant of the get-up; the cost is paid over the time spent above its line, so a policy can lower the cost by shortening the fast part without lowering the peak. A slower get-up is not counted against a candidate (the user, 01/12/2026). Softer 10750 is exported as `dukki_standup_softer_10750.onnx` (blackbox `policies/`). It went into the robot's stand slot the same evening, and the user judged by eye that it works well; nothing was recorded. It is the robot's get-up policy from 01/12/2026 (`policies/dukki_standup_softer_10750.onnx`, `scripts/policy/robotd.toml`); to go back, point `stand` at `dukki_standup_gentle_10250.onnx`, still installed, and restart robotd. Side-by-side videos against gentle at 1 times friction: blackbox `runs/videos/getup-softer-10750/` and `runs/videos/getup-softest-11749/` (`runs/videos-getup.sh`).

### 14.9 A softer sit-stand rise, 01 to 02/12/2026

Sit-stand 9248 rises from seated at about 9 rad/s in simulation at the robot's friction (section 14.7). Two fine-tunes of it on blackbox, 1,500 iterations each to 10747, on its own recipe with run D's friction draw in place of 1 to 4 times and a cost on the squared trunk rate while rising (a stand command, trunk below 105 mm), weight 5: "softer" above 4 rad/s, the softer get-up's line, and "softcap2" above 2 rad/s, the 22/11 soft-rise recipe (section 9) with only the friction changed. Scripts `runs/finetune-sitstand-softer.sh`, `runs/sitsoft-chain.sh`, `runs/eval-sitsoft.sh`; outputs in `runs/eval/sitsoft/`. Simulation only, robot-like (gear play, kd 0.07, legs filter 0.84, pushes off, head at zero), 256 robots a row for 60 s, one evaluation per checkpoint. Soft-rise 10500 is the 22/11 fine-tune that refused to sit on the robot.

| Measure | 9248 | Soft-rise 10500 | Softer 9750 | Softer 10747 | Softcap2 10250 | Softcap2 10747 |
|---|---|---|---|---|---|---|
| Friction 0.8 to 1.1: peak trunk rate rising, median (90%), rad/s | 8.9 (11.0) | 6.9 (9.0) | 5.0 (7.2) | 4.6 (8.0) | 4.9 (8.6) | 4.3 (8.6) |
| Rise speed, median m/s | 0.34 | 0.34 | 0.22 | 0.22 | 0.24 | 0.23 |
| Time to standing height, median s | 0.20 | 0.18 | 0.30 | 0.30 | 0.28 | 0.28 |
| Rose from seated | 99.9% | 99.9% | 99.9% | 99.7% | 99.9% | 99.9% |
| Sat from standing | 73% | 76% | 100% | 100% | 99.9% | 99.7% |
| Every joint at 2 times: rose / sat | 100% / 50% | 99.6% / 55% | 99.5% / 83% | 98.2% / 93% | 99.9% / 90% | 99.7% / 91% |
| Every joint at 3 times: rose / sat | 86% / 28% | 88% / 26% | 52% / 44% | 41% / 47% | 33% / 54% | 34% / 50% |
| Soft ground 0.06: rose / sat | 99.0% / 73% | 99.9% / 71% | 99.3% / 99.7% | 98.5% / 99.9% | 100% / 99.7% | 99.7% / 100% |
| Soft ground 0.06: peak trunk rate rising, median (90%), rad/s | 8.8 (12.1) | 7.7 (11.5) | 5.8 (10.5) | 5.4 (10.7) | 4.6 (10.4) | 4.9 (9.7) |

Both runs about halve the rise's peak trunk rate at the robot's friction and take half as long again to stand, and both sit nearly every time where 9248 sits three times in four. Where the cost starts, 4 or 2 rad/s, made little difference; soft-rise 10500 had the 2 rad/s cost on the old friction and reached 6.9, so the friction draw probably did most of the work, but no run changed the friction alone. At 3 times friction both rise a third to a half of the time, and violently when they do (median about 10 rad/s, 90% about 20); the new draw no longer trains there. Softcap2 10747 moves more while seated (peak trunk rate 6.4 rad/s at 90%, against 3.2 to 3.8 for the others). The candidate is softcap2 10250: it fails to rise about once in 750 up to 2 times friction and on soft ground. It and softer 10747 are exported (`policies/dukki_sitstand_softcap2_10250.onnx`, `dukki_sitstand_softer_10747.onnx`), in the same format as the newer exports (14 joints in the metadata; 9248's file lists the gear-play joints too). Side-by-side videos against 9248: blackbox `runs/videos/sitstand-softcap2-10250/`, `runs/videos/sitstand-softer-10747/`.

The simulated sit rate still does not tell a policy that sits on the robot from one that refuses: 9248 (8 of 8 on the robot) and soft-rise 10500 (0 of 3) both sit about three times in four here. The simulated rise rate has been closer: soft-rise 10500 reads 6.9 rad/s here and its one rise on the robot was 7.6. So a candidate's sitting has to be tried on the robot before anything else is read into its numbers. Not on the robot yet.

### 14.10 The sit-stand shuffle, 02/12/2026

Softcap2 10250 (section 14.9) went into the sit-stand slot on 02/12/2026. The user judged it "ok", but it started every sit and every rise with a shake and a shuffle of the feet, as 9248 did. Simulation shows the same: microduck_rl's `scripts/dukki_sitstand_onset.py` (blackbox `runs/eval-sitshuffle.sh`, outputs `runs/eval/sitshuffle/`) runs robots through stand, sit, stand, sit, stand, robot-like, and measures each transition's first second. There softcap2 10250's soles travel about 150 mm with 6 to 7 lift-offs, and the trunk twists to and fro 5 times, ending about 30° round; the same with robotd's filters off. The sit-stand task dropped the walk's foot terms, and nothing else charged stepping.

Two fine-tunes of softcap2 10250, 1,500 iterations each, with microduck_rl's `DUKKI_SIT_STILL_FEET` (a cost on both soles' squared speed and one on the trunk's squared yaw rate, at all times): still50 at -50 and -1, still200 at -200 and -4. Runs `2026-12-02_07-51-25_dukki-sitstand-still50-kp1-kdr` and `2026-12-02_08-40-17_dukki-sitstand-still200-kp1-kdr`; scripts `runs/finetune-sitstand-still.sh`, `runs/sitshuffle-chain.sh`. Each joint's friction in 0.8 to 1.1, medians, first second of a sit / of a rise:

| Measure | Softcap2 10250 | Still50 11749 | Still200 11749 |
|---|---|---|---|
| Soles' path, mm | 148 / 120 | 58 / 64 | 53 / 44 |
| Lift-offs | 7 / 6 | 2 / 5 | 1 / 5 |
| Peak yaw rate, rad/s | 3.1 / 3.5 | 1.8 / 1.9 | 1.25 / 1.7 |
| Heading change | 32° / 33° | 14° / 12° | 14° / 10° |
| Peak trunk rate rising, rad/s | 4.9 | 2.6 | 2.4 |
| Sat / rose | 99.9% / 99.9% | 100% / 98.9% | 100% / 99.7% |
| Every joint at 2 times: sat / rose | 89.5% / 99.9% | 87% / 97% | 65% / 81% |
| Every joint at 3 times: rose | 33% | 5% | 2% |

Both shuffle about half as much and rise about twice as gently. Still200 is smoother still, but loses margin at 2 times friction. Still50 11749 went into the sit-stand slot on 02/12/2026; the user found it better ("looks better") and it is the robot's sit-stand from then (`policies/dukki_sitstand_still50_11749.onnx`). Still200 11749 is installed beside it.

### 14.11 A higher jump, 02/12/2026

The user asked whether jump 11000 could go higher, perhaps from a deeper squat. Measured in simulation at the robot's friction (blackbox `runs/jump_neck_probe.py`), 11000's knees peak at about 0.88 N·m before take-off against the 1.0 clamp, hip pitch at 0.6 and the ankles at 0.2 to 0.4. The squat reward peaks at 22 mm, and 11000 squats about 28 mm. Three fine-tunes of 11000, 1,500 iterations each, on run D's friction draw: "plain" (the friction draw alone), "bonus2" (extra pay for height above 30 mm, microduck_rl's `DUKKI_JUMP_HEIGHT_BONUS=2`) and "squat40" (the squat reward's peak at 40 mm, `DUKKI_JUMP_SQUAT_M`). Runs `logs/rsl_rl/dukki_jump/2026-12-02_13-39-19_dukki-jump-plain-kp1-kdr`, `..._14-28-15_dukki-jump-bonus2-kp1-kdr`, `..._15-17-25_dukki-jump-squat40-kp1-kdr`; scripts `runs/jumphigher-chain.sh`, `runs/finetune-jump-higher.sh`, `runs/eval-jumphigher.sh`; outputs `runs/eval/jumphigher/`; videos `runs/videos/jumphigher/`.

At the robot's friction the centre of mass rose 33 mm (median) for 11000, 36 to 39 for plain, 46 to 47 for bonus2 and 31 to 33 for squat40, which squatted 33 to 36 mm and got no higher. All three press the knees to the 1.0 N·m clamp before take-off, so the jump is torque-bound and a deeper squat costs height. Bonus2 12499 jumped once 99.6% of the time (also at 2 times friction; 78.5% at 3 times, 11000 73%), but its head twisted more in the air (23° median, 35° at 90%, against 15° and 22°), its left ankle pushed 0.84 N·m against 0.27 on the right, and in the videos it sometimes kicked one leg out sideways. Plain 12000 rose 38 mm with a steadier head (error 11°) and less heading change (6° against 14.5°).

On the robot, 02/12/2026 evening: bonus2 12499 was "too unbalanced, doesn't seem much higher than the last one", and plain 12000 "no good either". The jump stays on 11000. Bonus2's 47 mm in simulation did not show on the robot. Both are kept in `policies/` and on the robot.

### 14.12 Faster walking, 02 to 04/12/2026

The user asked about walking faster. Run D 15995 trained to 0.5 m/s, and in simulation at the robot's friction it reaches 0.33, 0.48, 0.55 and 0.61 m/s for 0.3, 0.5, 0.6 and 0.8 commands (blackbox `runs/eval-fast-speed.sh`, outputs `runs/eval/fast/`). Its joints stay well inside the servo's range (joint speed at most 12.4 rad/s at the 95th percentile, against the 18.6 the servo has been identified to) and are almost never at a torque limit, so the policy, not the servos, set its top speed. robotd capped the pad's forward command at 0.5 m/s (`vx_max`).

Three fine-tunes in a row, each on run D's stage 4 recipe:

| Run | From | Change | Iterations |
|---|---|---|---|
| fastD, `2026-12-02_17-00-03_dukki-walk-fastD` | 15995 | forward commands to 0.8 m/s | 2,000 |
| fastE, `2026-12-02_18-35-59_dukki-walk-fastE` | fastD 17000 | forward commands to 1.0, and a fifth of them drawn at 0.5 to 1.0 with turns to 0.3 rad/s (microduck_rl's `DUKKI_FAST_WALK=0.2,0.5,1.0,0.3`) | 3,000 |
| fastF, `2026-12-03_08-14-26_dukki-walk-fastF` | fastE 19000 | the soles' friction drawn from 0.3 to 1.3 in place of 0.7 to 1.3 (`DUKKI_FOOT_MU`) | 2,000 |

Scripts `runs/fast-chain.sh`, `runs/fast2-chain.sh`, `runs/slip-chain.sh` (training with `runs/train-walk-fresh.sh`), progress in `runs/fast/progress.txt`. Each checkpoint was judged in simulation at the robot's friction (each joint 0.8 to 1.1 times) on speed, kicks (`runs/eval-friction-run.sh`, 864 robots), terrain and soft terrain (600 each), turning, small commands and every joint at 0.75 to 3 times. The chosen checkpoints:

| Measure | 15995 | FastD 17000 | FastE 19000 | FastF 20999 |
|---|---|---|---|---|
| Speed at 0.5 / 0.8 / 1.0 commands, m/s | 0.48 / 0.61 / 0.65 | 0.52 / 0.71 / 0.85 | 0.52 / 0.75 / 0.87 | 0.57 / 0.84 / 1.00 |
| Speed at 0.8 / 1.0, every joint at 1.5 to 2 times | 0.59 / – | – | 0.69 / 0.77 | 0.79 / 0.90 |
| Step length at 1.0, cm | – | – | 14.1 | 15.7 |
| Knee speed at 1.0, 95th percentile, rad/s | – | – | 13.9 | 15.6 |
| Falls to a kick, of 864 | 34 | 37 | 34 | 29 |
| Falls on terrain / soft terrain, of 600 | 18 / 125 | 13 / 108 | 6 / 120 | 8 / 126 |
| Turning on the spot at 0.6 rad/s, left / right | – | – | 0.45 / -0.47 | 0.47 / -0.40 |
| Turning on the spot at 1.0, every joint at 2 times | – | 0.48 / -0.59 | 0.59 / -0.47 | 0.44 / -0.33 |
| Trunk roll rate RMS walking forwards, rad/s | – | – | 0.7 to 0.9 | 0.9 to 1.4 |

The policies got faster by taking longer steps more than quicker ones. Other checkpoints of fastE (18500, 19500) fell twice as often to kicks; 19999 was faster (0.92 m/s at 1.0) but turned less on the spot. Videos of 15995 against fastD 17000 at 0.5 to 0.8 m/s are in blackbox `runs/videos/fastwalk/`.

FastE 19000 went into the walk slot on 02/12/2026 evening, with `vx_max` raised to 1.0 (the user asked for 1.0). It walked fast, but sometimes fell forwards, only at full stick. Was it slipping feet, or legs that could not keep up? microduck_rl's `scripts/dukki_fall_probe.py` (blackbox `runs/fall-probe.sh`, outputs `runs/eval/fall/`) runs robots through ramps, sudden starts, sudden stops and slow-downs at 0.6 to 1.0 m/s, and for each fall reports its direction and, over the half second before it, the soles' slip, the time at a torque limit and the joint speeds. For 19000, of 720 robots:

- At the soles' training friction (0.7 to 1.3) none fell, also with the supply at 21, 19, 15 and 13 V. A slower, weaker servo only spends more time at its limit.
- With the soles at a fixed friction: 0.5, no falls; 0.45, 2; 0.4, 4; 0.35, 30 (21 of them at the 1.0 command, 5 at 0.8, 1 at 0.6); 0.3, 111 (93 forwards). The soles slip at speed first, then the legs flail at about 30 rad/s at their limit.
- At 0.3 to 0.5 m/s, 19000 and 15995 hold to 0.35 (2 falls of 480 at 0.3).

That fits the robot: no falls under the old 0.5 cap, forward falls at full stick. The soles are polyurethane (section 12); the floor's friction is not known. FastF trained with slippery soles in the draw. Falls of 720 at sole friction 0.7 to 1.3 / 0.4 / 0.35 / 0.3: fastE 19000 0 / 4 / 30 / 111, fastF 20999 0 / 0 / 0 / 2. It lost no speed (table above). It sways more from side to side at speed, its knees spend 1% of the time past 18.6 rad/s (19000: 0.1%), and it turns less at 2 times friction, which the robot's joints do not reach (section 14.5).

FastF 20999 went into the walk slot on 04/12/2026. The user found it "possibly better than the last fast walk, a little indeterminate". Fast walking is not a practical need, so the same day the robot went back to run D 15995 and `vx_max` 0.5. FastD 17000, fastE 19000 and 19999 and fastF 20999 are in `policies/`; fastE 19000 and 19999 and fastF 20999 are also installed on the robot. To use one, point `walk` at it and set `vx_max` to 1.0 (`scripts/policy/robotd.toml`).

### 14.13 A walk that does not hop, 05 to 06/12/2026

The onboard map refused most of its matches, and part of the cause was the walk: run D 15995 hops from foot to foot, neither sole is a fixed point for a tick or two at each step, and robotd's contact odometry loses the distance covered then (10 to 17% short at pad speeds on the robot, 11 to 18% in simulation with a perfect IMU and no slip). How short the odometry reads is a property of the walk policy: 6% for mpush2 12750, 24% for fastF 20999, 33% for gearplay 10000 and 41% for friction 9250, forwards in simulation. The whole study is `mapping-study.md`; this section is the policy's part of it.

`runs/odom_sim.py` on the training host (a copy in `scripts/policy/sim/`) walks a checkpoint through a set of commands robot-like and compares a replica of robotd's odometry with the true motion. It belongs with the kick, terrain and command-sweep evaluations a walk policy gets before it goes on the robot.

microduck_rl has two costs for this, off by default: `DUKKI_NO_FLIGHT` (per second with no sole on the floor) and `DUKKI_PLANTED_FOOT` (per m/s of the lower sole's horizontal speed). Six fine-tunes of 15995 on its last-stage recipe (`runs/nohop-chain.sh`, `runs/nohop-chain2.sh`; the tables are in `mapping-study.md` section 12):

| Run | Cost | Iterations | Odometry forwards | Falls to a kick, of 864 |
|---|---|---|---|---|
| Run D 15995 | – | – | −11 to −18% | 34 |
| nohopA | no flight −20 | 1,000 | −1 to −2% | 67 |
| nohopB | no flight −60 | 1,000 | +1 to −1% | 108 |
| nohopC | planted foot −5 | 1,000 | −4 to −11% | 29 |
| nohopD | planted foot −15 | 1,000 | 0 to −3% | 55 |
| nohopE | no flight −10 | 1,000 | −2 to −3% | 51 |
| nohopF, `2026-12-05_18-33-21_dukki-walk-nohopF` | no flight −20 | nohopA + 1,500 | 0 to −2% | 36 |

Either cost removes the hop within 1,000 iterations and costs push recovery at first. The recovery came back with longer training at the same weight, not with a lighter weight. nohopF 18493 also answers small commands from standing better than run D (a 0.4 rad/s turn starts both ways, 0.10 m/s forwards and backwards start for 83 and 92% of robots against 33 and 75%) and walks at the speed asked where run D overshoots by a quarter at 0.15 m/s. It gives up about 12% of top speed (0.44 m/s at a 0.5 command against 0.50), and speed with every joint at twice the bench friction (0.11 m/s at 0.15 against 0.16).

On the robot, 06/12/2026, nohopF 18493 in the walk slot with everything else unchanged, two pad sessions on the hard floor of about 7 and 5.5 minutes: no falls, and leg current no higher than run D's (summed over the legs, 1,571 mA walking and 850 mA standing against 1,685 and 1,162). In the recordings the loss at each foot change is gone: by the odometry the trunk advanced 0.27 to 0.64 of its mid-stance pace on the ticks of a foot change with run D, and 1.14 to 1.37 with nohopF. Against walls seen from both ends of a walk the odometry read +3% (five walls, −28 to +11%) where run D's read −12%, and the mapper as installed believed 7 stops of 33 where it had believed 2 of 31. Not yet done: a taped walk for the scale, pushes by hand against run D, and whether it stands as still after a stop.

## 15. Open items

- Find the give that lets the trunk move ahead of the joints (section 5.8): with the servos holding home, push the trunk gently and log the gyro, rotor positions and output encoders together. Then set the backlash model's play from it.
- Turning in place that survives high friction: stop the ramp near 3 times, a yaw reward that still pays at large errors, or turn-in-place practice of its own. Gearplay 10000 is the last checkpoint of its run that turns.
- Grip and foot twist in training: the polyurethane soles turn hip twists into body rotation. A higher foot friction range and torsional friction at the soles (the feet use condim 3).
- More gearplay 10000 on the robot: repeated pushed stands, sideways, faster walks, slow turns (0.5 rad/s).
- Which of rotor position and output encoder is right after use (section 5.3): hard stops at power-up and after a session.
- The IMU against the legs, about 5° (section 5.2): the mount or the jig.
- robotd's odometry for Dukki's legs, and its pick-up detection model, missing from the install (`pickup_detector.onnx`).
- The sit-stand's rise and shuffle (sections 9, 14.9 and 14.10): still50 11749 rises at about 2.6 rad/s in simulation and shuffles half as much as softcap2 10250; on the robot from 02/12/2026, judged by eye only. A recording of its sits and rises against 9248's would put numbers on it.
- The jump (section 14.11): the fine-tunes on run D's friction draw, plain and with a height bonus, were worse on the robot than 11000. Why the simulation's extra height did not show is open.
- Fast walking (section 14.12): fastF 20999 walks at 1.0 m/s and keeps its feet on slippery soles in simulation; the robot's floor friction was never measured. Not a practical need for now.
- Stand-up on carpet (section 11.4): training on softer ground with torsional friction at the soles, then a soft-ground row in the robot-like evaluation.
- `limp_fall` during a get-up (section 11.4): a short hold-off after the stand policy starts from lying down, and whether its 26° trigger cuts recoverable leans short (a run or two with it off, hands ready).
- Face up at home pose reads about 13° more upright on the robot than in simulation (section 11.2): something on its back or head.
- Sit-stand trained on the thigh-less model too: retrain 9248 on whole-body contact, probably without the expert's pull either.
- A walk policy that stands still across a wider range of robotd's leg filter (section 13.6): train with the filter drawn around 0.75 to 0.9, soft ground and more standing, judged on stillness after a stop and posture drift while standing, and on turning on the spot, which the carpet fine-tune lost.
- Stops after walking backwards on carpet shook more often than others (section 13.6): more of them in a recording, then the stillness evaluation with a backward command.
- The handover from the stand-up to the walk policy jumps the leg targets 5 to 8.5° in a tick (section 13.5): harmless so far, but robotd could blend it.
- Hard sideways pushes spin the robot and it then falls backwards (section 8).
- The policy sharing the standing and walking work unevenly between the legs' joints (section 14.3): check whether a mirror-trained checkpoint shares it more evenly in simulation before trying one on the robot.
- The right veer walking straight survived the right knee's rebuild (section 14.3): on 05/12/2026 `odom_test.py fwd` on run D 15995, hard floor, 0.15 m/s with no yaw command, turned −100° in about 11 s (−0.17 rad/s steady from 2 s in, against about −0.1 for mpush2) and ended 1.1 m ahead and 1.1 m right. The IMU and the odometry both saw the turn. Walking, the hip yaws sit at +4.2° left and +0.8° right (both about +1° standing).
- softJ 19492 (section 16): pushes by hand against nohopF, standing still after a stop on carpet, a measure of how much quieter it is, why its odometry reads long on the robot and not in simulation, and the training code committed on the training host.
- nohopF 18493 (section 14.13): a taped walk at 0.15 and 0.4 m/s for the odometry's scale, pushes by hand against run D 15995, standing still after a stop on carpet and on the hard floor, and whether to keep it in the walk slot.
- The sidestep (left about twice right) and the right veer, which neither stiffer joints nor a memory removed (section 14).
- Run D (section 14.6): the right turn while walking backwards; a recorded push test, and mpush2 back to back on the same day; whether it keeps turning as the joints warm or stiffen past what it trained on (every joint at 2 times it still turns in simulation, at 3 times it does not).
- `JOINT_TRAVEL_DEG` for the left knee and the ankles, from the 28/11/2026 recheck (`hardware.md` section 12), in microduck and microduck_rl.
- Sweep the hip rolls (section 12.2), and randomise friction by joint and direction in training, sized from the sweeps (extra drag up to about 0.05 N·m on a random side), so the next sticky joint costs less; friction fine-tunes have cost turning on the spot before (section 8), so judge it on the on-the-spot turns.

## 16. A softer landing, 08 to 12/12/2026

The walk taps: each foot meets the floor at about a third of a metre a second. The aim was a quieter walk that keeps nohopF 18493's odometry, its slow walking and turning, its top speed and its push recovery. Two attempts; the second is on the robot.

### 16.1 The cost, and the first attempt (softA, 08 to 09/12)

A new cost in microduck_rl `tasks/dukki.py`, `DUKKI_SOFT_LANDING`: for each landing, the square of the sole's downward speed one policy step before the foot sensor first reports contact. A probe (`runs/touchdown_probe.py` on the training host) measures the landing speed, the peak force under the sole in body weights and the speed reached, in the robot-like simulation.

softA 19992 (nohopF plus 1,500 iterations at weight −1.5) landed at 0.17 m/s against 0.36 and at 1.64 body weights against 2.20, with the speed, the odometry and the small commands about as nohopF's. Two things were wrong with it:

- It fell more to the hardest kicks (51 of 864 against 36) and on rough ground (225 of 600 against 138). Training longer (softC) made the kicks worse, not better.
- On the robot it held the neck about 7° lower at the same head command. The policy drives the head joints, and nothing in the cost or the checks looked at them. The depth sensor then looked 26° below level where nohopF has it at 18°, the neck drew three times the current, and the floor read as obstacles to the duck on its own (`mapping-study.md` section 21 has what a drooping head does to the floor). It came off the robot on 09/12.

### 16.2 The second attempt (softJ, 11/12)

What was added, all in microduck_rl on the training host:

| Addition | Why |
|---|---|
| Head anchor (`tasks/head_anchor_ppo.py`, `DUKKI_HEAD_ANCHOR`): the head's action columns are tied to a frozen copy of nohopF's actor, and at zero command every column is | The head droop reproduces in simulation (`runs/head_probe.py`). The head alone was not enough: the standing trunk pitch drifts about 1° between runs and nohopF's head follows it about four to one |
| A minimum air time on the landing cost and on the swing floor (0.08 s) | Without it 60 to 75 % of the landing cost is charged on one-step breaks of contact under training's action noise, and the policy answers with a stride a tenth shorter and a top speed of 0.32 to 0.36 m/s (softE, softF) |
| A floor under the swing height (`DUKKI_SWING_FLOOR`, 15 mm) | Without it the policy buys soft landings with low steps (12 mm) and loses turning on the spot and rough ground (softD) |

Each candidate is 1,000 iterations from nohopF 18493 with the no-flight cost kept at −20. In the robot-like simulation:

| | nohopF 18493 | softJ 19492 | softH 19492 | softA 19992 |
|---|---|---|---|---|
| Landing cost weight | none | −8 | −4 | −1.5, no air-time minimum |
| Landing speed, m/s | 0.36 | 0.19 | 0.23 | 0.17 |
| Peak force under the sole, body weights | 2.19 | 1.65 | 1.82 | 1.63 |
| Speed reached at a 0.5 command, m/s | 0.396 | 0.387 | 0.392 | 0.384 |
| Falls to one kick, of 864 | 36 | 35 | 41 | 51 |
| Falls on rough ground, hard and soft, of 600 each | 12, 138 | 21, 160 | 21, 141 | 225 on soft |
| Odometry | −0.4 to −1.7 % | −2.1 to −2.6 % | −1.8 to −2.1 % | about −2 % |

softJ's right turns and sidesteps are about a tenth weaker than nohopF's. The exported networks are `policies/dukki_walk_softJ_19492.onnx` and `dukki_walk_softH_19492.onnx`.

### 16.3 softJ on the robot (11 to 12/12)

- **The head is held.** Back to back with nohopF on the same pack, a fresh map each (11/12, 3.5 and 2.6 minutes on its own): neck target at rest +12.4° against +13.1°, neck current 115 against 112 mA, the depth sensor 19.1° below level against 19.7°, no fall in either.
- **The first run looked worse than that** (11/12, 22:26: floor slope 1.5°, 6.2 obstacle stops a minute against nohopF's 4.9 two days before). The pair showed it was not the policy. The stops were the obstacle gate's floor rule under a head that sits further down than its joints say, under either policy (`mapping-study.md` section 21).
- **Its odometry reads long on the robot,** about 10 % walking at a 0.35 command, where nohopF reads about 5 % and the simulation had softJ 2 % short. Measured against a wall with the depth sensor and a tape (`mapping-study.md` section 22). mapd runs with `odom_cal.forward_scale=0.9` while softJ walks. The cause is not known.
- Six runs on its own between 11/12 and 12/12, 53 minutes in all: three falls, one at a low thing it had stopped in front of and turned away from, two not explained.

Not done: pushes by hand against nohopF, standing still after a stop on carpet, a measure of the sound (the head's microphone could give one), and a taped walk at slow speed. The training code for both attempts is on the training host and was not yet committed when this was written.

To go back to nohopF: swap the two walk lines in `scripts/policy/robotd.toml` (or `robotctl policy load walk` with nohopF's file) and take `odom_cal.forward_scale` out of mapd's settings.

## 17. A body that moves when it talks, 19/12/2026

The duck talks while it stands, and its beak and head move with the words. The aim was for the body to shift under them, more slowly. bodyB 20991 is in the robot's walk slot on trial from 20:30 on 19/12/2026 (bodyA 20991 for the three quarters of an hour before it), with the robotd and `sayd` that go with it. As it stood on the robot at the end of the evening the body leans, crouches and rises in time with the phrases and the head is held about level meanwhile (section 17.7). The user found that in time with the words but mechanical; section 17.8 is the answer to that, on the robot from 20/12/2026 and to the user's eye "ok".

### 17.1 What the walk policy did with a body command

The policy's observation has always carried a body command beside the velocity and the head: trunk height, roll and pitch as offsets from how it stands. robotd fills it from `robot.pose`. The walk recipe draws that command small (5 mm, 3°) and pays nothing for following it, and softJ 19492 does not answer it at all: 0 mm and 0.0° for any command (`runs/body_probe.py` on the training host, which asks standing robots for a pose at the robot's settings and measures the trunk). So nothing had to change in the observation or in robotd's layout; the policy had to be taught.

### 17.2 The fine-tune

In microduck_rl on the training host, `DUKKI_BODY_POSE` (`tasks/dukki.py`, item 24), which is Pollen's velstand body control brought to Dukki's walk task:

| Addition | Why |
|---|---|
| The command is drawn only for robots told to stand, and is exactly zero while walking | That is what the robot sends: a pose is for standing |
| `body_pose_tracking` pays for the trunk's height, roll and pitch; `upright` is measured against the commanded tilt; the leg posture term is loosened while a pose is asked | Otherwise a commanded tilt is taxed by the terms that hold the robot level and at home |
| 35 % more of the command draws are standing | The recipe's turn, slow and fast buckets leave about 6 % of robots standing, and the pose is learnt nowhere else |
| softJ held everywhere else: every action tied to a frozen softJ while walking and while standing with no pose (`tasks/head_anchor_ppo.py`, a fourth value for walking) | So that the walk, the standing posture, the head and the odometry are softJ's, and only the answer to a pose is new |
| A term of its own for the height, twice as wide (second run only) | The first run followed roll and pitch and did not crouch at all: a tilt is paid twice and one hip joint makes it, a crouch is paid by a third of one term and takes hips, knees and ankles together |

Two runs, each 1,500 iterations from softJ 19492: bodyA without the height term and bodyB with it. In the robot-like simulation, standing, for a pose asked and held (16 robots a pose):

| | softJ 19492 | bodyA 20991 | bodyB 20991 |
|---|---|---|---|
| Roll reached for 5° and 8° asked | 0° | 3.2 to 4.1°, 5.8 to 6.1° | 3.6 to 4.0°, 5.1 to 6.5° |
| Pitch reached for 5° and 8° asked | 0° | 3.7 to 4.0°, 6.5 to 6.9° | 3.6 to 3.8°, 6.0 to 6.4° |
| Crouch reached for 10 and 20 mm asked | 0 mm | 0 mm | 4.3 mm, 16.5 mm |
| Rise reached for 5 mm asked | 0 mm | 0 mm | 0.5 mm |
| Share of the pose reached after 1 s | | 0.77 to 0.96 | 0.77 to 0.96 |
| A slow rock of 5° at 0.2 Hz: share followed, lag | | roll 0.62, 0.45 s; pitch 0.75, 0.27 s | roll 0.68, 0.43 s; pitch 0.75, 0.28 s |
| Steps taken to pose, falls | | none, none | none, none |

The head stays nearly level in the world while the trunk pitches: the neck turns against a lean back (14° for 7° of trunk pitch) and the head's attitude moves 3° or less under bodyA, up to 6° under bodyB. That is softJ's own habit of answering the trunk with the head, and it reads as a bird's.

What must not have moved did not, against softJ on the same evaluations:

| | softJ 19492 | bodyA 20991 | bodyB 20991 |
|---|---|---|---|
| Landing speed, m/s | 0.189 | 0.187 | 0.190 |
| Speed reached at a 0.5 command, m/s | 0.387 | 0.385 | 0.386 |
| Odometry | −2.1 to −2.6 % | −2.0 to −2.6 % | −2.0 to −2.4 % |
| Neck target standing | +12.8° | +12.7° | +12.8° |
| Falls to one kick, of 864 | 35 | 51 | 39 |
| The same with four times the robots, of 3,456 | 161 | 148 | 155 |
| Falls on rough ground, hard and soft, of 600 each | 21, 160 | 27, 149 | 23, 162 |

**The kick table of 864 scatters more than was thought.** bodyA's checkpoints read 36, 46 and 51 of 864 against softJ's 35, which looked like a loss growing with training. With 96 robots a cell in place of 24 and another seed the three policies are level (161, 148, 155 of 3,456). A difference of fifteen falls in the small table is within its scatter, which bears on earlier judgements made from it (softA's 51 against 36, section 16).

Two small costs. Both runs start a left turn on the spot a little less readily at the edge of its dead zone: at 0.4 and 0.6 rad/s, 16 and 20 robots of 24 turn under bodyA and 15 and 20 under bodyB, where 19 and 23 did under softJ (the right turn and the rest of the sweep are level, mean change in the share of the command reached −0.003 and −0.009). And **a crouch costs balance while it is held**: kicked at 0.7 m/s, bodyB falls 4 times in 96 standing straight, 11 in 96 asked for 10 mm of crouch and 25 in 96 asked for 20 mm; at 0.5 m/s there is no difference (0 to 3 in 96). A tilt costs nothing: kicked at 0.7 m/s while tilted, bodyA falls 61 times in 1,584 and bodyB 95, where softJ, which does not tilt, falls 83.

**bodyA 20991 is the candidate:** it tilts, it is softJ in every other measure, and it has nothing to lose to a crouch. bodyB 20991 is the one to take if the body should bob as well, and it is the one the robot ended the day with (section 17.5). The exported networks are `policies/dukki_walk_bodyA_20991.onnx` and `dukki_walk_bodyB_20991.onnx`.

### 17.3 The robot's side

- **robotd** (microduck `dukki-llm`) takes a notification of Dukki's own, `dukki.bodySway`, and adds it to the walk policy's body command while the robot stands in place (`speech-setup.md` section 3). It does not use `robot.pose`: that stops a walk, stays until it is taken back, and on a robot with a stand slot hands the standing to that network, which on Dukki only gets the robot up (section 13). With `stand_only_to_get_up` the walk policy keeps the standing, so the pose reaches the network that was trained for it.
- **`sayd`** moves the body while a sentence is said (`--body-roll`, `--body-pitch`, `--body-z`) and raises the head meanwhile (`--body-head-lift`). `push-daemons.sh` runs it asking 8° of roll, 8° of pitch, a 20 mm crouch and 0.40 rad of head lift (sections 17.4 to 17.7 for how it came to those from the 5.7° and 5.2° and no crouch it started with).
- With softJ in the walk slot both can be installed and nothing moves, since softJ ignores the command.

On the robot from 19:45 on 19/12/2026: `robotd` and `sayd` pushed, bodyA 20991 in the walk slot (`scripts/policy/robotd.toml`), softJ's line beside it as the way back and `/var/lib/robot/robotd.toml.softJ19492-before-bodyA-20261219` the settings as they were. From 20:30 bodyB 20991 in its place, with `robotd.toml.bodyA20991-before-bodyB-20261219` beside the first backup. mapd's forward scale stays as it is, the walk being softJ's.

### 17.4 On the robot, 19/12/2026

The first try showed nothing: the user watched him say a sentence standing and saw no body movement. `sayd` was sending the sway and robotd accepting it; what was asked was too little for too short a time. A 1.8 s sentence asked for 5° at its peak for about half a second, eased in and out inside the sentence, and a sentence said as it is made lost its pose when its first part ended.

A lean test settled what the robot itself does (`scripts/policy/body_test.py`: it asks robotd for a lean with `dukki.bodySway`, holds it, and reads the trunk from `robot.state`). Standing on a hard floor, 8° asked and held 3.5 s each way:

| Asked | Trunk moved | Half of it after | Nine tenths after | Left behind when released |
|---|---|---|---|---|
| Roll +8° | +2.8° | 0.28 s | 0.96 s | +1.9° |
| Roll −8° | −5.5° (from +2.2° to −3.2°) | 0.24 s | 0.48 s | −2.4° from where he first stood |
| Pitch +8° | +7.2° | 0.18 s | 0.60 s | +1.5° |
| Pitch −8° | −7.1° | 0.20 s | 0.52 s | −2.2° |

- **Forward and back he follows better than the simulation** (nine tenths against three quarters) and as fast.
- **To a side he gives about 3° either way of the 8° asked,** less than half of the simulation's 6°. The hip roll targets move 8 to 10° and the joints 3°: the joint sits a long way from its target under the robot's weight, as it does standing (section 14).
- **He does not come all the way back.** With the command at zero the policy is softJ again, which stands contentedly 2° off, and the joints' friction holds him there. The next lean starts from where the last one left him.
- No steps (odometry moved 5 mm at most), no falls, and standing between leans the gyro is as quiet as before them.

`sayd` was changed to match (microduck `dukki-llm`): the pose eases in over 0.6 s and is held until the sentence ends, robotd brings the body back, the lesser axis gets half the lean, and the sizes are 0.14 and 0.12 rad. Three sentences said standing then gave a roll of −2.2°, a roll of +3.5° with +3° of pitch, and a pitch of +2.8°, each held for the sentence, with 3 mm of odometry.

The user's verdict on that: still too little; more pitch, and the bob as well, the balance lost to a crouch being lost only while he is down.

### 17.5 bodyB and the crouch, 19/12/2026

bodyB 20991 went into the walk slot at 20:30 and `sayd` was given the full 0.14 rad of pitch and a 20 mm crouch. Measured standing on the hard floor (`body_test.py ... 0.02` holds a crouch with the lean; `release_test.py` in the session's scratch files lets go of one two ways):

| Asked | What the robot did |
|---|---|
| 20 mm down | 13 mm, in about 1 s; up again in about 0.5 s |
| 10 mm down | nothing |
| 20 mm down with 8° forward | 13 mm and +9.3° |
| Crouch and a lean back let go together | feet moved 31 to 43 mm, 3 times of 3 |
| The lean let go first, the height after it | feet moved 3 to 7 mm, 3 times of 3 |

- **The crouch is all or nothing.** The simulation gave 4 mm for 10 asked; the robot gives none, so a crouch scaled down for a short sentence disappeared. `sayd` asks the full depth or no crouch.
- **Rising and straightening at once throws him.** A sentence that ended crouched and leaning made him rock 8° either way when robotd took the pose back, and once hop 5 cm (82 mm of odometry). `sayd` now takes its own pose back after the last word, on a thread of its own: the lean over 0.7 s, the height from 0.5 s to 1.4 s (`sway::settle`).
- A bob inside the sentence at a fixed rate (0.45 Hz, then 0.27 Hz) did not show: the robot takes a second to go down and was asked up again before it got there.

With one pose held a sentence and bodyB, two sentences gave 5 to 10° of pitch and an 11 to 13 mm crouch. The user's verdict: the head ends up leaning a long way forward, which does not help his balance and has him staring at the floor as he talks; and the body is stiff.

### 17.6 The head, 19/12/2026

The simulation's head stays nearly level while the trunk pitches (section 17.2). The robot's does not, and it starts from further down. Read from the depth sensor's frame in `robot.state` (the angle it looks down by; at rest 20 to 27°, with the head itself about 13° below level):

| | Head against where it stood |
|---|---|
| Trunk leant 8° forward | 4° further down |
| Trunk leant 5° back | 12° further down, and it stays there after the lean |
| The idle look-around alone | dips about 10° at times |
| `robot.head` head pitch −0.2 rad | 8.3° up, in 0.5 s |
| `robot.head` head pitch +0.2 rad | 13° down |
| `robot.head` neck pitch, either way | nothing |

- **A lean back was dropped.** It tips the head down three times as far as a lean forward and leaves it there. The body leans forward and to the sides only.
- **A loop that held the head where it pointed hunted.** robotd integrated the head's attitude error into the head pitch command (gain 2). The head pitch joint sticks for several degrees of command and then jumps, so the loop wound up, overshot and came back. It was taken out again the same evening.
- **What replaced it is a plain offset.** `dukki.bodySway` carries `head`, a head pitch offset in radians (robotd keeps it within 0.45 and eases it with the pose); `sayd --body-head-lift` asks a fixed lift for the length of the sentence and half the body's forward lean on top. robotd also stops the idle look-around while a body sway is live, since its own nods were part of what was seen.
- At 0.15 rad the user still found the head too far down ("pretty level when speaking"); at 0.30 it rose 4 to 13°, and at 0.40 14 to 22°, which is about level from where it rests (section 17.7).

### 17.7 In time with the voice, 19/12/2026

A pose held for a sentence read as stiff, and beats on a fixed clock as slow and unrelated to what was said. The body now takes its beats from the voice, the same envelope that opens the beak (`say/src/sway.rs`, `BodySway`):

| | |
|---|---|
| A beat falls | when the voice comes back after 0.1 s of quiet (a phrase starting), or on a loud syllable once 0.8 s have gone since the last; never within 0.45 s of the last, and after 1.4 s with no cue |
| Each beat | leans to the other side (0.6 to 1 of the roll asked) and draws a new forward lean: 0.4 to 1 of the pitch while down, 0 to 0.7 while up |
| The crouch | changes on a beat, at most every 0.9 s, full depth or none; going down takes 0.35 s, coming up waits 0.2 s for the lean and takes 0.4 s |
| A shift | 0.35 s; robotd eases what it is sent with a time constant of 0.1 s (it was 0.2 s) |
| A sentence under a second | asks less of everything in proportion, so its crouch does not show on the robot |
| After the last word | the lean back over 0.7 s, the height from 0.5 s to 1.4 s |

Two sentences said standing on the hard floor, twice, read every 0.5 s (`say_record.py` in the session's scratch files):

| | Head lift 0.30 | Head lift 0.40 |
|---|---|---|
| Roll | −8° to +4° | −7° to +6.5° |
| Forward lean | +2° to +8.5° | +2° to +9.7° |
| Crouch | to 18.5 mm | to 15.8 mm |
| Head while he talks, against where it started | 4 to 13° up | 14 to 22° up |
| Head a second after the sentence | 4° down, then 11 to 14° down as the look-around came back | 2° up |
| Feet moved over the two sentences | 8 mm | 24 mm |

No steps to speak of and no falls. The crouch goes deeper in a sentence than it did held (13 mm): the lean forward comes with it.

The user's verdict on the second of those: it goes with the words now; the head wants to be up a little more; the bob could be halved; and there is still something mechanical in how he takes up his positions.

### 17.8 A stroke and not a position, 19/12/2026

Each beat had been a glide of 0.35 s from a standstill to a standstill, roll, lean and height together, then a hold until the next beat, and every beat went to the other foot. What was changed in `sayd` (`say/src/sway.rs`), and on the robot from 20/12/2026:

| | Before | Now |
|---|---|---|
| How the body gets to a pose | a glide of fixed length, from rest to rest | each axis a weight on a spring: quick to start, soft to arrive, and carrying its speed from one beat into the next; what the spring is pulled towards is itself eased over 0.06 s, so the speed has no corner |
| The three axes | start and stop as one | the roll is the quickest (1.4 Hz, a little past its mark and back), the lean forward behind it (1.1 Hz), the height last (1.0 Hz, never past) |
| Between beats | held | the stroke lets go: the roll eases back to half of what was asked (time constant 0.6 s), the lean forward to 0.7 (0.9 s), and both wander a tenth of their size on two slow waves, so nothing is ever still |
| Which foot | the other one, every beat | a new phrase moves the weight to the other foot; a loud syllable inside a phrase leans again on the same foot, two beats on a foot at the most |
| The crouch | 20 mm asked (13 to 18 on the robot) | 15 mm asked, which gives 6 to 9 |
| After the last word | a glide back, the lean over 0.7 s and the height from 0.5 s | the same springs let go: the lean first, and the height no sooner than 0.5 s and not until the lean is under 2°, 1.8 s in all |
| The head | 0.40 rad up, robotd's limit 0.45 | 0.52 rad up, robotd's limit 0.7 (the walk network was trained with head pitch commands to 1.1) |

On the robot, 20/12/2026, the same two sentences said twice on the hard floor, against the last build of the night before:

| | 19/12 (head lift 0.40) | 20/12, first time | 20/12, second time |
|---|---|---|---|
| Roll | −7° to +6.5° | −5.2° to +4.6° | −5.6° to +4.5° |
| Forward lean | +2° to +9.7° | +1.5° to +6.3° | +1.5° to +7.9° |
| Crouch | to 15.8 mm | 6.4 to 9.3 mm | 6.1 to 8.7 mm |
| Where the head looked when he began (depth sensor's frame, down) | 27° | 14.8° | 32.1° |
| Head while he talks, against that | 14 to 22° up | 13 to 20° up | 32 to 40° up |
| So the sensor's frame while he talks looks | 5 to 13° down | 2° down to 5° up | level to 7° up |
| Feet moved over the two sentences | 24 mm | 4 mm | 1 mm |

- **The head goes to one place, wherever it was.** The idle look-around had left it 15° down before one run and 32° down before the other; talking, it is level or a little above in both, because robotd drops the look-around's offset while the body sways. From a head left low that is a swing of 30° and more in the sentence's first half second.
- **The leans peak lower than they did,** each one letting go after it arrives where it used to be held.
- **The feet stay put:** 4 mm and 1 mm against 24.
- After a sentence the head is back within a second, to wherever the look-around next puts it.

The user on it: "this seems ok".

Behind this are the habits of drawn animation and of people talking: a movement that eases out of one pose and into the next and goes a little past before it settles, parts of the body that do not all arrive together, a hold that keeps moving, and posture shifts that fall where a new stretch of talk begins with smaller accents on the stressed words between.

Open:

- The head's swing up from a low look at the start of a sentence (30° and more in half a second) has not been remarked on; it could be eased in more slowly.
- Not yet tried with bodyB and all this: standing still on carpet when nothing is said, pushes by hand while he talks and while he is down, the floor reading while he leans (the depth sensor moves with the head), an autonomy run, and the knees' heat with a crouch at every other beat (66 to 69 °C in the evening's tests).
- To a side the robot still gives about 3° of 8 from rest; a wider roll would have to be trained in.
- Each sentence's mood reaches the eye and not the body; `sayd` is given words only.

To go back: softJ's or bodyA's line in `scripts/policy/robotd.toml`, or `sayd` run without the `--body-` arguments, which is a still body under any policy.


## 18. The lunge out of the seat after a power-on, 20/12/2026

After a power-on the robot sits limp. The first Start (Options) turns the servos on and ramps it to robotd's seat pose over 2 s, and the second hands it to the sit-stand network (still50 11749), which holds the seat for 2 s and rises. On that second Start the robot shook violently. Within a session Start usually finds it standing, which is why it looked tied to the power-on.

### 18.1 What it was

`scripts/policy/boot_record.py`, run from `dukki-boot-record.service` on the robot, records robotd's state for 15 minutes after every boot (`/var/tmp/bootrec/`), and `scripts/policy/boot_summary.py` prints the seconds after each start. Two restarts showed the same thing. On the first tick the network asked for the left hip pitch 20 to 25° deeper than the seat it was handed, and over the next half second it swung the head yaw out to 73° and back, with the trunk at up to 2.4 rad/s, before settling into a seat of its own. The network run offline on the rebuilt observation matched robotd's first tick to the tenth of a degree.

The seat robotd held was the training keyframe (knees ±1.35, hip pitch ∓0.41, ankles and hip rolls 0). On the robot, after a slump, it left the neck 15 to 20° below its target (35 to 40° against 20; at the walking gain of 1 N·m/rad the ramp cannot lift the head from a limp 45°), the hip rolls splayed about 14°, and the trunk leaning back 8 to 16°. The network keeps its own seat elsewhere: the trunk forward at about 5°, the neck at 25 to 27°, the hips about 10° more flexed. Offline, the network's first answer depended on that pose and not on the previous action it was seeded with; from its own seat, a neck sagged to 36 to 40° alone set off a 5 to 9° answer, and the 16° lean-back 34 to 40°. Fed its own output back with the robot frozen, it drifts to the head yaw at 80 to 90°.

### 18.2 What changed (robotd, microduck `dukki-llm`)

- The policy is eased in over 1 s when it takes a robot held in its seat (`Controller::ease_in_from`, `control::HANDOVER_S`): a smoothstep from the held pose to the policy's targets, with the action fed back eased the same way. On the robot (trial 1, 12:30): the first 20 ticks moved under 3° a tick, the biggest step in the first second fell from 20 to 29° to 5 to 10°, and the trunk's peak from 2.3 to 2.4 rad/s to 1.7. The network still steered to the same extreme (hip pitch −64°, head yaw 71°) and back while it eased in: the lunge was slowed, not removed. A Start from a seat the network had settled in itself was still (trunk under 0.05 rad/s).
- The bring-up seat (`SEAT_POSITION`) is now the network's own: the median of its leg targets over 3,547 settled seated ticks, the neck aimed at 10° so that it lands near the network's 25 to 27°.

On the robot (trial 2, 12:35), with both changes, the user found it much better. The neck landed at 24.6° under its 10° target, where the network keeps it. The legs did not reach the new seat: the hip pitches stopped about 14° short (−18 and +17° against −32 and +28), and the trunk stayed leaned back 16°, so the network still rocked the trunk forward itself 0.8 s into the hand-over. The biggest target step in the first second was 6.9° a tick (29° before any change, 10° in trial 1), and the trunk's peak was 1.5 rad/s (2.3 to 2.4 before, 1.7 in trial 1). What is left is the lean-back: a seat aimed deeper at the hip pitch, as the neck is aimed high, would be the next thing to try.

The rise that follows, two seconds later, is unchanged and still violent: target steps up to 89° a tick and the trunk up to 6.8 rad/s.
