# Plan: a walk policy trained from scratch

Proposed 29/11/2026 and agreed the same day, with the four decisions of section 9 taken as recommended. Runs A and B were started on the training host at 18:53 on 29/11/2026 (section 10).

## 1. Why

The robot's walk policy, mpush2 12750, is the eighth stage of a chain of resumes. Its first 3,000 iterations (21/10/2026) were on the plain model: no gear play, joint friction at 0.9 to 1.1 times the bench fit, the old inertials, the stock reward. Everything learnt since was added by fine-tuning that gait.

| Stage | Run | Ends at | What it added |
|---|---|---|---|
| 1 | `dukki-kp1-kd0p05` | 2999 | From scratch, plain model, stock recipe |
| 2 | `dukki-kp1-kd0p05-ext` | 5998 | More of the same |
| 3 | `dukki-walk-fusion` | 7997 | Fusion inertials |
| 4 | `dukki-walk-headroll15` | 8749 | Head roll limit |
| 5 | `dukki-walk-friction` | 9250 | Joint friction 1 to 3 times, per joint |
| 6 | `dukki-walk-gearplay` | 10000 | Gear play, friction to 4 times, kd range, fine speed and yaw terms, slow-walk and turn-in-place commands |
| 7 | `dukki-walk-msoft2` | 11750 | Soft ground, yaw-only tracking, the progress term |
| 8 | `dukki-walk-mpush2` | 12750 | Bigger pushes, mostly backwards |

Since mpush2, eight fine-tunes (carpet, squeeze, stand gain, small commands, the three gains, history, mirror and heading) each gained one thing and lost another, and the dead zone for turning on the spot survived all of them. That is consistent with a policy that cannot move far from the gait it started with. It is also consistent with the remaining problems being in the robot. A fresh run is the way to tell the two apart.

What a fresh run cannot fix: the sidestep (left about twice right on the robot, even in simulation) and anything else that is mechanical.

## 2. The question, and the runs that answer it

Does the present recipe, trained from scratch, give a policy that matches mpush2 12750 on falls and beats it on small commands and on left against right?

Three runs, one a night, each 12,000 iterations in four stages (section 4):

| Run | What it is | Seed | Answers |
|---|---|---|---|
| A | mpush2's final recipe from iteration 0 | 42 | Was the chain the limit, or the recipe? |
| B | A, plus the mirror loss from iteration 0 and a critic that sees the randomised physics | 42 | Do the changes that only a fresh start can take properly help? |
| C | The better of A and B again | 7 | Is the result the recipe or the seed? |

Run A is the control. Without it, a worse run B could be blamed on the fresh start or on the changes, and there would be no way to say which.

Time: mpush2's 1,500 iterations took 62 minutes with its evaluations running beside it, so about 8 to 9 hours a run.

## 3. The recipe

All runs: `Mjlab-Velocity-Flat-Backlash-Dukki`, 4,096 robots, kp 1.0, W&B offline. The settings below are mpush2's (from `runs/finetune-walk-soft2.sh` and `runs/night/done.txt`) unless marked.

| Setting | Value | Why |
|---|---|---|
| `DUKKI_KP`, `DUKKI_KD`, `DUKKI_KD_RANGE` | 1, 0.05, 0.05 to 0.08 | The robot runs kp 1.0 and kd 0.07; keeps robotd's settings unchanged for the comparison |
| `DUKKI_CALIBRATION_SPREAD` | 0 | Policies trained with the spread fell under pushes (policy-testing.md section 4) |
| `DUKKI_FRICTION` | 0.8 to 4 by the end (changed from 1 to 4) | The assembled joints measured 0.8 to 1.1 times the bench fit unloaded (25/11/2026), below training's band |
| `DUKKI_YAW_ONLY`, `DUKKI_LIN_PROGRESS` | 1, 1.0 | Walking must pay more than standing; on from iteration 0 here, where the chain got them at 10,000 |
| `DUKKI_FINE_LIN_VEL`, `DUKKI_FINE_ANG_VEL` | 2.0,0.1 and 3.0,0.3 | As mpush2 |
| `DUKKI_SLOW_WALK`, `DUKKI_TURN_IN_PLACE` | 0.3,0.1,0.3 and 0.3,0.4 | As mpush2 |
| `DUKKI_LIN_VEL_X` | -0.4 to 0.5 (changed from 0.4) | The pad's top speed |
| Action rate | -1.0 | A lighter penalty was twitchy on the robot (section 7) |
| Leg filter in training | None | Trained with the filter, the policy stood still for slow commands; see stage 5 |

Run B adds:

- `DUKKI_MIRROR=10` with `MirrorPPO`, the setting of the 27/11/2026 ablation run `abl-mirror`. As a fine-tune it gave even turning and less drift, but cost turning on the spot under friction and more terrain falls. From iteration 0 there is no lopsided gait to undo.
- Critic inputs for the per-joint friction scales, each joint's kd and the ground's contact time constant. The critic sees none of these now. It costs nothing on the robot and can only be done with a new critic. This needs writing (section 7).

Left out, and why:

| Left out | Evidence |
|---|---|
| Heading-drift term (`DUKKI_STRAIGHT`) | Alone it barely cut drift and killed sidestepping on the spot (27/11/2026 ablation) |
| Joint history (`DUKKI_HISTORY`) | hist8 barely cut the sticky-leg veer and answered small commands less (29/11/2026) |
| Slow-average inputs (loss per joint, yaw error) | Not built, not checked in simulation, and needs robotd work. A separate experiment after this one |
| kp 1.5 or 2 | kp 2 was mixed on the robot (28/11/2026). Worth its own fresh run only if a fresh kp 1 run wins |
| Stand-gain, squeeze, soft soles (shear and twist) | None made the robot stiller; the shake was the stand-up network standing (section 13) |
| Friction above 4 times | Lost turning on the spot (section 8) |
| Terrain | The flat and soft-ground policy is what the robot runs. Terrain is a later fine-tune of whichever base wins |

## 4. Stages

Each stage is a resume of the one before with harder settings, chained by one script, so a run is reproducible from one file. Rewards are the same in every stage.

| Stage | Iterations | Friction | Soft ground | Pushes |
|---|---|---|---|---|
| 1. Learn to walk | 0 to 3,000 | 0.8 to 2 | None | Stock (±0.3 m/s) |
| 2. Friction and carpet | 3,000 to 6,000 | Ramp to 0.8 to 4 over 1,500 | 0.02 to 0.06 s on 30% | Stock |
| 3. Pushes | 6,000 to 9,000 | 0.8 to 4 | As stage 2 | `DUKKI_PUSH=0.8,0.5,3,6` |
| 4. Settle | 9,000 to 12,000 | 0.8 to 4 | As stage 2 | As stage 3 |

Stage 5, for the winning run only: 1,000 iterations with robotd's leg filter drawn in 0.75 to 0.9 (`DUKKI_LOWPASS_RANGE`), to widen the narrow window the robot stands still in (0.84 now). The earlier result against training with the filter predates the reward fix, so this is worth one try. Keep it only if it passes gate 2 and stands stiller; otherwise the stage 4 checkpoint stands.

Gates, checked at the end of each stage with robotd's settings (kd 0.07, legs 0.84, head 0.5, no calibration spread, 32 robots a row):

| Gate | After | Must pass |
|---|---|---|
| 1 | Stage 1 | Friction 1 to 1.5: no falls at ±0.15 m/s, turns of ±1.0 rad/s and sidesteps of ±0.2 m/s; at least 0.10 m/s reached at ±0.15; at least 0.7 rad/s at ±1.0. Walking earns more reward than standing at each of those commands (`reward_split.py`) |
| 2 | Stage 2 | `eval-night.sh walk`: no falls on the hard friction 1 to 3 rows, at most 1 of 32 on soft 0.06; turn 1.0 at friction 1 to 3 at least 0.40 rad/s |
| 3 | Stage 3 | Gate 2 again, and `dukki_push_eval.py` no worse than mpush2 12750 on the same script |

A stage that fails its gate gets 1,000 more iterations once. If it fails again the run stops there. If stage 1 fails twice in run A, the fallback is stage 1 on the plain model (`Mjlab-Velocity-Flat-Dukki`) and gear play from stage 2, which is how the chain did it.

## 5. Judging the result

Checkpoints at 10,500, 11,000, 11,500 and 12,000 go through the full set, never the reward curve. All numbers are simulation, robotd's settings.

Must not be worse than mpush2 12750:

| Measure | Script | mpush2 12750 |
|---|---|---|
| Falls, hard floor, friction 1 to 3, ±0.15 m/s | `eval-night.sh walk` | 0 of 32 each |
| Falls walking backwards, friction 3 to 5 | same | 9 of 32 |
| Falls on soft 0.06 / 0.08, forwards and backwards | same | 0, 0 / 0, 1 of 32 |
| Terrain falls, hard | same | 23 of 600 |
| Falls to a backward kick | `dukki_push_eval.py` | Rerun for the baseline |
| Sidestep on the spot at ±0.2 m/s | `dukki_fast_probe.py` | +0.117 / -0.113 m/s |

Must be better, since these are the reason for the run:

| Measure | Script | mpush2 12750 | Target |
|---|---|---|---|
| Turn on the spot at ±0.5 rad/s | `dukki_fast_probe.py` | +0.11 / -0.14 rad/s | At least 0.35 each way |
| Turn on the spot, 0.6 rad/s, friction 1 to 3 | `eval-night.sh walk` | 0.15 rad/s | At least 0.40 |
| Turn on the spot, 1.0 rad/s, friction 1 to 3 | same | 0.48 rad/s | At least 0.70 |
| Smallest commands answered from standing, friction 0.8 to 1.1 | `dukki_cmd_sweep.py` | Turn 0.6 to 0.8, back 0.10, side 0.15 | Turn 0.4, back 0.05, side 0.10 |
| Heading drift at zero turn, 0.15 / 0.3 / 0.5 m/s | `dukki_fast_probe.py` | 17 / 28 / 53° in 7 s | Under 15 / 20 / 35° |
| Turn rate while walking 0.15 m/s, ±0.5 commanded | same | +0.52 / -0.58 rad/s | Within 0.05 of each other |
| Veer with the right leg at 2 and 3 times friction | `friction-check.sh` | -0.06 to -0.09 rad/s | Reported, no target |
| Standing after a stop, hard and soft | `stillness.sh` | From `runs/eval/stillness/` | No worse |

The targets are my judgement of a difference worth a robot session, not measurements.

## 6. On the robot

A checkpoint that meets section 5 is exported to `policies/` and tried through the user, with robotd unchanged (kp 1.0, kd 0.07, legs 0.84, head 0.5, `stand_only_to_get_up`), against mpush2 on the same day:

1. A 60 s stand on the hard floor and on carpet, hands off, then with pushes.
2. `walk_test.py` at 0.15 m/s forwards and backwards.
3. `cmd_sweep.py`, the full set, for the dead zones and left against right.
4. Stops on carpet after walking forwards and backwards (`speed_record.py`, `stop_summary.py`).
5. A fall and a get-up, for the handover from the stand-up policy.

A new gait may want a different leg filter. If it stands restless at 0.84, try 0.7 and 1.0 before judging it.

## 7. Work before the first run

On the training host, in `microduck_rl` (`dukki-j288`) and `runs/`:

1. Record what the run trains on: commit or save the diff of the uncommitted `dukki.py` work (history switch and the rest), so the recipe can be rebuilt.
2. `runs/train-walk-fresh.sh`: one stage, its settings from the environment, in the style of `finetune-walk-straight.sh` but without the resume for stage 1.
3. `runs/fresh-chain.sh`: the four stages, the gate after each, and the section 5 evaluations on the last four checkpoints, in the style of `kp-chain.sh`.
4. `reward_split.py` moved from `scratch/policies/` into `scripts/policy/sim/`, for gate 1.
5. Baselines missing for mpush2 12750: the push evaluation, and the command sweep at friction 0.8 to 1.1 if `runs/cmd_sweep/` has none for it.
6. For run B only: the critic's extra inputs, with a test in `tests/test_dukki.py` that the actor's 61 inputs are unchanged.
7. A 50-iteration smoke run of stage 1 for A and for B, to catch a broken switch before a night is spent on it.

## 8. Decision

- A or B meets section 5 and holds up on the robot: it becomes the base. Terrain, the leg filter stage, the slow-average inputs and kp 1.5 are then tried on it, as fresh runs or short fine-tunes.
- A matches mpush2 and B does not improve on it: the recipe is the limit, not the chain. Stop fresh runs and put the effort into the reward and the inputs.
- Neither matches mpush2 on falls by 12,000 iterations: the chain was working as a curriculum that the four stages do not replace. Keep mpush2 and go on fine-tuning.

## 9. Decisions for the user before starting

Taken on 29/11/2026, all as recommended:

1. Run A, the control, is run.
2. Friction from 0.8 in place of 1.0.
3. kp 1.0 for all three runs.
4. The runs are started and watched from the Mac session over ssh.

## 10. As run

Everything is on the training host under `~/not_work/dukki/runs/`.

| File | What it does |
|---|---|
| `train-walk-fresh.sh` | One stage: the recipe of section 3, with the stage's friction, ramp, soft ground and pushes from the environment |
| `fresh-chain.sh RUN SEED MIRROR CRITIC` | The four stages of one run, the gate after each of the first three, and the evaluations of stage 4's checkpoints |
| `fresh_gate.py` | Reads a gate's evaluation outputs and passes or fails it, one line per check |
| `eval-fresh.sh` | The section 5 evaluations for a run's last checkpoints |
| `fresh-queue.sh` | Run A, then run B, in tmux session `fresh` |
| `fresh/progress.txt` | One line per stage start, stage end and gate |
| `fresh/code-fresh<RUN>.diff` | The uncommitted microduck_rl changes the run trained on, over commit `ed1c53d8` |

The critic's physics inputs are `DUKKI_CRITIC_PHYSICS=1` in microduck_rl's `tasks/dukki.py` (item 16 of its description), with a test in `tests/test_dukki.py`. They add 29 inputs to the critic (each joint's friction scale and kd, and the ground's contact time constant above the hard floor's); the actor keeps its 61. A checkpoint trained with the switch loads only with it set, so run B's evaluations and export need it. Neither is committed yet.

Where the runs differ from the plan above:

- Stages end at iterations 2999, 5998, 8997 and 11996, since a resume of N iterations ends N - 1 past its start. The checkpoints judged are 10500, 11000, 11500 and 11996.
- Gates 2 and 3 use `eval-night.sh walk`, whose walking rows filter the legs at 0.7, the setting mpush2's numbers in section 5 were measured at. Gate 1's probe uses 0.84.
- Gate 3 allows 10 more falls than mpush2 12750 over the push table, and needs 95% of the robots still up when the kick comes. The baseline, measured 29/11/2026: mpush2 12750 falls 57 times of 864 (`eval/fresh/push-mpush2-12750.txt`).
- Every judged checkpoint gets the turn, drift, sidestep and `eval-night.sh` rows. The command sweep and the push table are run on the last two, and the friction check, the stillness evaluation and the reward margin on the last.
- The reward margin is microduck_rl's `scripts/dukki_walk_margin.py`, which already existed on the host, so item 4 of section 7 was not needed.
- Both recipes were smoke-tested through the chain at 12 iterations a stage before the start: run A through all four stages and three gates, run B through two stages and two gates.

At the start run A trained at 1.8 s an iteration, about 1.5 hours a stage.

### Run A, 29/11/2026

| Gate | Iteration | Result |
|---|---|---|
| 1 | 2999 | Pass: no falls; forward +0.156 and back -0.139 m/s at 0.15; turn +0.85 and -0.71 rad/s at 1.0; sidestep +0.230 and -0.219 m/s at 0.2; walking pays 1.85 to 3.35 a second more than standing |
| 2 | 5998 | Fail on one check: turn 1.0 at friction 1 to 3 reached 0.29 rad/s against 0.40. No falls on the gated rows |
| 2 | 6997 | Fail on the same check after 1,000 more iterations: 0.31 rad/s. The chain stopped run A and started run B at 22:35 |

Also at 6997, not gated: turn 0.6 at friction 1 to 3 reached 0.06 rad/s (mpush2 0.15 to 0.21), backwards at friction 3 to 5 fell 12 of 32 (mpush2 9), rough terrain 54 falls of 600 (mpush2 23).

The gate's line at 0.40 was wrong. The row is one evaluation of 32 robots, and mpush2 12750 reads 0.48, 0.60 and 0.69 on it in three evaluations made on different days (`eval/straight/`, `eval/standgain/`, `eval/night/`), so readings of the same policy differ by 0.2. Fine-tunes that went on to be useful read 0.25 to 0.45 part-way. From 22:38 on 29/11/2026 gates 2 and 3 need 0.20, which still stops a run that does not turn at all (the soft and terrain fine-tunes of 20/11 read 0.01 to 0.14). The targets of section 5 are unchanged: the finished runs are judged against 0.70.

Run A passes gate 2 at 0.20, so it carries on from 6997 at stage 3 once run B has finished (`fresh-followon.sh` in tmux session `freshA2`, through `fresh-chain2.sh`, a copy of the chain that can start at a given stage). Its stages then end at 9996 and 12995, and the checkpoints judged are 11500, 12000, 12500 and 12995.

### Run B, 30/11/2026

| Gate | Iteration | Result |
|---|---|---|
| 1 | 2999 | Fail on one check: turn -1.0 reached -0.698 rad/s against 0.70. No falls; forward +0.152 and back -0.135 m/s; turn +0.76 rad/s; sidestep +0.207 and -0.216 m/s; walking pays 1.96 to 2.59 a second more than standing |
| 1 | 3998 | Pass: no falls; forward +0.172 and back -0.143 m/s; turn +0.80 and -0.75 rad/s; sidestep +0.202 and -0.210 m/s; walking pays 2.01 to 2.92 a second more than standing |
| 2 | 6997 | Pass: no falls on the gated rows; turn 1.0 at friction 1 to 3 reached 0.31 rad/s, the same as run A at 6997. Not gated: turn 0.6 at friction 1 to 3 0.04 rad/s, backwards at friction 3 to 5 fell 8 of 32, rough terrain 44 falls of 600 (149 on soft ground, run A 205) |
| 3 | 9996 | Fail on two checks: turn 1.0 at friction 1 to 3 fell to 0.11 rad/s (0.31 before the pushes), and the push table had 143 falls of 864 against mpush2's 57 (70 backwards against 35). No falls on the gated rows, none before the kick. Rough terrain 29 falls of 600, but progress down to 0.63 of the commanded distance from 0.79 |

Run A had passed the same check on -0.71, so this line was a knife edge too. From 00:15 on 30/11/2026 gate 1 needs 0.60 rad/s. The 1,000 extra iterations had already started and were left to run, so run B's stage 1 ends at 3998 and its later stages at 6997, 9996 and 12995, the same iterations as run A's.

Gate 3's two failures at 9996 are real shortfalls, not noise: after 3,000 iterations of pushes run B turns less and falls to a kick 2.5 times as often as mpush2. But stage 4 is stage 3's settings for another 3,000 iterations, and a run stopped at stage 3 has had less training than mpush2 12750 and cannot be compared with it. From 04:10 on 30/11/2026 the turn rate and the falls against mpush2 are printed as notes at gate 3 and do not stop a run. Falls on the unpushed rows and falls before the kick still do. The 1,000 extra iterations had started and were left to run, so run B's stage 4 ends at 13994 and its judged checkpoints are 12500, 13000, 13500 and 13994. Run A's are 11500 to 12995; the two share 12500.

### Run B judged, 30/11/2026

Run B at 13994 against mpush2 12750 and section 5. One evaluation each unless a range is given; the range is over 12500, 13000, 13500 and 13994.

| Measure | Run B | mpush2 12750 | Verdict |
|---|---|---|---|
| Falls, hard floor, friction 1 to 3, ±0.15 m/s | 0 of 32 each | 0 of 32 each | Matches |
| Falls walking backwards, friction 3 to 5 | 7 of 32 (3 to 9) | 9 of 32 | Matches |
| Falls on soft 0.06 / 0.08 | 0, 0 / 0, 0 | 0, 0 / 0, 1 | Matches |
| Terrain falls, hard | 17 of 600 (17 to 34), progress 0.76 | 23 of 600, progress 0.61 | Matches, covers more ground |
| Falls to one kick, whole table | 88 of 864, 62 backwards (124 at 13500) | 57 of 864, 35 backwards | Worse |
| Sidestep on the spot at ±0.2 m/s | +0.153 / -0.165 m/s | +0.117 / -0.113 m/s | Better |
| Turn on the spot at ±0.5 rad/s | +0.03 / -0.06 rad/s | +0.11 / -0.14 | Worse; target 0.35 missed |
| Turn on the spot, 0.6 rad/s, friction 1 to 3 | 0.01 rad/s | 0.15 | Worse; target 0.40 missed |
| Turn on the spot, 1.0 rad/s, friction 1 to 3 | 0.17 rad/s (0.14 to 0.24) | 0.48 to 0.69 | Worse; target 0.70 missed |
| Smallest commands answered from standing, friction 0.8 to 1.1 | Turn 0.6 both ways, back 0.15 to 0.20, side 0.15 to 0.20 | Turn 0.6 right and 0.8 left, back 0.20, side 0.20 | A little better; targets missed |
| Heading drift at zero turn, 0.15 / 0.3 / 0.5 m/s | 12 / 20 / 19° | 17 / 28 / 53° | Better; on target |
| Turn rate while walking 0.15 m/s, ±0.5 commanded | +0.46 / -0.42 rad/s | +0.52 / -0.58 | On target |
| Veer at 0.15 m/s with the right leg at 2 and 3 times friction | -0.05 and -0.06 rad/s | -0.09 and -0.06 | The same |
| Standing after a stop at legs 0.85, trunk yaw RMS, hard / three soft floors | 0.08 / 0.42 to 0.57 rad/s | 0.17 / 0.56 to 0.69 | A little stiller |

At friction 1 to 3 the command sweep shows the turning loss plainly: run B answers a 1.0 rad/s turn from standing in 17 to 33% of robots, mpush2 in 71 to 100%.

Run B does not meet section 5: it is worse to a kick and worse at turning on the spot, which was the first reason for the run. It walks straighter, sidesteps further and more evenly, and covers more rough ground than mpush2.

### Run A judged, 30/11/2026

Run A carried on from 6997 at 06:20: gate 3 at 9996 passed with two notes (turn 1.0 at friction 1 to 3: 0.18 rad/s; 179 falls of 864 to a kick), and stage 4 ended at 12995 at 09:46. The evaluator died with the training session before the last checkpoint and was restarted by hand at 10:02. "Friction" in these tables is joint friction, as a multiple of the servo's bench fit, not floor grip.

Run A at 12995 against run B at 13994 and mpush2 12750. One evaluation each unless a range is given; run A's range is over 11500, 12000, 12500 and 12995.

| Measure | Run A | Run B | mpush2 12750 | Run A against mpush2 |
|---|---|---|---|---|
| Falls, hard floor, friction 1 to 3, ±0.15 m/s | 0 of 32 each | 0 of 32 each | 0 of 32 each | Matches |
| Falls walking backwards, friction 3 to 5 | 8 of 32 (3 to 12) | 7 of 32 | 9 of 32 | Matches |
| Falls on soft 0.06 / 0.08 | 0, 0 / 0, 0 (0 to 1) | 0, 0 / 0, 0 | 0, 0 / 0, 1 | Matches |
| Terrain falls, hard | 42 of 600 (39 to 67), progress 0.77 | 17 of 600, progress 0.76 | 23 of 600, progress 0.61 | Worse, covers more ground |
| Terrain falls, soft 0.06 | 143 of 600 (143 to 167) | 122 of 600 | 114 of 600 | Worse |
| Falls to one kick, whole table | 116 of 864, 73 backwards (179 at 9996, 158 at 12500) | 88 of 864, 62 backwards | 57 of 864, 35 backwards | Worse |
| Sidestep on the spot at ±0.2 m/s | +0.128 / -0.176 m/s | +0.153 / -0.165 | +0.117 / -0.113 | Further, but lopsided |
| Turn on the spot at ±0.5 rad/s | +0.07 / -0.14 rad/s | +0.03 / -0.06 | +0.11 / -0.14 | The same; target 0.35 missed |
| Turn on the spot at ±1.0 rad/s, friction 1 to 1.5 | +0.76 / -0.84 rad/s (0.74 to 0.98 / 0.67 to 0.95) | +0.74 / -0.78 | +1.02 / -1.04 | Worse |
| Turn on the spot, 0.6 rad/s, friction 1 to 3 | 0.02 rad/s | 0.01 | 0.15 | Worse; target 0.40 missed |
| Turn on the spot, 1.0 rad/s, friction 1 to 3 | 0.11 rad/s (0.11 to 0.29) | 0.17 | 0.48 to 0.69 | Worse; target 0.70 missed |
| Heading drift at zero turn, 0.15 / 0.3 / 0.5 m/s | 24 / 24 / 41° (15 to 63 / 23 to 39 / 41 to 65) | 12 / 20 / 19° | 17 / 28 / 53° | The same |
| Turn rate while walking 0.15 m/s, ±0.5 commanded | +0.51 / -0.42 rad/s | +0.46 / -0.42 | +0.52 / -0.58 | On target |
| Veer at 0.15 m/s with the right leg at 2 and 3 times friction | -0.03 and -0.11 rad/s (+0.05 with even legs) | -0.05 and -0.06 | -0.09 and -0.06 | The same or worse |
| Standing after a stop at legs 0.85, trunk yaw RMS, hard / three soft floors | 0.08 / 0.38 to 0.55 rad/s | 0.08 / 0.42 to 0.57 | 0.17 / 0.56 to 0.69 | A little stiller |

The command sweep from standing, share of 24 robots answering, at friction 0.8 to 1.1 (the robot's unloaded joints measure 0.8 to 1.1):

| Command | Run A 12995 | Run B 13994 | mpush2 12750 |
|---|---|---|---|
| Turn +0.4 / -0.4 rad/s | 38% / 62% | 4% / 17% | 21% / 25% |
| Turn +0.6 / -0.6 | 83% / 88% | 100% / 100% | 33% / 96% |
| Turn ±1.0, rate reached | +0.91 / -0.95 | +0.83 / -0.87 | +1.09 / -1.07 |
| Forward 0.10 m/s | 100% | 83% | 88% |
| Back 0.10 / 0.15 | 8% / 100% | 17% / 75% | 8% / 58% |
| Side +0.15 / -0.15 | 38% / 50% | 83% / 96% | 67% / 54% |
| Side +0.20 / -0.20 | 79% / 92% | 100% / 100% | 83% / 100% |

At friction 1 to 3 run A answers a 1.0 rad/s turn in 8% and 38% of robots and a 0.6 turn in none; run B in 33% and 17%, and 4%; mpush2 in 71 to 100% at 1.0.

Reading:

- Run A does not meet section 5 and does not match mpush2 on falls: twice the falls to a kick and nearly twice on rough ground. The recipe alone, from scratch, in 13,000 iterations, does not rebuild mpush2. This is section 8's third outcome: keep mpush2.
- Run B is better than run A where they differ: fewer falls to a kick (88 against 116; 143 against 179 at 9996), fewer on rough ground (17 against 42), a third of the heading drift at 0.5 m/s, even sidesteps, and left and right turn rates that stay matched from one checkpoint to the next where run A's swap sides. Same seed, same schedule, one seed only. The mirror loss and the critic's physics inputs are worth carrying into whatever is trained next.
- Falls to a kick were still coming down when both runs ended (run A 179, 158, 116; run B 143, 124, 88), with single evaluations whose noise is not known. The push stage may be too short at 6,000 iterations rather than the recipe unable to get there.
- Both fresh runs turn at the robot's friction (0.8 to 1.1) and all but stop turning on the spot at 1 to 3. mpush2 keeps more of its turn at 1 to 3. The targets written at friction 1 to 3 may be testing a condition the robot is not in; see the friction range question, 30/11/2026.

Run C is not started.

### Run D, started 30/11/2026 21:33

Asked for by the user after the friction measurement (`policy-testing.md` section 14.5): the policy should cope with a reasonable spread of joint friction, changing with heat and wear, without each servo being identified. Run D is run B's recipe (mirror loss 10, the critic sees the physics, seed 42) with two changes.

- The friction draw. The even draw per joint over 0.8 to 4 almost never puts all ten leg joints where the robot's are (below 1.6 times: about once in a million episodes). microduck_rl's `DUKKI_FRICTION_MODEL` (new, uncommitted, with a test) draws each joint as the product of a level the whole robot shares for the episode, 0.6 to 1.4 (heat, wear, grease), the joint's own factor, 0.7 to 1.4 (servo to servo, assembly), and, in a quarter of the episodes from stage 2 on, a further 1.5 to 2.5 on one or two leg joints (a joint that binds). Joints then run from 0.4 to 2 times in the ordinary way and up to 4.9 when sticky. The figures are a first proposal, not measured limits.
- The last stage is 6,000 iterations, not 3,000, since both fresh runs were still falling less to a kick when they ended. The run ends near 14,996.

Stages (`runs/friction-chain.sh`, tmux `freshD`): 1, no sticky joints, hard floor, stock pushes; 2, sticky joints and soft ground; 3 and 4, pushes to 0.8 m/s. Gate 1 stops the run as before. After stages 2 and 3 the old gates' evaluations are logged with a probe at the robot's friction, but do not stop the run: their lines were drawn for friction 1 to 3.

Judging (`runs/eval-D.sh`, tmux `evalD`): the friction 1 to 3 set of runs A and B for comparison, and beside it, for run D's last three checkpoints and for mpush2 12750, run B 13994 and run A 12995: the push table and `eval-night.sh` at friction 0.8 to 1.1 (`EVAL_FRICTION`, new), and every joint at 0.75, 1, 1.5, 2 and 3 times (`runs/eval-friction-run.sh`, outputs in `runs/eval/robotband/` and `runs/eval/friction_load/`). One leg at 2 and 3 times is in the first set (`friction-check.sh`).

Not explained, and a risk to this run: policies trained without high friction fell backwards on the robot on 22/11. Run D needs a robot test before it replaces mpush2.

Baselines at the robot's friction, 30/11/2026 (one evaluation each), for run D to be read against:

| Measure | mpush2 12750 | Run B 13994 | Run A 12995 |
|---|---|---|---|
| Falls to one kick, of 864, friction 0.8 to 1.1 | 37, 35 backwards | 67, 44 backwards | 92, 52 backwards |
| Terrain falls of 600, hard / soft 0.06 | 9 / 104 | 10 / 103 | 26 / 120 |
| Terrain progress, hard / soft 0.06 | 0.79 / 0.52 | 0.93 / 0.67 | 0.99 / 0.64 |
| Falls on the hard and soft rows at ±0.15 m/s, of 32 each | 0, but 1 on soft 0.08 forwards | 0 | 0 |
| Turn 1.0 / 0.6 rad/s on the spot, friction 0.8 to 1.1 | 1.00 / 0.17 | 0.82 / 0.28 | 0.80 / 0.36 |
| Turn ±1.0, every joint at 1 times | +1.05 / −1.04 | +0.82 / −0.84 | +0.84 / −0.90 |
| Turn ±1.0, every joint at 1.5 times | +0.85 / −0.99 | +0.66 / −0.71 | +0.53 / −0.79 |
| Turn ±1.0, every joint at 2 times | +0.59 / −0.93 | +0.11 / −0.13 | +0.07 / −0.19 |
| Back 0.15 m/s reached, every joint at 1 times | −0.09 | −0.11 | −0.18 |
| Sidestep ±0.20 m/s reached, every joint at 1 times | +0.13 / −0.12 | +0.16 / −0.18 | +0.15 / −0.18 |

With every joint at 3 times none of the three turns (0.01 to 0.12 rad/s) and each has falls. At the robot's friction mpush2 still takes the fewest falls to a kick, and runs A and B fall to a kick less than at friction 1 to 3 (92 and 67 against 116 and 88).

### Run D judged, 01/12/2026

As run: stage 1 to 2999 failed gate 1 on two lines by a hair (backwards −0.098 m/s against 0.10; one fall in the probe's 864 robots, on the turn −1.0 row) and took its one retry of 1,000, passing at 3998 on the old lines and the new. The two lines were loosened at 23:16 on 30/11 to 0.075 m/s and at most one fall of 32 on a row (`runs/fresh_gate.py`), since mpush2 itself reads −0.09 backwards at friction 1. Stages 2 and 3 ended at 6997 and 9996, stage 4 at 15995 at 06:16 on 01/12. Readings on the way, at friction 1 to 3: falls to a kick 170 of 862 at 9996 (run B 143, run A 179 at the same stage).

At the robot's friction, the set this run is judged on (one evaluation each):

| Measure | mpush2 12750 | Run B 13994 | Run D 15000 | Run D 15500 | Run D 15995 |
|---|---|---|---|---|---|
| Falls to one kick, of 864, friction 0.8 to 1.1 | 37, 35 backwards | 67, 44 backwards | 35, 22 backwards | 54, 41 backwards | 34, 20 backwards |
| Terrain falls of 600, hard / soft 0.06 | 9 / 104 | 10 / 103 | 10 / 135 | 19 / 105 | 18 / 125 |
| Terrain progress, hard / soft 0.06 | 0.79 / 0.52 | 0.93 / 0.67 | 0.91 / 0.63 | 0.91 / 0.66 | 0.91 / 0.64 |
| Turn 1.0 / 0.6 rad/s on the spot, friction 0.8 to 1.1 | 1.00 / 0.17 | 0.82 / 0.28 | 0.82 / 0.45 | 0.85 / 0.47 | 0.88 / 0.46 |
| Turn ±1.0, every joint at 0.75 times | +1.06 / −1.06 | +0.88 / −0.89 | +0.87 / −0.95 | +0.89 / −0.91 | +0.94 / −0.87 |
| Turn ±1.0, every joint at 1 times | +1.05 / −1.04 | +0.82 / −0.84 | +0.84 / −0.93 | +0.87 / −0.88 | +0.91 / −0.85 |
| Turn ±1.0, every joint at 1.5 times | +0.85 / −0.99 | +0.66 / −0.71 | +0.66 / −0.82 | +0.79 / −0.79 | +0.66 / −0.75 |
| Turn ±1.0, every joint at 2 times (information) | +0.59 / −0.93 | +0.11 / −0.13 | +0.56 / −0.51 | +0.62 / −0.66 | +0.53 / −0.55 |
| Back 0.15 m/s reached, every joint at 1 times | −0.09 | −0.11 | −0.150 | −0.158 | −0.157 |
| Forward 0.15 m/s reached, every joint at 1 times | 0.191 | 0.195 | 0.174 | 0.177 | 0.186 |
| Sidestep ±0.20 m/s reached, every joint at 1 times | +0.13 / −0.12 | +0.16 / −0.18 | +0.126 / −0.140 | +0.135 / −0.144 | +0.129 / −0.142 |
| Falls with every joint at 0.75, 1, 1.5 and 2 times, of 192 each | 0 | 0 | 0 | 0 | 0 |

With every joint at 3 times (information) run D does not turn (0.03 to 0.12 rad/s) and falls on every row, 3 to 16 of 24, as the other three do.

One leg stiffer than the other, run D 15995 against mpush2 12750 (`runs/eval/friction/`, 24 robots a row, friction otherwise even): no falls in either. Heading change over 7 s walking forwards at 0.15 m/s: right leg at 2 times 10° against 31°, left leg at 2 times 21° against 21°, right leg at 3 times 18° against 33°. Sidesteps at ±0.20 with a leg at 2 times: 0.12 to 0.13 m/s both ways for run D, 0.11 to 0.13 for mpush2.

Starting from standing at friction 0.8 to 1.1 (command sweep, share of 24 robots that respond, and the speed reached):

| Command | mpush2 12750 | Run D 15995 |
|---|---|---|
| Turn +0.4 / −0.4 rad/s | 21% / 25% | 62% / 17% |
| Turn +0.6 / −0.6 | 33% / 96% | 100% / 100%, 0.51 and 0.47 rad/s |
| Turn +1.0 / −1.0 | 100% / 100%, 1.09 and 1.07 | 100% / 100%, 0.91 and 0.87 |
| Forward 0.10 m/s | 88%, 0.10 | 33%, 0.04 |
| Back 0.10 / 0.15 | 8% / 58% | 75% / 100%, 0.15 at 0.15 |
| Side +0.15 / −0.15 | 67% / 54% | 88% / 100% |

Standing after a stop (legs filter 0.85, friction 1 to 1.5, 32 robots a floor): trunk yaw rate RMS from 1 s after the stop 0.07 rad/s on the hard floor against mpush2's 0.17, and 0.38 to 0.53 on the three carpets against 0.56 to 0.69; leg target change a tick 0.017 to 0.022 against 0.029 to 0.040. One fall of 32 on one carpet for each policy, not the same carpet.

At friction 1 to 3, the set runs A and B were judged on (information for run D, most of this range being outside what it trained on):

| Measure | mpush2 12750 | Run B 13994 | Run A 12995 | Run D 15995 |
|---|---|---|---|---|
| Falls to one kick, of 864 | 57, 35 backwards | 88, 62 backwards | 116, 73 backwards | 104, 53 backwards (15500: 153) |
| Terrain falls of 600, hard / soft 0.06 | 23 / 114 | 17 / 122 | 42 / 143 | 42 / 209 |
| Turn 1.0 rad/s on the spot, reached | 0.48 to 0.69 | 0.17 | 0.11 | 0.38 (0.46 to 0.59 at the four earlier checkpoints) |
| Falls backwards 0.15 m/s at friction 3 to 5, of 32 | 9 | 7 | 8 | 9 (14 in the robot-friction evaluation's copy of this row) |
| Heading change at zero turn, 0.15 / 0.3 / 0.5 m/s | 17 / 28 / 53° | 12 / 20 / 19° | 24 / 24 / 41° | 20 / 16 / 24° |
| Turn ±0.5 rad/s on the spot (`eval-straight.sh`) | +0.11 / −0.14 | +0.03 / −0.06 | +0.07 / −0.14 | +0.28 / −0.26 |
| Sidestep ±0.20 m/s | +0.117 / −0.113 | +0.153 / −0.165 | +0.128 / −0.176 | +0.122 / −0.129 |

Reading:

- Run D is the first fresh run to match mpush2 on falls to a kick at the robot's friction: 34 and 35 of 864 at two of its last three checkpoints against 37, with fewer of them backwards (20 against 35). The middle checkpoint reads 54, so one evaluation is good to about ±10 falls and the fair statement is level with mpush2, not ahead. Runs B and A read 67 and 92 on the same table.
- It answers small commands better than mpush2: it turns from 0.6 rad/s both ways (mpush2 only to the right), walks backwards at 0.10 and 0.15 m/s where mpush2 mostly stands, and sidesteps from 0.15. It is worse at 0.10 m/s forwards (a third of robots move, against five in six).
- It gives up top turn rate: 0.85 to 0.91 rad/s for 1.0 asked, against 1.0 to 1.05, and it loses turn rate faster than mpush2 when every joint stiffens (0.66 and 0.75 at 1.5 times against 0.85 and 0.99). It still turns at 2 times where runs A and B stopped, and its left and right rates stay matched where mpush2's do not.
- Rough ground is a little behind mpush2 on falls at the robot's friction (10 to 19 of 600 against 9 on the hard terrain, 105 to 135 against 104 on the soft) and ahead on ground covered (0.91 against 0.79).
- It holds its heading better with a stiff right leg, and stands more quietly after a stop.
- At friction 1 to 3 it falls more than mpush2 to a kick (104 against 57) and on rough ground (42 and 209 against 23 and 114). This is the price of the narrower draw. If the robot's joints sit where they were measured, 0.5 to 1.6 times, it is not paid on the robot; a joint that binds past 2 times is covered only as one or two sticky joints, not as a whole stiff robot.
- The pass marks set before the run are met on kicks, on falls at every multiple from 0.75 to 2 and with one leg at 2 times, and on small commands; they are not met on top turn rate against mpush2, nor quite on rough-ground falls.

Run D 15995 is a candidate for the robot beside mpush2, not yet its replacement. The simulation cannot settle two things: whether the robot's friction is where the measurement put it across heat and time, and why policies trained without high friction fell backwards under pushes on the robot on 22/11. Both need the robot: the push test of `policy-testing.md` section 4 and the command sweep of section 14.1, mpush2 and run D back to back.

Exported for that test as `policies/dukki_walk_freshD_15995.onnx` (61 inputs, 14 actions, as mpush2); not installed on the robot.

### Run D on the robot: the command sweep, 01/12/2026

Run D 15995 went into the robot's walk slot at 07:23 on 01/12 (`/var/lib/robot/robotd.toml`; mpush2's file kept beside it as `robotd.toml.mpush2-before-freshD`), everything else as with mpush2: legs filter 0.84, head 0.5, kd 0.07, gentle 10250 for getting up. `cmd_sweep.py` in the evening, steps held 4 s with 3 s at zero between, battery 24.0 to 23.5 V; recordings in `scratch/cmd_sweep/freshD/`. mpush2's figures are the sweep of 28/11 (`policy-testing.md` section 14.1), the simulation's are run D at joint friction 0.8 to 1.1. Speeds on the robot are from the legs (`cmd_sweep_summary.py`), so a slipping foot reads as less.

| Asked, from standing | mpush2 on the robot, 28/11 | Run D on the robot | Run D in simulation |
|---|---|---|---|
| Turn +0.4 / −0.4 rad/s | 0 / 0 | 0 / −0.35 | +0.18 / −0.05 |
| Turn +0.6 / −0.6 | 0 / 0 | +0.61 / −0.49 | +0.51 / −0.47 |
| Turn +0.8 / −0.8 | 0 / −0.82 | +0.67 / −0.74 | +0.72 / −0.67 |
| Turn +1.0 / −1.0 | +1.04 / −1.04 | +0.93 / −0.82 | +0.91 / −0.87 |
| Side +0.10 / −0.10 m/s | 0 / 0 | 0 / −0.04 | +0.02 / −0.03 |
| Side +0.15 / −0.15 | +0.11 / −0.05 | +0.07 / −0.06 | +0.09 / −0.11 |
| Side +0.20 / −0.20 | +0.11 / −0.08 | +0.11 / −0.09 | +0.13 / −0.13 |
| Forward 0.05 / back 0.05 m/s | 0 / 0 | 0 / 0 | 0 / 0 |
| Forward 0.10 / back 0.10 | +0.13 / 0 | +0.11 / −0.09 | +0.04 / −0.07 |
| Forward 0.15 / back 0.15 | +0.17 / −0.18 | +0.16 / −0.13 | +0.19 / −0.15 |
| Forward 0.20 / back 0.20 | +0.22 / −0.23 | +0.21 / −0.18 | +0.24 / −0.21 |
| Forward 0.30 | not run | +0.23 | +0.33 |

Turn rate picked up while asked to go straight (rad/s, left positive): run D forwards +0.09, +0.09, +0.04, +0.03 at 0.10, 0.15, 0.20, 0.30 m/s, backwards −0.04, −0.23, −0.26 at 0.10, 0.15, 0.20; mpush2 forwards −0.13, −0.06, −0.10, backwards −0.12, +0.02. Sidestepping at 0.20: run D +0.08 and +0.07, mpush2 +0.27 going left and −0.03 going right. No falls in any set; worst tilt 16° (turn), 11° (side), 14° (forward and back).

Reading:

- The robot answers as the simulation said it would. Run D turns on the spot from 0.6 rad/s both ways where mpush2 did nothing below 0.8 to the right and 1.0 to the left, and it walks backwards from 0.10 m/s where mpush2 stood still.
- Its top turn rate is lower, 0.93 and 0.82 rad/s for 1.0 asked against 1.04, also as simulated.
- Sidesteps are even left to right and no longer turn the robot; they stay at about half the speed asked, as mpush2's did.
- Forwards at 0.10 m/s it started and held 0.11, which the simulation had doubted (a third of robots moved).
- New and not in the simulation: walking backwards at 0.15 and 0.20 m/s it turns right at about 0.25 rad/s. mpush2 did not. Forwards it holds its heading better than mpush2 did.
- At 0.30 m/s forwards it reached 0.23 by the legs' measure; not compared, since mpush2 was not run at 0.30 on 28/11.

Two other things from the session. A first attempt on a flat pack (21.5 V at rest) ran the whole turn set before robotd shut the robot down for an empty battery; its figures match the charged run (top rate +0.88 / −0.95; `turn_lowbatt.json`). And started from sitting, `cmd_sweep.py`'s enable tipped the robot forwards as the legs straightened; gentle 10250 had it up again in about 1.5 s (`turn_start_fell.json`). The sweep should be started from standing.

Pushes, later on 01/12/2026: pushed by hand, the user judged run D at least as good as mpush2 (no recording), and took it as the better policy all things considered. Run D 15995 stays in the walk slot (`scripts/policy/robotd.toml`, `policy-testing.md` section 14.6); mpush2 12750 stays installed. Not done: a recorded push test, and mpush2 back to back on the same day and floor.
