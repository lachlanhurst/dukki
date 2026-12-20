# Dukki policies

Every policy exported for the robot, as ONNX, copied from the robot's `/opt/robot/policies/dukki/` (and two that only ever went as far as the training host) on 26/11/2026. Each was exported from a microduck_rl (`dukki-j288`) checkpoint with `scripts/export.py`, which bakes the observation normaliser in; the run is also in each file's `run_path` metadata. The training checkpoints themselves stay on the training host, under `microduck_rl/logs/rsl_rl/` (not in git).

To install one, copy it to `/opt/robot/policies/dukki/` on the robot and point a slot at it in `/var/lib/robot/robotd.toml` (`scripts/policy/robotd.toml` is the copy in this repository). All take the same 61 inputs and give 14 actions. The policy log is `docs/policy-testing.md`.

## On the robot now

| File | Slot | Run (`logs/rsl_rl/...`) | Notes |
|---|---|---|---|
| `dukki_walk_bodyB_20991.onnx` | `walk`, also standing still, on trial from 20:30 on 19/12/2026 | `velocity/2026-12-19_17-15-23_dukki-walk-bodyB` | softJ 19492 fine-tuned 1,500 iterations to follow a body pose while it stands: it leans (on the robot 7° forward and back, about 3° to a side, of 8 asked) and crouches (13 mm of 20), softJ held everywhere else; falls more to a hard kick while crouched; for a duck that moves its body when it talks (policy-testing.md section 17) |
| `dukki_walk_softJ_19492.onnx` | `walk` from 12/12 to 19/12/2026, kept as the way back | `velocity/2026-12-11_20-13-55_dukki-walk-softJ` | nohopF 18493 fine-tuned 1,000 iterations to put its feet down softly, with the head and the standing posture held to nohopF's (policy-testing.md section 16) |
| `dukki_walk_freshD_15995.onnx` | `walk` from 01/12 to 06/12/2026, still installed | `velocity/2026-12-01_02-59-22_dukki-walk-freshD-s4` | Run D: from scratch, mirror loss, joint friction drawn around the robot's own (0.4 to 2 times, one or two sticky joints); on the robot from 01/12/2026; legs filter 0.84 (policy-fresh-run-plan.md section 10) |
| `dukki_walk_nohopF_18493.onnx` | `walk` from 06/12 to 12/12/2026, still installed | `velocity/2026-12-05_18-33-21_dukki-walk-nohopF` | Run D 15995 fine-tuned 2,500 iterations with a cost on the time with no sole on the floor (`DUKKI_NO_FLIGHT=-20`), so the contact odometry stops losing distance at each step; on the robot from 06/12/2026 for a first pad session (mapping-study.md sections 12 and 13) |
| `dukki_standup_softer_10750.onnx` | `stand`, getting up only | `microduck_stand/2026-12-01_20-34-20_dukki-standup-softer-kp1-kdr` | gentle 10250 fine-tuned with the trunk-rate penalty from 4 rad/s and joint friction drawn around the robot's own: a softer, slower get-up; on the robot from 01/12/2026 (policy-testing.md section 14.8) |
| `dukki_sitstand_still50_11749.onnx` | `sitstand` | `microduck_sitstand/2026-12-02_07-51-25_dukki-sitstand-still50-kp1-kdr` | softcap2 10250 fine-tuned with costs on the soles' speed and the trunk's yaw rate: shuffles about half as much at the start of a sit or rise, rises at about 2.6 rad/s; on the robot from 02/12/2026 (policy-testing.md section 14.10) |
| `dukki_jump_gearplay_11000.onnx` | skill `jump`, on X | `dukki_jump/2026-11-25_17-18-43_dukki-jump-gearplay-kp1-kdr` | the jump on the gear-play recipe |

## Candidates, not yet on the robot

| File | Run (`logs/rsl_rl/...`) | Notes |
|---|---|---|
| `dukki_walk_bodyA_20991.onnx` | `velocity/2026-12-19_16-25-21_dukki-walk-bodyA` | bodyB 20991 (above) without the term for the height: it leans and does not crouch. In the walk slot from 19:45 to 20:30 on 19/12/2026, still installed (section 17) |
| `dukki_sitstand_still200_11749.onnx` | `microduck_sitstand/2026-12-02_08-40-17_dukki-sitstand-still200-kp1-kdr` | The same as still50 with costs four times larger: smoother still, less margin at 2 times friction (rose 81% against 97%); installed on the robot, not tried (section 14.10) |

## Earlier, kept for comparison

| File | Run (`logs/rsl_rl/...`) | Notes |
|---|---|---|
| `dukki_walk_8500.onnx` | `velocity/2026-11-09_09-32-29_dukki-walk-headroll15-kp1-kd0p05` | First walk on the robot; ran away unfiltered (section 4) |
| `dukki_walk_friction_9250.onnx` | `velocity/2026-11-21_20-12-24_dukki-walk-friction-kp1-kd0p05` | Joint friction 1 to 3 times; the robot's walk 21 to 22/11 (section 4) |
| `dukki_walk_robust_9500.onnx` | `velocity/2026-11-21_21-58-34_dukki-walk-robust-kp1-kd0p05` | Encoder offsets and kp spread; fell backwards under pushes (section 4) |
| `dukki_walk_lownoise_10249.onnx` | `velocity/2026-11-21_23-21-31_dukki-walk-lownoise-kp1-kd0p05` | Low action noise; fell backwards under pushes (section 4) |
| `dukki_walk_lownoise_nospread_10000.onnx` | `velocity/2026-11-22_00-06-02_dukki-walk-lownoise-nospread-kp1-kd0p05` | Calmest quiet stand; fell backwards under pushes (section 4) |
| `dukki_walk_slowwalk2_10750.onnx` | `velocity/2026-11-22_11-50-36_dukki-walk-slowwalk2-kp1-kd0p05` | Friction 1 to 5 times, slow walking; twitchy (section 7) |
| `dukki_walk_gearplay_10000.onnx` | `velocity/2026-11-22_16-16-34_dukki-walk-gearplay-kp1-kdr` | Gear play; the robot's walk 22 to 25/11 (section 8) |
| `dukki_walk_msoft2_11750.onnx` | `velocity/2026-11-25_12-34-01_dukki-walk-msoft2-kp1-kdr` | Soft ground, walking paid more than standing; the start of mpush2 |
| `dukki_walk_mterrain2_12500.onnx` | `velocity/2026-11-25_13-38-09_dukki-walk-mterrain2-kp1-kdr` | msoft2 on Dukki's terrain |
| `dukki_walk_mterrain4_12750.onnx` | `velocity/2026-11-25_18-18-00_dukki-walk-mterrain4-kp1-kdr` | msoft2 on Dukki's terrain, turning on the spot on the flat only; never on the robot |
| `dukki_walk_mpush_13249.onnx` | `velocity/2026-11-25_19-29-02_dukki-walk-mpush-kp1-kdr` | msoft2 with bigger pushes, the first try at mpush2; never on the robot |
| `dukki_walk_standgain3_13500.onnx` | `velocity/2026-11-26_17-06-24_dukki-walk-standgain3-kp1-kdr` | mpush2 with a penalty on its standing gain; two falls on carpet (section 13.4) |
| `dukki_walk_mpush2_12750.onnx` | `velocity/2026-11-25_20-36-09_dukki-walk-mpush2-kp1-kdr` | msoft2 11750 fine-tuned with bigger pushes; the robot's walk 25/11 to 01/12 (policy-testing.md sections 2 and 13) |
| `dukki_walk_gain_kp2_14249.onnx` | `velocity/2026-11-28_16-26-20_dukki-walk-gain-kp2` | mpush2 fine-tuned at kp 2.0; runs with policy gain 400 and kd 0.10. Turned on the spot from smaller commands, but no more even left to right (section 14.2) |
| `dukki_standup_gearplay_7499.onnx` | `microduck_stand/2026-11-23_10-09-23_dukki-standup-gearplay-kp1-kdr` | Stand-up with gear play (section 11.1) |
| `dukki_standup_nobc_9250.onnx` | `microduck_stand/2026-11-23_16-32-59_dukki-standup-nobc-kp1-kdr` | Whole-body contact, no expert; the stand slot 23 to 25/11 (section 11.4) |
| `dukki_standup_soft_10250.onnx` | `microduck_stand/2026-11-25_15-25-38_dukki-standup-soft-kp1-kdr` | 9250 fine-tuned on soft ground, before gentle |
| `dukki_standup_gentle_10250.onnx` | `microduck_stand/2026-11-25_16-21-13_dukki-standup-gentle-kp1-kdr` | 9250 fine-tuned on soft ground with a gentler get-up; the stand slot 25/11 to 01/12 (policy-testing.md section 13) |
| `dukki_sitstand_gearplay_9248.onnx` | `microduck_sitstand/2026-11-22_18-31-58_dukki-sitstand-gearplay-kp1-kdr` | The sit-stand slot 22/11 to 02/12 (section 9) |
| `dukki_sitstand_softcap2_10250.onnx` | `microduck_sitstand/2026-12-01_23-51-15_dukki-sitstand-softcap2-kp1-kdr` | 9248 fine-tuned for a softer rise (trunk-rate penalty from 2 rad/s, joint friction drawn around the robot's own); on the robot 02/12, "ok" but shuffled its feet (sections 14.9 and 14.10) |
| `dukki_sitstand_softer_10747.onnx` | `microduck_sitstand/2026-12-01_22-55-51_dukki-sitstand-softer-kp1-kdr` | The same with the penalty from 4 rad/s; never on the robot (section 14.9) |
| `dukki_jump_bonus2_12499.onnx` | `dukki_jump/2026-12-02_14-28-15_dukki-jump-bonus2-kp1-kdr` | 11000 fine-tuned on run D's friction draw with extra pay for height: 47 mm in simulation against 33; on the robot 02/12, "too unbalanced" and not much higher (section 14.11) |
| `dukki_jump_plain_12000.onnx` | `dukki_jump/2026-12-02_13-39-19_dukki-jump-plain-kp1-kdr` | 11000 on run D's friction draw only: 38 mm, steadier head; on the robot 02/12, "no good either" (section 14.11) |
| `dukki_walk_fastD_17000.onnx` | `velocity/2026-12-02_17-00-03_dukki-walk-fastD` | 15995 fine-tuned with forward commands to 0.8 m/s: 0.71 m/s at 0.8 in simulation; never on the robot (section 14.12) |
| `dukki_walk_fastE_19000.onnx` | `velocity/2026-12-02_18-35-59_dukki-walk-fastE` | fastD 17000 fine-tuned with a fifth of commands at 0.5 to 1.0 m/s: 0.87 m/s at 1.0; the walk slot 02 to 04/12 with vx_max 1.0, sometimes fell forwards at full stick (section 14.12) |
| `dukki_walk_fastE_19999.onnx` | `velocity/2026-12-02_18-35-59_dukki-walk-fastE` | The last of the same run: 0.92 m/s at 1.0, turns less on the spot; never tried (section 14.12) |
| `dukki_walk_fastF_20999.onnx` | `velocity/2026-12-03_08-14-26_dukki-walk-fastF` | fastE 19000 fine-tuned with the soles' friction drawn from 0.3: 1.0 m/s at 1.0 and no slip falls to 0.35 in simulation; the walk slot 04/12 with vx_max 1.0, "possibly better" than 19000; needs vx_max 1.0 (section 14.12) |
| `dukki_sitstand_stops_7749.onnx` | `microduck_sitstand/2026-11-21_19-12-02_dukki-sitstand-stops-kp1-kd0p05` | Sat well, fell backwards rising (section 9) |
| `dukki_sitstand_softrise_10500.onnx` | `microduck_sitstand/2026-11-22_21-41-36_dukki-sitstand-softrise-kp1-kdr` | A try at a softer rise from the seat |
