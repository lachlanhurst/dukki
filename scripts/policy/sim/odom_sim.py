#!/usr/bin/env python3
"""robotd's contact odometry against the simulator's truth, by commanded speed (05/12/2026).

On the robot, walls come out 10 to 15 % nearer after a pad-speed walk toward them than odometry predicts,
and the robot ends to the right of where odometry puts it (dukki docs/mapping-study.md). This asks whether
the simulated robot does the same: every command runs at once, ``--per`` robots each, with the robot's
settings (dukki_cmd_sweep.py's); the odometry is infer_policy.py's line-for-line replica of
microduck/odometry, fed the true trunk orientation and the foot sites from the simulator.

    DUKKI_KP=1 DUKKI_KD=0.07 DUKKI_CALIBRATION_SPREAD=0 DUKKI_FRICTION=0.8,1.1 [DUKKI_FOOT_MU=0.5,0.5] \\
        uv run python ../runs/odom_sim.py --checkpoint CKPT --json out.json
"""
from __future__ import annotations

import argparse, json, os, sys

HERE = os.path.expanduser("~/not_work/dukki/microduck_rl/scripts")
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402
import torch  # noqa: E402

import dukki_eval as de  # noqa: E402
import dukki_fast_probe as fp  # noqa: E402,F401
from infer_policy import PyOdometry, load_odom_anchor_sets  # noqa: E402

STAND_S = 3.0
CMD_ALPHA = 0.2


def qmat(q):
    w, x, y, z = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    m = np.empty(q.shape[:-1] + (3, 3))
    m[..., 0, 0] = 1 - 2 * (y * y + z * z); m[..., 0, 1] = 2 * (x * y - w * z); m[..., 0, 2] = 2 * (x * z + w * y)
    m[..., 1, 0] = 2 * (x * y + w * z); m[..., 1, 1] = 1 - 2 * (x * x + z * z); m[..., 1, 2] = 2 * (y * z - w * x)
    m[..., 2, 0] = 2 * (x * z - w * y); m[..., 2, 1] = 2 * (y * z + w * x); m[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return m


def bridge(P, yaw, foot, before=1, after=0, n=4):
    """Bridge the foot change: on the tick of each anchor switch and the one before, advance the trunk by the
    mean of the last ``n`` stance ticks (in the trunk's frame) instead of by what the anchor says."""
    d = np.diff(P, axis=0)
    cs, sn = np.cos(yaw[1:]), np.sin(yaw[1:])
    b = np.c_[d[:, 0] * cs + d[:, 1] * sn, -d[:, 0] * sn + d[:, 1] * cs]
    sw = np.zeros(len(b), bool)
    for k in np.where(foot[1:] != foot[:-1])[0]:
        sw[max(k - before, 0):k + after + 1] = True
    out = b.copy(); hist = []
    for k in range(len(b)):
        if sw[k] and len(hist) >= n:
            out[k] = np.mean(hist[-n:], axis=0)
        elif not sw[k]:
            hist.append(b[k])
    w = np.c_[out[:, 0] * cs - out[:, 1] * sn, out[:, 0] * sn + out[:, 1] * cs]
    return np.vstack([P[:1], P[0] + np.cumsum(w, axis=0)])


def origin_z(origin, e):
    return float(origin[e, 2]) if isinstance(origin, np.ndarray) else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--per", type=int, default=12)
    ap.add_argument("--hold", type=float, default=6.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--json", required=True)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--confirm", type=int, default=2, help="the odometry's SWITCH_CONFIRM_TICKS")
    ap.add_argument("--trace", type=int, default=-1, help="print 45 ticks of this command's first robot, mid-walk")
    ap.add_argument("--cmds", default="0.15,0,0;0.25,0,0;0.4,0,0;0.5,0,0;-0.15,0,0;0,0.2,0;0,-0.2,0;0.25,0,0.5;0.25,0,-0.5;0,0,1.0;0,0,-1.0")
    args = ap.parse_args()
    cmds = [tuple(float(v) for v in c.split(",")) for c in args.cmds.split(";")]
    PyOdometry.SWITCH_CONFIRM_TICKS = args.confirm
    de.SCENARIOS = {f"c{i}": c for i, c in enumerate(cmds)}
    total = STAND_S + args.hold + 1.0
    torch.manual_seed(args.seed)
    env, wrapped, runner, cmd = de.build(os.environ.get("TASK", "Mjlab-Velocity-Flat-Backlash-Dukki"), args.per, total + 1.0,
                                         device=args.device)
    policy = de.OnnxPolicy(args.checkpoint) if args.checkpoint.endswith(".onnx") else None
    if policy is None:
        runner.load(args.checkpoint, map_location=env.device)
        policy = runner.get_inference_policy(device=env.device)
    wrapped.reset()
    env.reset(seed=args.seed)
    robot = env.scene["robot"]
    mm = env.sim.mj_model
    names = list(robot.body_names)
    sites = []
    for side in ("left", "right"):
        sid = None
        for nm in (f"robot/{side}_foot", f"{side}_foot"):
            try:
                sid = mm.site(nm).id
                break
            except KeyError:
                pass
        if sid is None:
            raise SystemExit(f"no {side}_foot site in the model")
        body = mm.body(mm.site_bodyid[sid]).name.split("/")[-1]
        sites.append((names.index(body), mm.site_pos[sid].copy(), qmat(mm.site_quat[sid].copy())))
    corners = load_odom_anchor_sets("alpha16")["alpha16"]
    n = env.num_envs
    odos = [PyOdometry("alpha16", corners) for _ in range(n)]
    dt = env.step_dt
    steps = int(round(total / dt))
    fell = torch.zeros(n, dtype=torch.bool, device=env.device)
    ema = torch.zeros_like(cmd)
    truth, est, yaws = [], [], []
    feet_log = np.zeros((steps, n), np.int8)
    trace = []
    # Where the estimate loses distance: the true motion of the point the odometry is anchored to, split by
    # whether that point was on the floor (a foot sliding) or off it (the anchor foot already in the air).
    prev_anchor = [None] * n          # (foot, local, world xyz)
    loss_ground = np.zeros((steps, n, 2)); loss_air = np.zeros((steps, n, 2))
    air_ticks = np.zeros((steps, n), bool); both_up = np.zeros((steps, n), bool); both_down = np.zeros((steps, n), bool)
    obs = wrapped.get_observations()
    with torch.no_grad():
        for k in range(steps):
            t = k * dt
            target = cmd if STAND_S <= t < STAND_S + args.hold else torch.zeros_like(cmd)
            ema += CMD_ALPHA * (target - ema)
            de.pin_commands(env, ema)
            obs, _, dones, extras = wrapped.step(policy(obs))
            timeouts = extras.get("time_outs", torch.zeros_like(dones))
            fell |= dones.bool() & ~timeouts.bool()
            p_t = robot.data.root_link_pos_w.cpu().numpy().astype(np.float64)
            R_t = qmat(robot.data.root_link_quat_w.cpu().numpy().astype(np.float64))
            bp = robot.data.body_link_pos_w.cpu().numpy().astype(np.float64)
            bR = qmat(robot.data.body_link_quat_w.cpu().numpy().astype(np.float64))
            origin = env.scene.env_origins.cpu().numpy() if hasattr(env.scene, "env_origins") else 0.0
            row = np.empty((n, 2))
            for e in range(n):
                feet = []
                for bi, sp, sR in sites:
                    pw = bp[e, bi] + bR[e, bi] @ sp
                    Rw = bR[e, bi] @ sR
                    feet.append((R_t[e].T @ (pw - p_t[e]), R_t[e].T @ Rw))
                world = []
                for bi, sp, sR in sites:
                    world.append((bp[e, bi] + bR[e, bi] @ sp, bR[e, bi] @ sR))
                # the anchor point's true move since the last tick, if the anchor has not changed
                pa = prev_anchor[e]
                if pa is not None:
                    f, loc, w0 = pa
                    w1 = world[f][0] + world[f][1] @ loc
                    if w0[2] - origin_z(origin, e) > 0.003 or w1[2] - origin_z(origin, e) > 0.003:
                        loss_air[k, e] = (w1 - w0)[:2]; air_ticks[k, e] = True
                    else:
                        loss_ground[k, e] = (w1 - w0)[:2]
                lows = [float((world[f][0][None, :] + corners[f] @ world[f][1].T)[:, 2].min()) - origin_z(origin, e) for f in (0, 1)]
                both_up[k, e] = min(lows) > 0.003; both_down[k, e] = max(lows) < 0.003
                odos[e].update(feet, R_t[e])
                f = odos[e].anchor_foot; loc = odos[e].anchor_local
                prev_anchor[e] = (f, loc.copy(), world[f][0] + world[f][1] @ loc)
                row[e] = odos[e].position[:2]
                feet_log[k, e] = f
                if args.trace >= 0 and e == args.trace * args.per and STAND_S + 3.0 <= t < STAND_S + 3.9:
                    hd = R_t[e][:2, 0] / np.linalg.norm(R_t[e][:2, 0])
                    trace.append((k, lows[0] * 1000, lows[1] * 1000, "LR"[f], (world[0][0][:2] @ hd), (world[1][0][:2] @ hd),
                                  (p_t[e][:2] @ hd), (odos[e].position[:2] @ hd), 1000 * (p_t[e][2] - origin_z(origin, e))))
            truth.append((p_t - origin)[:, :2].copy())
            est.append(row)
            yaws.append(np.arctan2(R_t[:, 1, 0], R_t[:, 0, 0]))
    if trace:
        print("tick  sole L mm  sole R mm  anchor | along the heading, mm per tick: foot L, foot R, trunk true, trunk odometry | trunk height mm")
        for a0, b0 in zip(trace[:-1], trace[1:]):
            print(f"{b0[0]:4d}  {b0[1]:8.1f}  {b0[2]:8.1f}     {b0[3]}    |  {1000*(b0[4]-a0[4]):+6.1f}  {1000*(b0[5]-a0[5]):+6.1f}  {1000*(b0[6]-a0[6]):+6.1f}  {1000*(b0[7]-a0[7]):+6.1f} | {b0[8]:.1f}")
    truth, est, yaws = np.array(truth), np.array(est), np.unwrap(np.array(yaws), axis=0)
    fell = fell.cpu().numpy()
    yaw_w = np.arctan2(np.sin(yaws), np.cos(yaws))
    est_b = np.stack([bridge(est[:, e], yaws[:, e], feet_log[:, e]) for e in range(n)], axis=1)
    tt = (np.arange(steps) + 1) * dt
    a, b = np.searchsorted(tt, STAND_S + 1.5), np.searchsorted(tt, STAND_S + args.hold)
    out = []
    print(f"{'command vx vy wz':>20} {'n':>3} | {'true m':>7} {'speed':>6} {'turn deg':>8} | odometry: along % of true, across % (left +), | per robot along % sd")
    for i, c in enumerate(cmds):
        sel = (np.arange(n) // args.per == i) & ~fell
        if not sel.any():
            print(f"{str(c):>20}  all fell"); continue
        # path length and the odometry's, summed step by step in the true direction of each step
        dT = np.diff(truth[a:b, sel], axis=0); dO = np.diff(est[a:b, sel], axis=0)
        L = np.linalg.norm(dT, axis=2)
        net_T = truth[b, sel] - truth[a, sel]; net_O = est[b, sel] - est[a, sel]
        D = np.linalg.norm(net_T, axis=1)
        u = net_T / np.maximum(D[:, None], 1e-9)
        along = (net_O * u).sum(1) / np.maximum(D, 1e-9) - 1.0
        across = (u[:, 0] * net_O[:, 1] - u[:, 1] * net_O[:, 0]) / np.maximum(D, 1e-9)
        path_T = L.sum(0); path_O = np.linalg.norm(dO, axis=2).sum(0)
        net_B = est_b[b, sel] - est_b[a, sel]
        along_b = (net_B * u).sum(1) / np.maximum(D, 1e-9) - 1.0
        across_b = (u[:, 0] * net_B[:, 1] - u[:, 1] * net_B[:, 0]) / np.maximum(D, 1e-9)
        err_b = np.linalg.norm(net_B - net_T, axis=1).mean()
        turn = np.degrees(yaws[b, sel] - yaws[a, sel])
        # the anchor's true motion along the direction of travel, as a share of the distance
        lg = (loss_ground[a + 1:b + 1, sel] * u[None]).sum((0, 2)) / np.maximum(D, 1e-9)
        la = (loss_air[a + 1:b + 1, sel] * u[None]).sum((0, 2)) / np.maximum(D, 1e-9)
        sw = (np.diff(feet_log[a:b, sel].astype(int), axis=0) != 0).sum(0).mean() / (tt[b] - tt[a])
        extra = dict(steps_per_s=float(sw), anchor_on_floor=float(lg.mean()), anchor_in_air=float(la.mean()), air_share=float(air_ticks[a:b, sel].mean()),
                     both_up=float(both_up[a:b, sel].mean()), both_down=float(both_down[a:b, sel].mean()))
        extra.update(along_bridged=float(along_b.mean()), across_bridged=float(across_b.mean()), along_bridged_sd=float(along_b.std()), net_err_bridged_m=float(err_b))
        row = dict(cmd=list(c), n=int(sel.sum()), **extra, true_m=float(D.mean()), speed=float(D.mean() / (tt[b] - tt[a])),
                   turn_deg=float(turn.mean()), along=float(along.mean()), across=float(across.mean()), along_sd=float(along.std()),
                   path_true=float(path_T.mean()), path_odo=float(path_O.mean()), net_err_m=float(np.linalg.norm(net_O - net_T, axis=1).mean()))
        out.append(row)
        big = D.mean() > 0.15
        print(f"{str(c):>20} {row['n']:3d} | {row['true_m']:7.3f} {row['speed']:6.3f} {row['turn_deg']:8.1f} | "
              + (f"{100 * row['along']:+6.1f} %   {100 * row['across']:+6.1f} %   sd {100 * row['along_sd']:.1f} %" if big else "   -  (little net travel)")
              + f"   path true {row['path_true']:.2f} m, odometry {row['path_odo']:.2f} m; end-point error {1000 * row['net_err_m']:.0f} mm"
              + (f" | BRIDGED: along {100 * row['along_bridged']:+.1f} % across {100 * row['across_bridged']:+.1f} % sd {100 * row['along_bridged_sd']:.1f} %" if big else " | BRIDGED:")
              + f" end-point error {1000 * row['net_err_bridged_m']:.0f} mm"
              + f" | anchor point moved, share of distance: on the floor {100 * row['anchor_on_floor']:+.1f} %, in the air {100 * row['anchor_in_air']:+.1f} % ({row['steps_per_s']:.1f} steps/s; anchor airborne {100 * row['air_share']:.0f} % of ticks; no sole down {100 * row['both_up']:.0f} %, both down {100 * row['both_down']:.0f} %)")
    np.savez_compressed(args.json.replace(".json", ".npz"), truth=truth, est=est, yaws=yaws, feet=feet_log, fell=fell,
                        cmds=np.array(cmds), per=args.per, dt=dt, stand=STAND_S, hold=args.hold)
    json.dump(dict(checkpoint=args.checkpoint, env={k: v for k, v in os.environ.items() if k.startswith(("DUKKI_", "LEGS_", "HEAD_", "TASK"))},
                   rows=out), open(args.json, "w"))
    env.close()


if __name__ == "__main__":
    main()
