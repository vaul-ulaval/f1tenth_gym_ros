"""Replay the commands of a real rosbag in the simulator and compare the simulated trajectory
with the real one, using evo (https://github.com/MichaelGrupp/evo) for the metrics.

Easiest from the host (Git Bash), with ./compare.bash at the repo root:

    ./compare.bash rosbags/Race4_pouliot --map maps/race_2026_12_03_map
    ./compare.bash rosbags/Race4_pouliot --map maps/race_2026_12_03_map --segment 2
    ./compare.bash rosbags/D0.2_S2.0                       # no map: EKF odometry as reference

or inside the container: python3 tools/sim_vs_real.py <same arguments>.

Reference ("real") trajectory
-----------------------------
- With --map: the lidar scans are localized on the map (lidar_localization.py). This
  trajectory is in the map frame and does not suffer from wheel slip. It is computed once
  and cached (trajectories/.lidar_cache/; --relocalize to redo it).
- Without --map: the EKF odometry (--odom-topic, wheel speed + IMU). It drifts and is
  wrong whenever the wheels slip.

Simulation
----------
- Commands: AckermannDriveStamped on --cmd-topic (default /ackermann_cmd, what reached
  the VESC), held between messages, fed in speed / steering-angle mode like the bridge.
- Initial state from the reference: pose, ground velocity (speed and slip angle, from the
  lidar trajectory), yaw rate (IMU, via the EKF), wheel speed (VESC, via the EKF).
- Open loop: errors accumulate. --segment S restarts the simulation from the real state
  every S seconds, so the error measures how well the model predicts S seconds ahead.
- Vehicle / dynamic model / tire model from config/sim.yaml, overridable.

Outputs (trajectories/<bag>/ by default)
-----------------------------------------
    ref.tum, sim.tum, odom.tum       trajectories (TUM), usable with any evo command
    map.png                          trajectories over the map (with --map)
    speeds.png                       ground speed (lidar) vs wheel speed vs sim vs command
    ape_sim.png, ape_odom.png        evo_ape: sim (and EKF) error vs the reference
    traj_*.png                       evo_traj plots
    summary.txt                      error statistics
"""

from __future__ import annotations

import argparse
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

from f1tenth_gym.envs.action import LongitudinalActionType, SteerActionType
from f1tenth_gym.envs.dynamic_models import (
    DynamicModel,
    TireModel,
    get_f1fifth_vehicle_parameters,
    get_f1tenth_vehicle_parameters,
    get_fullscale_vehicle_parameters,
)
from f1tenth_gym.envs.env_config import ControlConfig, EnvConfig, SimulationConfig
from f1tenth_gym.envs.integrators import IntegratorType, integrator_from_type
from f1tenth_gym.envs.lidar import LiDARConfig
from f1tenth_gym.envs.simulator import F110Simulator as Simulator

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lidar_localization as loc  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
SIM_YAML = REPO / 'config' / 'sim.yaml'
DT = 0.01  # simulator step [s], same as the bridge

VEHICLE_PARAMETERS = {
    'f1tenth': get_f1tenth_vehicle_parameters,
    'fullscale': get_fullscale_vehicle_parameters,
    'f1fifth': get_f1fifth_vehicle_parameters,
}


# ----------------------------------------------------------------------------- bag

def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))


def read_bag(bag: Path, cmd_topic: str, odom_topic: str, scan_topic: str | None):
    """
    Returns
        cmds  (N, 3): t, speed, steering angle
        odom  (N, 6): t, x, y, yaw, vx (wheel speed), yaw rate
        scans list of (t, ranges, angles), laser_x (laser ahead of base_link [m])
    """
    cmds, odom, scans, laser_x = [], [], [], None
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        topics = {c.topic for c in reader.connections}
        wanted = [cmd_topic, odom_topic] + ([scan_topic, '/tf_static'] if scan_topic else [])
        for topic in wanted[:3]:
            if topic not in topics:
                raise SystemExit(f'{bag}: no topic {topic}. Topics: {", ".join(sorted(topics))}')
        conns = [c for c in reader.connections if c.topic in wanted]
        for conn, t_bag, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == cmd_topic:
                # command header stamps are not reliable (often whole seconds): use bag time
                cmds.append((t_bag * 1e-9, msg.drive.speed, msg.drive.steering_angle))
                continue
            if conn.topic == '/tf_static':
                for tf in msg.transforms:
                    if tf.child_frame_id == 'laser':
                        laser_x = tf.transform.translation.x
                continue
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if conn.topic == odom_topic:
                odom.append((stamp, msg.pose.pose.position.x, msg.pose.pose.position.y,
                             _yaw(msg.pose.pose.orientation),
                             msg.twist.twist.linear.x, msg.twist.twist.angular.z))
            else:
                ranges = np.asarray(msg.ranges, dtype=np.float64)
                angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
                scans.append((stamp, ranges, angles))
    if not cmds or not odom:
        raise SystemExit(f'{bag}: {len(cmds)} commands, {len(odom)} odometry messages')
    return np.array(cmds), np.array(odom), scans, laser_x


# ----------------------------------------------------------------------------- reference

def lidar_reference(args, bag: Path, odom: np.ndarray, scans, laser_x) -> np.ndarray:
    """Lidar trajectory (t, x, y, yaw, inlier ratio) in the map frame, cached."""
    map_path = (REPO / args.map) if not args.map.is_absolute() else args.map
    # shared by every output folder of this bag
    cache = REPO / 'trajectories' / '.lidar_cache' / f'{bag.stem if bag.is_file() else bag.name}_{map_path.stem}.npy'
    cache.parent.mkdir(parents=True, exist_ok=True)
    if cache.exists() and not args.relocalize and cache.stat().st_mtime > bag.stat().st_mtime:
        print(f'lidar trajectory: cached {cache.name} (--relocalize to recompute)')
        return np.load(cache)
    if laser_x is None:
        laser_x = args.laser_x
        print(f'no base_link -> laser in /tf_static, using --laser-x {laser_x}')
    print(f'localizing {len(scans)} scans on {map_path.name} (laser {laser_x:.3f} m ahead of base_link)...')
    omap = loc.load_map(map_path)
    traj = loc.localize(omap, scans, laser_x, odom[:, :4], initial_pose=args.initial_pose)
    np.save(cache, traj)
    bad = np.mean(traj[:, 4] < 0.5)
    print(f'lidar trajectory: median {np.median(traj[:, 4]):.0%} of beams on walls, '
          f'{bad:.1%} of scans below 50% (lost or map mismatch if high)')
    return traj


def align_odom(odom: np.ndarray, ref: np.ndarray) -> np.ndarray:
    """Express the odometry in the reference frame, matching the first reference pose."""
    t0 = ref[0, 0]
    o0, r0 = loc.interpolate_pose(odom[:, :4], t0), ref[0, 1:4]
    dth = r0[2] - o0[2]
    c, s = math.cos(dth), math.sin(dth)
    out = odom.copy()
    dx, dy = odom[:, 1] - o0[0], odom[:, 2] - o0[1]
    out[:, 1] = r0[0] + c * dx - s * dy
    out[:, 2] = r0[1] + s * dx + c * dy
    out[:, 3] = loc._wrap(odom[:, 3] + dth)
    return out


def ground_velocity(ref: np.ndarray, t: float, h: float = 0.05):
    """Body-frame (vx, vy) from the reference trajectory, central difference over +-h."""
    a = loc.interpolate_pose(ref[:, :4], t - h)
    b = loc.interpolate_pose(ref[:, :4], t + h)
    dx, dy = (b[0] - a[0]) / (2 * h), (b[1] - a[1]) / (2 * h)
    yaw = loc.interpolate_pose(ref[:, :4], t)[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


# ----------------------------------------------------------------------------- simulation

def build_simulator(vehicle: str, model_key: str, tire_key: str):
    params = VEHICLE_PARAMETERS[vehicle]()
    model = DynamicModel.from_string(model_key)
    if model.uses_tire_model:
        params = params.with_updates(tire_model=float(TireModel.from_string(tire_key)))
    integrator = IntegratorType.RK4
    env_config = EnvConfig(
        params=params,
        num_agents=1,
        control_config=ControlConfig(
            longitudinal_mode=LongitudinalActionType.SPEED,
            steering_mode=SteerActionType.STEERING_ANGLE,
        ),
        simulation_config=SimulationConfig(
            timestep=DT,
            # same as the bridge: std needs small RK4 substeps
            integrator_timestep=1e-4 if model == DynamicModel.STD else DT,
            integrator=integrator,
            dynamics_model=model,
            compute_frenet_frame=False,
        ),
        lidar_config=LiDARConfig(enabled=False),
        render_enabled=False,
    )
    sim = Simulator(
        env_config=env_config,
        vehicle_params=params,
        model=model,
        dynamics_fn=model.f_dynamics,
        integrator_fn=integrator_from_type(integrator),
        longitudinal_type=LongitudinalActionType.SPEED,
        steering_type=SteerActionType.STEERING_ANGLE,
        track=None,
        seed=0,
    )
    # Single car, no map: no collisions to detect. The LIDAR_SCAN agent-collision
    # check indexes the scan cache, which does not exist with the lidar disabled.
    sim._update_agent_collisions = lambda: None
    return sim, model, params


def initial_state(sim, model, params, ref, odom, t: float, steer: float, lidar: bool):
    x, y, yaw = loc.interpolate_pose(ref[:, :4], t)
    wheel_speed = float(np.interp(t, odom[:, 0], odom[:, 4]))
    yaw_rate = float(np.interp(t, odom[:, 0], odom[:, 5]))
    if lidar:
        vx, vy = ground_velocity(ref, t)
    else:  # EKF: velocity = wheel speed, no side slip
        vx, vy = wheel_speed, 0.0
    state = model.get_initial_state(pose=np.array([x, y, yaw]), params=sim.params_array)
    if model == DynamicModel.MB:
        return state  # 29 states: pose only
    state[2] = steer
    state[3] = math.copysign(math.hypot(vx, vy), vx)
    if model in (DynamicModel.ST, DynamicModel.STD):
        state[5] = yaw_rate
        state[6] = math.atan2(vy, vx) if vx > 0.5 else 0.0
    if model == DynamicModel.STD:
        state[7] = state[8] = max(wheel_speed, 0.0) / params.R_w
    return state


def simulate(sim, model, params, ref, odom, cmds, t0, t_end, segment, lidar):
    """Returns sim samples (t, x, y, yaw, speed); restarted every `segment` seconds."""
    def command_at(t):
        j = int(np.searchsorted(cmds[:, 0], t, side='right')) - 1
        return (0.0, 0.0) if j < 0 else (cmds[j, 1], cmds[j, 2])

    rows = []
    seg = segment or (t_end - t0)
    ts = t0
    while ts < t_end - DT:
        speed, steer = command_at(ts)
        sim.reset(initial_state(sim, model, params, ref, odom, ts, steer, lidar)[None, :], option='state')
        if not rows:
            s = sim.state.state[0]
            rows.append((ts, s[0], s[1], s[4], s[3]))
        n = int(round(min(seg, t_end - ts) / DT))
        for k in range(n):
            speed, steer = command_at(ts + k * DT)
            sim.step(np.array([[steer, speed]], dtype=np.float32))
            s = sim.state.state[0]
            rows.append((ts + (k + 1) * DT, s[0], s[1], s[4], s[3]))
        ts += n * DT
    return np.array(rows)


# ----------------------------------------------------------------------------- outputs

def write_tum(path: Path, traj: np.ndarray) -> None:
    """traj columns: t, x, y, yaw."""
    with path.open('w') as f:
        for t, x, y, yaw in traj[:, :4]:
            f.write(f'{t:.6f} {x:.6f} {y:.6f} 0.0 0.0 0.0 {math.sin(yaw / 2):.9f} {math.cos(yaw / 2):.9f}\n')


def run_evo(out: Path, has_odom_compare: bool) -> dict:
    env = dict(os.environ, MPLBACKEND='Agg')
    common = ['--t_max_diff', '0.02', '--plot_mode', 'xy', '--no_warnings']
    stats = {}
    runs = [('sim', 'sim.tum')] + ([('odom', 'odom.tum')] if has_odom_compare else [])
    for name, tum in runs:
        res = subprocess.run(['evo_ape', 'tum', 'ref.tum', tum, '--save_plot', f'ape_{name}.png', *common],
                             cwd=out, env=env, capture_output=True, text=True)
        if res.returncode != 0:
            print(res.stdout + res.stderr)
            continue
        stats[name] = {k: float(v) for k, v in re.findall(r'^\s*(rmse|mean|median|max)\s+([-\d.e]+)', res.stdout, re.M)}
    trajs = ['sim.tum'] + (['odom.tum'] if has_odom_compare else [])
    subprocess.run(['evo_traj', 'tum', *trajs, '--ref', 'ref.tum', '--save_plot', 'traj.png', *common],
                   cwd=out, env=env, capture_output=True, text=True)
    return stats


def plot(out: Path, omap, ref, odom_aligned, sim_traj, cmds, odom, lidar: bool, segment) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    if omap is not None:
        fig, ax = plt.subplots(figsize=(13, 8))
        ax.imshow(omap.image, cmap='gray', origin='lower', extent=omap.extent, vmin=0, vmax=255)
        ax.plot(odom_aligned[:, 1], odom_aligned[:, 2], '--', color='tab:gray', lw=0.8, label='EKF odometry')
        ax.plot(ref[:, 1], ref[:, 2], '-', color='k', lw=1.2, label='real (lidar)')
        # break the sim line at segment restarts
        gaps = np.hypot(np.diff(sim_traj[:, 1]), np.diff(sim_traj[:, 2])) > 0.5
        xs, ys = sim_traj[:, 1].copy(), sim_traj[:, 2].copy()
        if segment:
            starts = np.searchsorted(sim_traj[:, 0], np.arange(sim_traj[0, 0], sim_traj[-1, 0], segment)[1:] + 1e-6) - 1
            xs[starts], ys[starts] = np.nan, np.nan
        xs[1:][gaps], ys[1:][gaps] = np.nan, np.nan
        ax.plot(xs, ys, '-', color='tab:red', lw=1.0, label='sim')
        ax.set_aspect('equal')
        x0, x1, y0, y1 = omap.extent  # keep the view on the map if the sim wanders off
        ax.set_xlim(x0, x1), ax.set_ylim(y0, y1)
        ax.set_xlabel('x [m]'), ax.set_ylabel('y [m]')
        ax.legend(loc='upper left')
        fig.tight_layout()
        fig.savefig(out / 'map.png', dpi=120)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(13, 4.5))
    t0 = ref[0, 0]
    m = (odom[:, 0] >= t0) & (odom[:, 0] <= ref[-1, 0])
    ax.plot(odom[m, 0] - t0, odom[m, 4], color='tab:blue', lw=0.8, label='wheel speed (VESC)')
    if lidar:
        v = np.hypot(np.gradient(ref[:, 1], ref[:, 0]), np.gradient(ref[:, 2], ref[:, 0]))
        v = np.convolve(v, np.ones(5) / 5, mode='same')
        ax.plot(ref[:, 0] - t0, v, color='k', lw=1.0, label='ground speed (lidar)')
    ax.plot(sim_traj[:, 0] - t0, sim_traj[:, 4], color='tab:red', lw=0.8, label='sim speed')
    mc = (cmds[:, 0] >= t0) & (cmds[:, 0] <= ref[-1, 0])
    ax.step(cmds[mc, 0] - t0, cmds[mc, 1], where='post', color='tab:green', lw=0.6, label='command')
    ax.set_xlabel('time [s]'), ax.set_ylabel('speed [m/s]')
    ax.legend(loc='upper right'), ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / 'speeds.png', dpi=120)
    plt.close(fig)


# ----------------------------------------------------------------------------- main

def main() -> None:
    cfg = yaml.safe_load(SIM_YAML.read_text())['bridge']['ros__parameters']
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', type=Path, help='rosbag2 directory (or .mcap / .db3 file)')
    ap.add_argument('--map', type=Path, default=None,
                    help='map (.yaml, or path without extension) to localize the lidar on; '
                         'the reference is then the lidar trajectory')
    ap.add_argument('--segment', type=float, default=None,
                    help='restart the simulation from the real state every SEGMENT seconds')
    ap.add_argument('--start', type=float, default=0.0,
                    help='seconds after the first command to start the comparison')
    ap.add_argument('--duration', type=float, default=None, help='seconds to compare (default: to the end)')
    ap.add_argument('--vehicle-params', default=cfg['vehicle_params'])
    ap.add_argument('--dynamic-model', default=cfg['dynamic_model'])
    ap.add_argument('--tire-model', default=cfg.get('tire_model', 'pacejka'))
    ap.add_argument('--cmd-topic', default='/ackermann_cmd')
    ap.add_argument('--odom-topic', default='/odometry/filtered')
    ap.add_argument('--scan-topic', default='/scan')
    ap.add_argument('--laser-x', type=float, default=0.109,
                    help='laser position ahead of base_link if /tf_static has none [m]')
    ap.add_argument('--initial-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'), default=None,
                    help='first pose on the map (default: global search)')
    ap.add_argument('--relocalize', action='store_true', help='ignore the cached lidar trajectory')
    ap.add_argument('--no-evo', action='store_true', help='only write the trajectories')
    ap.add_argument('-o', '--out', type=Path, default=None,
                    help='output directory (default: trajectories/<bag name>)')
    args = ap.parse_args()

    bag = args.bag if args.bag.exists() else REPO / args.bag
    bag = bag.resolve()
    out = args.out or REPO / 'trajectories' / (bag.stem if bag.is_file() else bag.name)
    out.mkdir(parents=True, exist_ok=True)
    lidar = args.map is not None

    cmds, odom, scans, laser_x = read_bag(bag, args.cmd_topic, args.odom_topic,
                                          args.scan_topic if lidar else None)
    omap = None
    if lidar:
        ref_full = lidar_reference(args, bag, odom, scans, laser_x)
        omap = loc.load_map((REPO / args.map) if not args.map.is_absolute() else args.map)
    else:
        ref_full = odom[:, :4]

    t0 = max(cmds[0, 0], ref_full[0, 0]) + args.start
    t_end = ref_full[-1, 0] if args.duration is None else min(ref_full[-1, 0], t0 + args.duration)
    if t_end <= t0:
        raise SystemExit(f'empty window: start {t0:.2f} >= end {t_end:.2f}')
    ref = ref_full[(ref_full[:, 0] >= t0) & (ref_full[:, 0] <= t_end)]
    t0 = ref[0, 0]

    sim, model, params = build_simulator(args.vehicle_params, args.dynamic_model, args.tire_model)
    print(f'simulating {t_end - t0:.1f} s with {args.dynamic_model} ({args.vehicle_params}, '
          f'tire {args.tire_model})' + (f', restarted every {args.segment} s' if args.segment else '') + '...')
    sim_traj = simulate(sim, model, params, ref_full, odom, cmds, t0, t_end, args.segment, lidar)

    write_tum(out / 'ref.tum', ref)
    write_tum(out / 'sim.tum', sim_traj)
    odom_aligned = align_odom(odom, ref)
    if lidar:
        m = (odom_aligned[:, 0] >= t0) & (odom_aligned[:, 0] <= t_end)
        write_tum(out / 'odom.tum', odom_aligned[m])

    plot(out, omap, ref, odom_aligned[(odom_aligned[:, 0] >= t0) & (odom_aligned[:, 0] <= t_end)],
         sim_traj, cmds, odom, lidar, args.segment)

    lines = [f'bag: {bag.name}   window: {t_end - t0:.1f} s   reference: '
             f'{"lidar on " + args.map.name if lidar else "EKF odometry " + args.odom_topic}',
             f'sim: {args.dynamic_model} ({args.vehicle_params}, tire {args.tire_model})'
             + (f', restarted every {args.segment} s' if args.segment else ', open loop')]
    if not args.no_evo:
        stats = run_evo(out, lidar)
        labels = {'sim': 'sim  vs reference', 'odom': 'EKF  vs reference'}
        lines.append('position error (evo_ape, m):   rmse    mean  median     max')
        for name, s in stats.items():
            lines.append(f'  {labels[name]:27s} {s.get("rmse", 0):7.3f} {s.get("mean", 0):7.3f} '
                         f'{s.get("median", 0):7.3f} {s.get("max", 0):7.3f}')
    (out / 'summary.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    rel = out.relative_to(REPO) if out.is_relative_to(REPO) else out
    print(f'\nresults in {rel}/: map.png, speeds.png, ape_*.png, traj_*.png, *.tum, summary.txt')


if __name__ == '__main__':
    main()
