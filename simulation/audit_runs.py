"""Offline only. Audit the 2026-11-30 bags and validate residual GPs on a different run."""
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
import rosbag2_py as bag
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import RBF, WhiteKernel
from sklearn.linear_model import Ridge
from sklearn.preprocessing import StandardScaler

ROOT = Path(__file__).resolve().parents[1] / '.local-sim/runs'
ODOM = '/car_state/odom'
COMMAND = '/vesc/ackermann_cmd'
HOST = '/simple_mux/active_host'
IMU = '/vesc/sensors/imu_corrected'
DIAG = '/controller/mpc_diagnostics'


def extract(path):
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id='mcap'), bag.ConverterOptions('', ''))
    classes = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
               if t.name in (ODOM, COMMAND, HOST, IMU, DIAG)}
    reader.set_filter(bag.StorageFilter(topics=list(classes)))
    series = defaultdict(list)
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        msg = deserialize_message(raw, classes[topic])
        if topic == ODOM:
            twist = msg.twist.twist
            pos = msg.pose.pose.position
            values = (twist.linear.x, twist.linear.y, twist.angular.z, pos.x, pos.y)
        elif topic == COMMAND:
            values = (msg.drive.speed, msg.drive.steering_angle)
        elif topic == HOST:
            values = (msg.data == 'autodrive',)
        elif topic == IMU:
            values = (msg.angular_velocity.z,)
        else:
            values = ()
        # Use one clock (bag receipt). Stamped mux commands may reuse an older header.
        series[topic].append((ns * 1e-9, *values))
    data = {topic: np.asarray(sorted(rows, key=lambda row: row[0])) for topic, rows in series.items()}
    np.savez_compressed(ROOT / (path.parent.name + '.npz'), **{t.strip('/').replace('/', '_'): a for t,a in data.items()})
    return data


def samples(data):
    state = data[ODOM]
    t, vx, vy, yaw, x, y = state[:-1].T
    dt = np.diff(state[:, 0])
    valid = (dt >= .015) & (dt <= .025) & (vx > .4)
    valid &= np.hypot(np.diff(state[:, 4]), np.diff(state[:, 5])) < .25
    for topic in (HOST, COMMAND, IMU):
        a = data[topic]
        # Causal zero-order hold. No command from after the current observation.
        k = np.searchsorted(a[:, 0], t, side='right') - 1
        valid &= (k >= 0) & (t - a[k, 0] <= .04)
        if topic == HOST:
            end = np.searchsorted(a[:, 0], t + dt, side='right') - 1
            changes = np.cumsum(a[:, 1] != 1)
            valid &= (a[k, 1] == 1) & (changes[end] == changes[k])
        elif topic == COMMAND:
            speed, steering = a[k, 1:].T
        else:
            imu_z = a[k, 1]
    X = np.column_stack((vx, vy, yaw, speed, steering, imu_z))
    # Nominal longitudinal plant from test0 (response tau=.28, decel=2.8, accel=4).
    nominal = vx + dt * np.clip((speed - vx) / .28, -2.8, 4.)
    target = state[1:, 1]
    valid &= np.isfinite(X).all(axis=1) & np.isfinite(target)
    audit = dict(messages={topic: len(rows) for topic, rows in data.items()},
                 duration_s=round(float(np.ptp(state[:, 0])), 2), pairs=int(valid.sum()),
                 retained_seconds=round(float(dt[valid].sum()), 2),
                 gap_over_40ms=int((dt > .04).sum()),
                 pose_jump_over_25cm=int((np.linalg.norm(np.diff(state[:, 4:6],axis=0), axis=1) >= .25).sum()))
    if valid.any():
        audit['vx_p05_p95_mps'] = np.percentile(vx[valid], [5, 95]).round(3).tolist()
    return audit, X[valid], nominal[valid], target[valid], np.flatnonzero(valid), dt[valid]


def validate(train, test):
    _, features, nominal, measured, _, _ = train
    _, x, base, y, _, _ = test
    scaler = StandardScaler().fit(features)
    z, z_test = scaler.transform(features), scaler.transform(x)
    delta = measured - nominal
    # Preset hyperparameters. Fit a small GP without seeing any validation labels.
    idx = np.linspace(0, len(z)-1, min(len(z), 400), dtype=int)
    gp = GaussianProcessRegressor(kernel=RBF(2.) + WhiteKernel(.4), optimizer=None, normalize_y=True)
    gp.fit(z[idx], delta[idx])
    linear = Ridge(alpha=1.).fit(z, delta)
    predictions = dict(hold=x[:,0], nominal=base, linear=base+linear.predict(z_test),
                       gp=base+gp.predict(z_test))
    return {key: dict(rmse_mps=float(np.sqrt(np.mean((y-pred)**2))),
                      mae_mps=float(np.mean(np.abs(y-pred)))) for key,pred in predictions.items()}


def rollout(train, test):
    """Propagate speed without feeding back future state observations.

    Replay only the logged command sequence and time intervals. Train a
    separate model with inputs computable at every step of this rollout.
    """
    _, features, nominal, measured, _, _ = train
    _, x, _, y, row, dt = test
    columns = [0, 3, 4]  # current vx, requested speed, requested steering
    scaler = StandardScaler().fit(features[:, columns])
    z = scaler.transform(features[:, columns])
    idx = np.linspace(0, len(z)-1, min(len(z), 400), dtype=int)
    gp = GaussianProcessRegressor(kernel=RBF(2.) + WhiteKernel(.4), optimizer=None, normalize_y=True)
    gp.fit(z[idx], (measured - nominal)[idx])
    ridge = Ridge(alpha=1.).fit(z, measured - nominal)
    output = {}
    for steps in (10, 25, 50):
        # Reject every window crossing a gap, pose jump or manual segment.
        starts = np.flatnonzero(row[steps-1:] - row[:1-steps] == steps-1)
        if not len(starts):
            output[str(steps)] = dict(windows=0)
            continue
        # Thin the overlapping windows for speed. They are not independent trials.
        starts = starts[::5]
        base = x[starts, 0].copy()
        linear = base.copy()
        corrected = base.copy()
        for step in range(steps):
            k = starts + step
            u = x[k, 3]
            query = np.column_stack((corrected, u, x[k, 4]))
            linear_query = np.column_stack((linear, u, x[k, 4]))
            linear += dt[k] * np.clip((u - linear)/.28, -2.8, 4.) + ridge.predict(scaler.transform(linear_query))
            base += dt[k] * np.clip((u - base)/.28, -2.8, 4.)
            corrected += dt[k] * np.clip((u - corrected)/.28, -2.8, 4.) + gp.predict(scaler.transform(query))
        target = y[starts+steps-1]
        output[str(steps)] = dict(windows=len(starts),
                                 nominal_rmse_mps=float(np.sqrt(np.mean((target-base)**2))),
                                 linear_rmse_mps=float(np.sqrt(np.mean((target-linear)**2))),
                                 gp_rmse_mps=float(np.sqrt(np.mean((target-corrected)**2))))
    return output


if __name__ == '__main__':
    runs = {p.parent.name: samples(extract(p)) for p in sorted(ROOT.glob('step45_*/*.mcap'))}
    if len(runs) != 4:
        raise SystemExit('Run ./simulation/restore_runs.sh first.')
    a, b = sorted(name for name in runs if '_mpc_' in name)
    # Pool training rows only. Test windows always stay within one separate bag.
    pooled = (None, *(np.concatenate((runs[a][j], runs[b][j])) for j in (1,2,3)), None, None)
    pp = sorted(name for name in runs if '_pp_' in name)
    result = dict(pp_holdout={name: rollout(pooled, runs[name]) for name in pp},
                  runs={name: rec[0] for name, rec in runs.items()},
                  rollouts={f'{src} -> {dst}':rollout(runs[src], runs[dst]) for src,dst in [(a,b),(b,a)]},
                  validation={f'{src} -> {dst}':validate(runs[src], runs[dst]) for src,dst in [(a,b),(b,a)]})
    text = json.dumps(result, indent=2, allow_nan=False)
    (ROOT/'audit.json').write_text(text+'\n')
    print(text)
