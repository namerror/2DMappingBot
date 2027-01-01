#!/usr/bin/env python3
"""Compare Mapping Bot's wheel and optional fused odometry with the Gazebo axle pose."""
import argparse
import csv
import gzip
import json
import math
import os
import signal
import subprocess
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from contextlib import contextmanager, nullcontext
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

# Each segment is duration (s), forward speed (m/s), yaw rate (rad/s).
QUARTER_TURN = math.pi / (2 * 0.7)
SCENARIOS = {
    'straight': [(8.0, 0.12, 0.0)],
    'pivot': [(4 * QUARTER_TURN, 0.0, 0.7)],
    'arc': [(4 * QUARTER_TURN, 0.12, 0.7)],
    'square': [(3.0, 0.12, 0.0), (0.25, 0.0, 0.0),
               (QUARTER_TURN, 0.0, -0.7), (0.25, 0.0, 0.0)] * 4,
    'reversals': [(2.0, 0.24, 0.0), (0.5, 0.0, 0.0), (2.0, -0.24, 0.0),
                  (0.5, 0.0, 0.0), (1.5, 0.16, 1.4), (1.5, -0.16, -1.4),
                  (1.5, 0.0, 1.8), (1.5, 0.0, -1.8)],
}
DEFAULT_SCENARIOS = tuple(SCENARIOS)
SCENARIOS['crawl'] = [(6.0, 0.035, 0.0)]
SURFACES = {'stock': None, 'mu_0.10': 0.10, 'mu_0.01': 0.01, 'mu_0.00': 0.0}
SETTLE = 1.0
COMMAND_PERIOD = 0.04


def yaw(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


@contextmanager
def process(command, **options):
    child = subprocess.Popen(command, start_new_session=True, **options)
    try:
        yield child
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()


def write_world(path, friction, render_camera=False):
    source = Path(get_package_share_directory('mapping_bot_bringup')) / 'worlds' / 'flat.sdf'
    tree = ET.parse(source)
    world = tree.find('world')
    if not render_camera:
        world.remove(world.find("plugin[@filename='gz-sim-sensors-system']"))
    if friction is not None:
        ground = world.find("model[@name='ground']/link/collision")
        ode = ET.SubElement(ET.SubElement(ET.SubElement(ground, 'surface'), 'friction'), 'ode')
        for field in ('mu', 'mu2'):
            ET.SubElement(ode, field).text = str(friction)
    tree.write(path, encoding='utf-8', xml_declaration=True)


def collect_truth(stream, samples):
    for line in stream:
        if not line.startswith('{'):
            continue
        message = json.loads(line)
        stamp = message['header']['stamp']
        t = int(stamp.get('sec', 0)) + int(stamp.get('nsec', 0)) * 1e-9
        for pose in message['pose']:
            if pose['name'] == 'mapping_bot':
                p, q = pose['position'], pose['orientation']
                samples.append((t, p.get('x', 0), p.get('y', 0),
                                yaw(q.get('x', 0), q.get('y', 0), q.get('z', 0), q.get('w', 0))))
                break


@contextmanager
def ros_node():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node('wheel_odometry_benchmark', parameter_overrides=[
            Parameter('use_sim_time', value=True),
        ])
        try:
            yield node
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


def drive(segments, simulator, truth, counts, fusion, visual=False):
    odom = []
    filtered = []
    slip = []
    visual_pose = []
    visual_status = []
    raw_speed = {}
    conditioned_speed = {}
    wheel_angles = []
    with ros_node() as node:
        def record_pose(message, samples, speeds=None):
            if (message.header.frame_id, message.child_frame_id) != ('odom', 'base_link'):
                return
            t = rclpy.time.Time.from_msg(message.header.stamp).nanoseconds * 1e-9
            p, q = message.pose.pose.position, message.pose.pose.orientation
            samples.append((t, p.x, p.y, yaw(q.x, q.y, q.z, q.w)))
            if speeds is not None:
                speeds[t] = message.twist.twist.linear.x

        def record_conditioned(message):
            t = rclpy.time.Time.from_msg(message.header.stamp).nanoseconds * 1e-9
            conditioned_speed[t] = message.twist.twist.linear.x

        def record_slip(message):
            statuses = {status.name: status for status in message.status}
            t = rclpy.time.Time.from_msg(message.header.stamp).nanoseconds * 1e-9
            camera = statuses.get('Localization: Visual motion')
            if visual and camera is not None:
                values = {item.key: item.value for item in camera.values}
                visual_status.append((t, values['camera_state'], values.get('forward_constraint'),
                                      values.get('p90_flow_px_s'), camera.message))
            turn = statuses.get('Localization: Turn slip')
            longitudinal = statuses.get('Localization: Longitudinal slip')
            if turn is None or longitudinal is None or not turn.values or not longitudinal.values:
                return
            slip.append((t, float(turn.values[0].value), turn.level == DiagnosticStatus.WARN,
                         float(longitudinal.values[0].value),
                         longitudinal.level == DiagnosticStatus.WARN))

        def on_joints(message):
            for name in ('left_wheel_joint', 'right_wheel_joint'):
                if name in message.name:
                    wheel_angles.append(message.position[message.name.index(name)])

        node.create_subscription(Odometry, '/odom',
                                 lambda msg: record_pose(msg, odom, raw_speed if visual else None),
                                 qos_profile_sensor_data)
        node.create_subscription(JointState, '/joint_states', on_joints, qos_profile_sensor_data)
        if fusion:
            filtered_topic = '/odometry/benchmark_baseline' if visual else '/odometry/filtered'
            node.create_subscription(Odometry, filtered_topic,
                                     lambda msg: record_pose(msg, filtered), qos_profile_sensor_data)
            node.create_subscription(DiagnosticArray, '/diagnostics', record_slip, 10)
        if visual:
            node.create_subscription(Odometry, '/odometry/filtered',
                                     lambda msg: record_pose(msg, visual_pose), qos_profile_sensor_data)
            node.create_subscription(Odometry, '/odom/visual_conditioned', record_conditioned,
                                     qos_profile_sensor_data)
        commands = node.create_publisher(TwistStamped, '/cmd_vel', 10)
        deadline = time.monotonic() + (240 if visual else 100)
        start = None
        next_command = None
        command_times = []
        segment_ends = np.cumsum([duration for duration, _, _ in segments])
        while time.monotonic() < deadline and simulator.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.01)
            now = node.get_clock().now()
            t = now.nanoseconds * 1e-9
            if start is None:
                ready = t > 0 and odom and truth and wheel_angles and commands.get_subscription_count()
                if ready and (not fusion or (filtered and slip)) and (not visual or visual_pose):
                    start = t + 1.0
                    next_command = start
                continue
            elapsed = t - start
            duration = segment_ends[-1] + SETTLE
            if elapsed >= duration + 0.2:
                if len(command_times) < 2 or max(np.diff(command_times)) > 0.15:
                    raise RuntimeError('Command stream had a gap over 150 ms of simulation time')
                if counts:
                    ticks = np.asarray(wheel_angles) * counts / (2 * math.pi)
                    if np.max(np.abs(ticks - np.rint(ticks))) > 1e-6:
                        raise RuntimeError('Joint positions were off the requested encoder grid')
                paired = [(stamp - start, raw_speed[stamp], speed)
                          for stamp, speed in sorted(conditioned_speed.items())
                          if stamp in raw_speed and start <= stamp <= start + duration]
                status = [(stamp - start, *values) for stamp, *values in visual_status
                          if start - 0.25 <= stamp <= start + duration]
                return start, duration, odom, filtered, slip, visual_pose, paired, status
            if t >= next_command:
                index = np.searchsorted(segment_ends, elapsed, side='right')
                _, linear, angular = segments[index] if index < len(segments) else (0.0, 0.0, 0.0)
                message = TwistStamped()
                message.header.stamp = now.to_msg()
                message.header.frame_id = 'base_link'
                message.twist.linear.x = linear
                message.twist.angular.z = angular
                commands.publish(message)
                next_command = t + COMMAND_PERIOD
                command_times.append(t)
        raise RuntimeError('Timed out waiting for simulation, ground truth, odometry or commands')


def relative_pose(poses):
    x, y = (poses[:, :2] - poses[0, :2]).T
    heading = poses[:, 2]
    c, s = np.cos(heading[0]), np.sin(heading[0])
    return np.column_stack((c * x + s * y, -s * x + c * y, heading - heading[0]))


def align(start, duration, odom_samples, truth_samples):
    odom = np.asarray(odom_samples)
    truth = np.asarray(truth_samples)
    if np.any(np.diff(odom[:, 0]) <= 0) or np.any(np.diff(truth[:, 0]) <= 0):
        raise RuntimeError('Pose timestamps must be strictly increasing')
    odom = odom[(odom[:, 0] >= start - 0.25) & (odom[:, 0] <= start + duration)]
    t = odom[:, 0]
    if t[0] > start - 0.16 or t[-1] < start + duration - 0.09:
        raise RuntimeError('Odometry does not cover the trial')
    right = np.searchsorted(truth[:, 0], t)
    if right[0] == 0 or right[-1] == len(truth):
        raise RuntimeError('Odometry is not bracketed by Gazebo samples')
    truth_gap = max(truth[right, 0] - truth[right - 1, 0])
    if truth_gap > 0.07 or max(np.diff(t)) > 0.12:
        raise RuntimeError('Missing samples while aligning odometry and ground truth')
    odom[:, 3] = np.unwrap(odom[:, 3])
    truth[:, 3] = np.unwrap(truth[:, 3])
    reference = np.column_stack([
        np.interp(t, truth[:, 0], truth[:, column]) for column in (1, 2, 3)
    ])
    return t - start, relative_pose(odom[:, 1:]), relative_pose(reference), truth_gap


def launch_baseline(directory, launch_log):
    source = Path(get_package_share_directory('mapping_bot_bringup')) / 'config' / 'localization.yaml'
    params = yaml.safe_load(source.read_text())['ekf_filter_node']['ros__parameters']
    params.update(use_sim_time=True, publish_tf=False)
    path = directory / 'baseline.yaml'
    path.write_text(yaml.safe_dump({'benchmark_baseline': {'ros__parameters': params}}))
    return process([
        'ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args',
        '-r', '__node:=benchmark_baseline', '-r', '/odometry/filtered:=/odometry/benchmark_baseline',
        '--params-file', str(path),
    ], stdout=launch_log, stderr=subprocess.STDOUT)


def run_trial(world, directory, scenario, counts, fusion, visual=False):
    directory.mkdir(parents=True, exist_ok=True)
    truth = []
    launch = [
        'ros2', 'launch', 'mapping_bot_bringup', 'sim.launch.py',
        'gui:=false', 'rviz:=false',
        *(f'{name}:={str(visual).lower()}' for name in
          ('fixed_camera', 'visual_motion_monitor', 'visual_ekf_fusion')),
        f'world_file:={world}',
        f'left_encoder_counts_per_rev:={counts}', f'right_encoder_counts_per_rev:={counts}',
    ]
    with (directory / 'launch.log').open('w') as launch_log, (
        directory / 'truth.log'
    ).open('w') as truth_log, process(launch, stdout=launch_log, stderr=subprocess.STDOUT) as sim:
        command = ['stdbuf', '-oL', 'gz', 'topic', '-e', '--json-output',
                   '-t', '/world/flat/dynamic_pose/info']
        baseline = launch_baseline(directory, launch_log) if visual else nullcontext()
        with baseline, process(command, stdout=subprocess.PIPE, stderr=truth_log, text=True) as echo:
            reader = threading.Thread(target=collect_truth, args=(echo.stdout, truth), daemon=True)
            reader.start()
            try:
                start, duration, odom, filtered, slip, visual_pose, paired, status = drive(
                    SCENARIOS[scenario], sim, truth, counts, fusion, visual)
                reference = truth.copy()
                wheel = align(start, duration, odom, reference)
                if not fusion:
                    return wheel, None, None, None, None, None
                comparison = align(start, duration, filtered, reference)
                slip = np.asarray(slip)
                slip[:, 0] -= start
                visual_comparison = align(start, duration, visual_pose, reference) if visual else None
                return (wheel, comparison, slip[(slip[:, 0] >= -0.25) & (slip[:, 0] <= duration)],
                        visual_comparison, paired, status)
            finally:
                # Stop the producer before joining the consumer.
                if echo.poll() is None:
                    os.killpg(echo.pid, signal.SIGINT)
                reader.join(timeout=3)


def save_pose(directory, aligned):
    directory.mkdir(parents=True, exist_ok=True)
    t, odom, truth, truth_gap = aligned
    error = np.linalg.norm(odom[:, :2] - truth[:, :2], axis=1)
    yaw_error = np.rad2deg(odom[:, 2] - truth[:, 2])
    with gzip.open(directory / 'poses.csv.gz', 'wt', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('sim_s', 'odom_x_m', 'odom_y_m', 'odom_yaw_rad',
                         'truth_x_m', 'truth_y_m', 'truth_yaw_rad'))
        writer.writerows(np.round(np.column_stack((t, odom, truth)), 8))
    metrics = {
        'samples': len(t),
        'max_truth_bracket_s': truth_gap,
        'pos_rmse_m': np.sqrt(np.mean(error ** 2)),
        'pos_peak_m': np.max(error),
        'pos_final_m': error[-1],
        'yaw_rmse_deg': np.sqrt(np.mean(yaw_error ** 2)),
        'yaw_final_deg': yaw_error[-1],
        'truth_travel_m': np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1).sum(),
        'odom_travel_m': np.linalg.norm(np.diff(odom[:, :2], axis=0), axis=1).sum(),
        'truth_final_yaw_deg': np.rad2deg(truth[-1, 2]),
        'odom_final_yaw_deg': np.rad2deg(odom[-1, 2]),
    }
    return metrics


def save_trial(directory, aligned, filtered, slip, visual, paired, status, *, world_name, camera_off):
    metrics = save_pose(directory, aligned)
    if filtered is not None:
        if (len(slip) < 2 or slip[0, 0] > -0.16 or slip[-1, 0] < aligned[0][-1] - 0.12
                or max(np.diff(slip[:, 0])) > 0.12):
            raise RuntimeError('Slip diagnostics did not cover the trial')
        metrics['filtered'] = save_pose(directory / 'filtered', filtered)
        with (directory / 'slip.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(('sim_s', 'wheel_minus_gyro_rad_s', 'turn_warn',
                             'wheel_minus_imu_delta_v_m_s', 'longitudinal_warn'))
            writer.writerows(slip)
        metrics['slip'] = {
            'samples': len(slip),
            'peak_turn_residual_rad_s': np.max(np.abs(slip[:, 1])),
            'turn_warning_samples': int(slip[:, 2].sum()),
            'peak_longitudinal_residual_m_s': np.max(np.abs(slip[:, 3])),
            'longitudinal_warning_samples': int(slip[:, 4].sum()),
        }
    if visual is not None:
        times = [row[0] for row in paired]
        if (len(times) < 2 or times[0] > 0.12 or times[-1] < aligned[0][-1] - 0.12
                or max(np.diff(times)) > 0.12):
            raise RuntimeError('Paired wheel inputs did not cover the trial')
        metrics['visual'] = save_pose(directory / 'visual', visual)
        with (directory / 'wheel_twists.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(('sim_s', 'wheel_forward_m_s', 'conditioned_forward_m_s'))
            writer.writerows(paired)
        with (directory / 'visual_status.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(('sim_s', 'camera_state', 'forward_constraint', 'p90_flow_px_s', 'message'))
            writer.writerows(status)
        corrected = [t for t, raw, conditioned in paired if raw != conditioned]
        metrics['visual']['corrected_wheel_samples'] = len(corrected)
        metrics['visual']['first_correction_s'] = corrected[0] if corrected else None
        metrics.update(world=world_name, camera_off=camera_off)
    pending = directory / 'metrics.tmp'
    pending.write_text(json.dumps(metrics, indent=2) + '\n')
    pending.replace(directory / 'metrics.json')
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--surface', choices=SURFACES, required=True)
    parser.add_argument('--counts', type=int, choices=(0, 256), default=256)
    parser.add_argument('--scenario', choices=SCENARIOS, action='append')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--resume', action='store_true', help='Skip trials with saved metrics')
    parser.add_argument('--fusion', action='store_true',
                        help='Record filtered odometry and slip diagnostics alongside wheel odometry')
    parser.add_argument('--visual-fusion', action='store_true',
                        help='Run the visual EKF and baseline EKF on the same sensor samples')
    parser.add_argument('--camera-off', action='store_true',
                        help='Omit camera frames from a flat-world visual-fusion trial')
    parser.add_argument('--world', choices=('flat', 'workshop'), default='flat')
    parser.add_argument('--domain', type=int, required=True,
                        help='Unused ROS_DOMAIN_ID for isolating benchmark traffic')
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('--repeat must be positive')
    if args.camera_off and (not args.visual_fusion or args.world != 'flat'):
        parser.error('--camera-off requires --visual-fusion on the flat world')
    if args.world == 'workshop' and (not args.visual_fusion or args.surface != 'stock'):
        parser.error('Workshop trials require --visual-fusion and --surface stock')
    fusion = args.fusion or args.visual_fusion

    def terminate(signum, _frame):
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, terminate)
    output = args.output.resolve()
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_LOG_DIR'] = str(output / 'ros_logs')
    scenarios = args.scenario or DEFAULT_SCENARIOS
    with tempfile.TemporaryDirectory(prefix='mapping-bot-odometry-') as temp:
        if args.world == 'workshop':
            world = Path(get_package_share_directory('mapping_bot_bringup')) / 'worlds' / 'workshop.sdf'
        else:
            world = Path(temp) / 'flat.sdf'
            write_world(world, SURFACES[args.surface], args.visual_fusion and not args.camera_off)
        for trial in range(1, args.repeat + 1):
            for scenario in scenarios:
                os.environ['GZ_PARTITION'] = f'mapping_bot_odom_{os.getpid()}_{trial}_{scenario}'
                run_id = f'{args.surface}/{args.counts}/{scenario}/{trial}'
                directory = output / run_id
                saved = directory / 'metrics.json'
                if saved.exists():
                    previous = json.loads(saved.read_text())
                    if (args.resume and fusion == ('filtered' in previous)
                            and args.visual_fusion == ('visual' in previous)
                            and (not args.visual_fusion or previous.get('world') == args.world
                                 and previous.get('camera_off') == args.camera_off)):
                        continue
                    raise FileExistsError(f'Results already exist in {directory}')
                metrics = save_trial(directory, *run_trial(world, directory, scenario, args.counts,
                                                           fusion, args.visual_fusion),
                                     world_name=args.world, camera_off=args.camera_off)
                summary = (f'{run_id}  wheels RMSE {metrics["pos_rmse_m"]:.4f} m  '
                           f'final yaw error {metrics["yaw_final_deg"]:+.2f} deg')
                if fusion:
                    filtered = metrics['filtered']
                    summary += (f'  |  EKF RMSE {filtered["pos_rmse_m"]:.4f} m  '
                                f'final yaw error {filtered["yaw_final_deg"]:+.2f} deg')
                if args.visual_fusion:
                    visual = metrics['visual']
                    summary += (f'  |  visual EKF RMSE {visual["pos_rmse_m"]:.4f} m  '
                                f'corrected {visual["corrected_wheel_samples"]} wheel samples')
                print(summary, flush=True)


if __name__ == '__main__':
    main()
