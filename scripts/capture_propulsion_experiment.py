"""Stonefish: нормальный режим и отказ канала привода до входа физической модели."""

import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/auv_diagnostics'))

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import FluidPressure, Imu  # noqa: E402
from std_msgs.msg import Float64MultiArray, String  # noqa: E402
from stonefish_ros2.msg import DVL, ThrusterState  # noqa: E402
from auv_diagnostics.monitoring import (  # noqa: E402
    THRUSTER_IDS, ned_to_enu, orientation_to_enu, write_json,
)
from check_stonefish_integration import vector, quaternion, window  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case', choices=(
        'normal_steady', 'normal_deceleration', 'normal_reverse', 'propulsion_stop',
        'propulsion_partial', 'propulsion_progressive', 'navigation_ramp',
        'navigation_jump', 'navigation_recovery'), default='propulsion_stop')
    parser.add_argument('--fault-start', type=float, default=None)
    parser.add_argument('--navigation-size', type=float, default=3.0)
    parser.add_argument('--navigation-rate', type=float, default=0.6)
    parser.add_argument('--thruster', choices=THRUSTER_IDS, default=THRUSTER_IDS[0])
    parser.add_argument('--remaining-thrust', type=float, default=0.2,
                        help='Remaining normalized motor command, not measured thrust fraction')
    parser.add_argument('--command', type=float, default=0.3)
    parser.add_argument('--vertical-command', type=float, default=0.0)
    parser.add_argument('--duration', type=int, default=20)
    args = parser.parse_args()
    if args.duration < 20 or args.duration % 5:
        parser.error('duration must be at least 20 seconds and divisible by 5')
    if not (0 <= args.remaining_thrust <= 1 and 0 < args.command <= 1
            and abs(args.vertical_command) <= 1 and args.navigation_size >= 0
            and args.navigation_rate >= 0):
        parser.error('invalid fault or command parameters')
    onset = args.fault_start if args.fault_start is not None else (
        12 if args.case in ('navigation_jump', 'navigation_recovery') else 10)
    if not 5 <= onset < args.duration-5:
        parser.error('fault onset must leave a baseline and a complete later window')
    count = args.duration//5
    motor = THRUSTER_IDS.index(args.thruster)
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('propulsion_experiment')
    cache, rows, truth, commands, summaries = {}, [], [], [], {}
    run_id = 'run-'+uuid4().hex[:12]
    epoch = None
    sensor_series = {name: [] for name in (
        'pressure', 'imu', 'dvl', 'navigation', 'thruster_state')}
    processes, logs = [], []

    def start(name, command):
        log = (args.output/f'{name}.log').open('w')
        logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append(process)
        return process

    def remember(key, message):
        from rosidl_runtime_py.convert import message_to_ordereddict

        stamp = node.get_clock().now().nanoseconds/1e9
        elapsed = stamp-epoch if epoch is not None else -1
        if key == 'navigation' and elapsed >= 0:
            message = copy.deepcopy(message)
            offset = 0.0
            if args.case == 'navigation_ramp':
                offset = max(0, elapsed-onset)*args.navigation_rate
            elif args.case == 'navigation_jump' and elapsed >= onset:
                offset = args.navigation_size
            elif args.case == 'navigation_recovery' and onset <= elapsed < onset+6:
                offset = args.navigation_size
            # Stonefish position is NED. Its y component becomes ENU x.
            message.pose.pose.position.y += offset
        cache[key] = message
        if elapsed >= 0 and key in sensor_series:
            sensor_series[key].append({'stamp_s': elapsed,
                                      'message': message_to_ordereddict(message)})

    for key, topic, kind in [
        ('pressure', '/auv_01/pressure', FluidPressure), ('imu', '/auv_01/imu', Imu),
        ('dvl', '/auv_01/dvl', DVL), ('navigation', '/auv_01/navigation', Odometry),
        ('thruster_state', '/auv_01/thruster_state', ThrusterState),
        ('truth', '/evaluation/auv_01/ground_truth', Odometry),
    ]:
        node.create_subscription(kind, topic, lambda msg, k=key: remember(k, msg),
                                 qos_profile_sensor_data)
    node.create_subscription(String, '/auv_01/monitoring_summary',
                             lambda msg: summaries.update({json.loads(msg.data)['window_id']:
                                                           json.loads(msg.data)}), 10)
    request_publisher = node.create_publisher(Float64MultiArray, '/auv_01/thruster_request', 10)
    applied_publisher = node.create_publisher(Float64MultiArray, '/auv_01/thruster_command', 10)
    windows = node.create_publisher(String, '/auv_01/telemetry_window', 10)
    try:
        start('monitor', [sys.executable, '-c',
              'from auv_diagnostics.diagnostic_nodes import monitor_main; monitor_main()',
              '--ros-args', '-r', '__ns:=/auv_01'])
        simulator = start('stonefish', ['ros2', 'run', 'stonefish_ros2',
                          'stonefish_simulator_nogpu', str(ROOT/'scenarios')+'/',
                          str(ROOT/'scenarios/integration.scn'), '100.0'])
        until = time.monotonic()+45
        while len(cache) < 6 and time.monotonic() < until:
            if simulator.poll() is not None:
                raise RuntimeError('Stonefish stopped')
            rclpy.spin_once(node, timeout_sec=0.05)
        if len(cache) != 6:
            raise RuntimeError('Missing Stonefish topics')
        epoch = node.get_clock().now().nanoseconds/1e9
        begin, next_sample, published = time.monotonic(), 0.0, set()
        while time.monotonic()-begin < args.duration+0.15:
            rclpy.spin_once(node, timeout_sec=0.003)
            elapsed = node.get_clock().now().nanoseconds/1e9-epoch
            requested = [args.command, args.command, args.vertical_command, args.vertical_command]
            if args.case == 'normal_deceleration' and elapsed >= 12:
                requested[:2] = [args.command/2]*2
            if args.case == 'normal_reverse' and elapsed >= 12:
                requested[:2] = [-args.command]*2
            applied = list(requested)
            if args.case == 'propulsion_stop' and elapsed >= onset:
                applied[motor] = 0.0
            if args.case == 'propulsion_partial' and elapsed >= onset:
                applied[motor] *= args.remaining_thrust
            if args.case == 'propulsion_progressive' and elapsed >= onset:
                applied[motor] *= max(0, 1-(elapsed-onset)/5)
            request_publisher.publish(Float64MultiArray(data=requested))
            applied_publisher.publish(Float64MultiArray(data=applied))
            if elapsed < next_sample:
                continue
            next_sample += 0.1
            now = node.get_clock().now().nanoseconds/1e9
            state, imu, nav, dvl = (cache[k] for k in ('thruster_state', 'imu', 'navigation', 'dvl'))
            sample = {'stamp_s': elapsed, 'stamp_ros_s': now, 'sequence': len(rows),
                      'sources_age_s': {k: max(0, now-(m.header.stamp.sec+m.header.stamp.nanosec/1e9))
                                        for k, m in cache.items() if k != 'truth'},
                      'pressure_pa': cache['pressure'].fluid_pressure,
                      'depth_m': cache['pressure'].fluid_pressure/(1031*9.81),
                      'orientation_xyzw': orientation_to_enu(quaternion(imu.orientation)),
                      'angular_velocity_rad_s': vector(imu.angular_velocity),
                      'linear_acceleration_m_s2': vector(imu.linear_acceleration),
                      'position_estimate_m': ned_to_enu(vector(nav.pose.pose.position)),
                      'dvl_velocity_body_m_s': vector(dvl.velocity), 'dvl_altitude_m': dvl.altitude,
                      'dvl_valid': dvl.altitude >= 0 and all(math.isfinite(v) for v in vector(dvl.velocity)),
                      'thrusters': [{'id': ident, 'command': requested[i],
                                    'command_sent': requested[i],
                                    'applied_command': state.setpoint[i]/400,
                                    'setpoint_rad_s': state.setpoint[i], 'rpm': state.rpm[i],
                                    'thrust_n': state.thrust[i], 'torque_nm': state.torque[i]}
                                   for i, ident in enumerate(THRUSTER_IDS)], 'expected_motion': None}
            rows.append(sample)
            ground = cache['truth']
            truth.append({'stamp_s': elapsed,
                          'position_m': ned_to_enu(vector(ground.pose.pose.position))})
            commands.append({'stamp_s': elapsed, 'requested': requested, 'applied': applied})
            for index in range(min(count, int(elapsed//5))):
                if index not in published:
                    value = window(rows, run_id, index, sensor_series)
                    write_json(args.output/f'telemetry_window_{index}.json', value)
                    windows.publish(String(data=json.dumps(value)))
                    published.add(index)
        until = time.monotonic()+5
        while len(summaries) < count and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        if len(summaries) != count:
            raise RuntimeError('Monitoring summaries missing')
        for index in range(count):
            write_json(args.output/f'monitoring_summary_{index}.json', summaries[f'w{index:04}'])
        write_json(args.output/'evaluation_ground_truth.json', truth)
        write_json(args.output/'actuator_commands.json', commands)
        kind = 'normal' if args.case.startswith('normal_') else args.case.split('_')[0]
        window_labels = {}
        for index in range(count):
            start_s, end_s = index*5, (index+1)*5
            active = kind != 'normal' and end_s > onset
            if args.case == 'navigation_recovery' and start_s >= onset+6:
                active = False
            window_labels[f'w{index:04}'] = kind if active else 'normal'
        control = f'w{int(onset//5):04}'
        write_json(args.output/'labels.json', {
            'fault_start_s': None if kind == 'normal' else onset,
            'fault_end_s': onset+6 if args.case == 'navigation_recovery' else None,
            'fault_type': kind, 'case': args.case,
            'component': args.thruster if kind == 'propulsion' else
                         ('navigation_estimate' if kind == 'navigation' else None),
            'parameters': {'navigation_size_m': args.navigation_size,
                           'navigation_rate_m_s': args.navigation_rate,
                           'remaining_command_fraction': args.remaining_thrust,
                           'horizontal_command': args.command,
                           'vertical_command': args.vertical_command},
            'injection': 'requested/applied motor channel or navigation observation, before monitoring',
            'window_seconds': 5,
            'control_window': control if kind != 'normal' else 'w0001',
            'window_labels': window_labels,
            'review_status': 'pending_second_reviewer',
            'autopilot': 'test controller; ArduSub not running in this experiment'})
        normal = summaries['w0001']['features']['thrusters'][args.thruster]['rpm']['mean']
        failed = summaries[f'w{count-1:04}']['features']['thrusters'][args.thruster]['rpm']['mean']
        checks = {'all_monitoring_windows': len(summaries) == count,
                  'normal_data_complete': summaries['w0001']['status'] == 'ok',
                  'fault_data_complete': summaries[f'w{count-1:04}']['status'] == 'ok',
                  'native_rows_captured': all(sensor_series.values())}
        if args.case == 'propulsion_stop':
            checks['rpm_fell_in_physics'] = abs(failed) < 0.1*abs(normal)
        if args.case.startswith('propulsion_'):
            baseline = args.command if motor < 2 else args.vertical_command
            checks['request_unchanged'] = all(c['requested'][motor] == baseline for c in commands)
        write_json(args.output/'verification.json', {'checks': checks,
                   'normal_rpm_mean': normal, 'failed_rpm_mean': failed,
                   'sensor_sample_count': len(rows), 'llm_inference_tested': False})
        print(json.dumps(checks))
        if not all(checks.values()):
            raise SystemExit(1)
    finally:
        applied_publisher.publish(Float64MultiArray(data=[0.0]*4))
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
