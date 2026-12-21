"""Send the complete captured dataset through monitor, agent and recorder."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String

from auv_diagnostics.integration_agent import validate_report
from auv_diagnostics.monitoring import write_json


def load(path):
    return json.loads(path.read_text())


def key(value):
    return tuple(value[k] for k in ('run_id', 'vehicle_id', 'window_id'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('sprint_dataset_observer')
    summaries, reports = {}, {}
    publisher = node.create_publisher(String, '/auv_01/telemetry_window', 10)
    node.create_subscription(String, '/auv_01/monitoring_summary',
        lambda msg: summaries.update({key(json.loads(msg.data)): json.loads(msg.data)}), 10)
    node.create_subscription(String, '/auv_01/diagnostics/report',
        lambda msg: reports.update({key(json.loads(msg.data)): json.loads(msg.data)}), 10)
    processes, logs, checked = [], [], []
    try:
        for name, function, extra in (
                ('monitor', 'monitor_main', []),
                ('agent', 'diagnostic_main', ['-p', 'mode:=integration']),
                ('recorder', 'recorder_main', ['-p', f'output:={args.output}/reports.jsonl'])):
            log = (args.output/f'{name}.log').open('w')
            logs.append(log)
            processes.append(subprocess.Popen([
                sys.executable, '-c', f'from auv_diagnostics.diagnostic_nodes import {function}; '
                f'{function}()', '--ros-args', '-r', '__ns:=/auv_01', *extra],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        until = time.monotonic()+15
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
            if (publisher.get_subscription_count() and
                    node.count_subscribers('/auv_01/monitoring_summary') >= 2 and
                    node.count_subscribers('/auv_01/diagnostics/report') >= 2):
                break
        for case in load(args.dataset/'manifest.json')['cases']:
            for input_path, summary_path in zip(case['windows'], case['summaries']):
                value = load(args.dataset/input_path)
                identity = key(value)
                publisher.publish(String(data=json.dumps(value)))
                until = time.monotonic()+20
                while identity not in reports and time.monotonic() < until:
                    if any(p.poll() is not None for p in processes):
                        raise RuntimeError('ROS2 worker stopped')
                    rclpy.spin_once(node, timeout_sec=.05)
                if identity not in reports or identity not in summaries:
                    raise RuntimeError(f'Missing report or summary: {identity}')
                received = summaries.pop(identity)
                report = reports.pop(identity)
                validate_report(report, received)
                if received['telemetry']['samples'] != value['samples'] or (
                        received['telemetry']['sensor_series'] != value['sensor_series']):
                    raise ValueError('ROS2 monitor changed received source rows')
                expected = load(args.dataset/summary_path)
                actual_nav = received['features']['navigation_dead_reckoning_residual_m']
                expected_nav = expected['features']['navigation_dead_reckoning_residual_m']
                if actual_nav['valid'] != expected_nav['valid'] or (actual_nav['valid'] and
                        not math.isclose(actual_nav['mean'], expected_nav['mean'], abs_tol=1e-10)):
                    raise ValueError('Navigation reference changed across ROS2 windows')
                checked.append({'case_id': case['id'], 'window_id': value['window_id'],
                                'run_id': value['run_id'], 'status': report['status'],
                                'anomaly_type': report['anomaly_type']})
        until = time.monotonic()+2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        stored = [json.loads(line) for line in (args.output/'reports.jsonl').read_text().splitlines()]
        if len(stored) != len(checked):
            raise ValueError('Recorder lost or duplicated a report')
        write_json(args.output/'verification.json', {
            'checks': {'all_windows_reported': True, 'full_rows_preserved': True,
                       'ten_field_contract': True, 'navigation_reference_preserved': True,
                       'all_reports_recorded': True},
            'case_count': len({r['case_id'] for r in checked}), 'window_count': len(checked),
            'llm_diagnosis': False, 'results': checked})
        print(json.dumps({'cases': len({r['case_id'] for r in checked}),
                          'windows': len(checked), 'all_checks_passed': True}))
    finally:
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
