"""Run the existing ArduSub exercise with the integration agent and ten-field recorder."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String

from auv_diagnostics.integration_agent import validate_report
from auv_diagnostics.monitoring import write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('live_pilot_observer')
    summaries, reports = {}, {}
    node.create_subscription(String, '/auv_01/monitoring_summary',
                             lambda msg: summaries.update({json.loads(msg.data)['window_id']:
                                                           json.loads(msg.data)}), 10)
    node.create_subscription(String, '/auv_01/diagnostics/report',
                             lambda msg: reports.update({json.loads(msg.data)['window_id']:
                                                         json.loads(msg.data)}), 10)
    processes, logs = [], []

    def start(name, command):
        log = (args.output/f'{name}.log').open('w')
        logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   env=os.environ.copy())
        processes.append(process)
        return process

    try:
        start('agent', [sys.executable, '-c',
                       'from auv_diagnostics.diagnostic_nodes import diagnostic_main; diagnostic_main()',
                       '--ros-args', '-r', '__ns:=/auv_01', '-p', 'mode:=integration'])
        start('recorder', [sys.executable, '-c',
                          'from auv_diagnostics.diagnostic_nodes import recorder_main; recorder_main()',
                          '--ros-args', '-r', '__ns:=/auv_01', '-p',
                          f'output:={args.output}/reports.jsonl'])
        time.sleep(2)
        capture = start('exercise', [sys.executable,
                        str(args.root/'scripts/check_ardusub_integration.py'),
                        '--output-root', str(args.output/'capture')])
        until = time.monotonic()+120
        while capture.poll() is None and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        if capture.poll() is None:
            raise TimeoutError('ArduSub exercise did not finish')
        if capture.returncode:
            raise RuntimeError('ArduSub exercise failed; inspect exercise.log')
        until = time.monotonic()+5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        counts = {}
        for ident, summary in summaries.items():
            validate_report(reports[ident], summary)
            counts[ident] = {source: len(rows)
                             for source, rows in summary['telemetry']['sensor_series'].items()}
        checks = {'five_windows_received': len(summaries) == 5,
                  'one_report_per_window': set(summaries) == set(reports),
                  'native_sensor_rows_transmitted': bool(counts)
                  and all(all(number > 0 for number in row.values()) for row in counts.values()),
                  'imu_native_rate_preserved': bool(counts)
                  and all(row['imu'] > row['pressure'] for row in counts.values())}
        write_json(args.output/'verification.json', {
            'checks': checks, 'sensor_series_counts': counts,
            'report_statuses': {key: value['status'] for key, value in reports.items()},
            'real_simulation': True, 'real_llm_tested': False,
            'fault_scenarios': False, 'window_seconds': 5,
            'scope': 'ArduSub manual exercise and live monitoring/integration reports'})
        print(json.dumps(checks))
        if not all(checks.values()):
            raise SystemExit(1)
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=10)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
