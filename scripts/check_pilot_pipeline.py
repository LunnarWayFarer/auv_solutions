"""Replay development windows through ROS2 monitoring, integration agent and recorder."""

import argparse
import copy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from auv_diagnostics.integration_agent import validate_report
from auv_diagnostics.monitoring import summarize, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads((args.dataset/'manifest.json').read_text())
    rclpy.init()
    node = rclpy.create_node('pilot_pipeline_observer')
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    windows = node.create_publisher(String, '/auv_01/telemetry_window', qos)
    summaries = node.create_publisher(String, '/auv_01/monitoring_summary', qos)
    received, inputs, statuses = {}, {}, []
    def key(value):
        return (value['run_id'], value['vehicle_id'], value['window_id'])

    node.create_subscription(String, '/auv_01/monitoring_summary',
                             lambda msg: inputs.update({key(json.loads(msg.data)):
                                                       json.loads(msg.data)}), qos)
    node.create_subscription(String, '/auv_01/diagnostics/report',
                             lambda msg: received.update({key(json.loads(msg.data)):
                                                         json.loads(msg.data)}), qos)
    node.create_subscription(String, '/auv_01/diagnostics/status',
                             lambda msg: statuses.append(json.loads(msg.data)), qos)
    processes, logs, checks = [], [], {}

    def wait_for(predicate, seconds=10):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            if predicate():
                return
            if any(process.poll() is not None for process in processes):
                raise RuntimeError('A ROS2 node exited; inspect node logs')
            rclpy.spin_once(node, timeout_sec=0.05)
        raise TimeoutError('ROS2 result did not arrive')

    def start(function, parameters=()):
        log = (args.output/f'{function}-{len(processes)}.log').open('w')
        logs.append(log)
        proc = subprocess.Popen([
            sys.executable, '-c',
            f'from auv_diagnostics.diagnostic_nodes import {function}; {function}()',
            '--ros-args', '-r', '__ns:=/auv_01', *parameters],
            stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())
        processes.append(proc)

    def stop():
        for process in processes:
            process.terminate()
        for process in processes:
            process.wait(timeout=10)
        processes.clear()

    def send_window(value):
        windows.publish(String(data=json.dumps(value, allow_nan=False)))
        wait_for(lambda: key(value) in received)
        validate_report(received[key(value)], inputs[key(value)])
        assert inputs[key(value)]['telemetry']['samples'] == value['samples']
        return received[key(value)]

    class PingHandler(BaseHTTPRequestHandler):
        slow = True

        def log_message(self, *_args):
            pass

        def do_POST(self):
            self.rfile.read(int(self.headers['Content-Length']))
            if self.slow:
                time.sleep(1)
            self.send_response(200)
            self.end_headers()
            try:
                self.wfile.write(json.dumps({'message': {'content': '{"ok": true}'}}).encode())
            except BrokenPipeError:
                pass

    server = ThreadingHTTPServer(('127.0.0.1', 0), PingHandler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    outcomes = []
    try:
        start('monitor_main')
        start('diagnostic_main', ['-p', 'mode:=integration'])
        record_path = args.output/'reports.jsonl'
        start('recorder_main', ['-p', f'output:={record_path}'])
        wait_for(lambda: windows.get_subscription_count() > 0
                 and summaries.get_subscription_count() >= 2)
        # Volatile subscribers must be discovered before the first publication.
        time.sleep(1)
        for case in manifest['cases']:
            window = json.loads((args.dataset/case['input']).read_text())
            report = send_window(window)
            annotation = json.loads((args.dataset/case['annotation']).read_text())
            outcomes.append({'case_id': case['id'], 'expected_class': annotation['expected_class'],
                             'report': report, 'correct': report['status'] == 'ok'
                             and report['anomaly_type'] == annotation['expected_class']})
        reference = json.loads((args.dataset/manifest['cases'][0]['input']).read_text())
        empty = copy.deepcopy(reference)
        empty['window_id'] = 'missing-data'
        empty['samples'] = []
        empty['communication'] = {}
        checks['missing_data'] = send_window(empty)['status'] == 'insufficient_data'
        malformed = copy.deepcopy(reference)
        malformed['samples'][0]['nested'] = {'expected_class': 'none'}
        before = len(statuses)
        windows.publish(String(data=json.dumps(malformed)))
        wait_for(lambda: len(statuses) > before)
        checks['labels_rejected'] = statuses[-1]['status'] == 'invalid_input'
        before = len(statuses)
        windows.publish(String(data='{invalid json'))
        wait_for(lambda: len(statuses) > before)
        checks['bad_json_rejected'] = statuses[-1]['status'] == 'invalid_input'
        bad = summarize(reference)
        bad['window_id'] = 'nullable-statistics'
        for thruster in bad['features']['thrusters'].values():
            thruster['command_steady_rpm']['mean'] = None
        summaries.publish(String(data=json.dumps(bad)))
        wait_for(lambda: key(bad) in received)
        checks['nullable_statistics_error'] = received[key(bad)]['status'] == 'error'
        reference['window_id'] = 'recovery'
        checks['recovery_after_invalid_input'] = send_window(reference)['status'] == 'ok'
        wait_for(lambda: record_path.exists()
                 and len(record_path.read_text().splitlines()) == len(received))
        checks['all_reports_persisted'] = True
        stop()
        start('diagnostic_main', ['-p', 'mode:=integration', '-p', 'use_ollama:=true',
                                 '-p', 'model:=transport-test', '-p', 'timeout_s:=0.5',
                                 '-p', f'url:=http://127.0.0.1:{server.server_port}'])
        wait_for(lambda: summaries.get_subscription_count() >= 2)
        time.sleep(1)
        value = summarize(reference)
        value['window_id'] = 'http-timeout'
        summaries.publish(String(data=json.dumps(value)))
        wait_for(lambda: key(value) in received)
        checks['http_timeout'] = received[key(value)]['status'] == 'error'
        before = len(statuses)
        for index in range(10):
            value = copy.deepcopy(value)
            value['window_id'] = f'queue-{index}'
            summaries.publish(String(data=json.dumps(value)))
        wait_for(lambda: any(s.get('status') == 'busy' for s in statuses[before:]))
        wait_for(lambda: sum(k[2].startswith('queue-') for k in received)
                 +sum(s.get('status') == 'busy' for s in statuses[before:]) == 10)
        checks['queue_overload_accounted'] = True
        PingHandler.slow = False
        value['window_id'] = 'http-recovery'
        summaries.publish(String(data=json.dumps(value)))
        wait_for(lambda: key(value) in received)
        checks['http_recovery'] = received[key(value)]['status'] == 'ok'
        checks['twelve_development_cases'] = len(outcomes) == 12 and all(
            row['correct'] for row in outcomes)
        write_json(args.output/'verification.json', {
            'checks': checks, 'results': outcomes, 'statuses': statuses,
            'ros_distribution': os.environ.get('ROS_DISTRO'),
            'python_version': sys.version, 'real_llm_tested': False,
            'http_service': 'local test double for latency and timeout checks',
            'source_type': manifest['source_type'], 'acceptance_accuracy_measured': False})
        print(json.dumps(checks))
        if not all(checks.values()):
            raise SystemExit(1)
    finally:
        stop()
        server.shutdown()
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
