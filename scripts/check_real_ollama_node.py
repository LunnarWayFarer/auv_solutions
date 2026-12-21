"""Exercise real Ollama through the ROS2 worker and ten-field report contract."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.request import urlopen

import rclpy
from std_msgs.msg import String

from auv_diagnostics.integration_agent import validate_report
from auv_diagnostics.monitoring import write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--summary', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--model', default='qwen2.5:1.5b')
    parser.add_argument('--url', default='http://host.docker.internal:11434')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    with urlopen(args.url+'/api/tags', timeout=10) as response:
        write_json(args.output/'models.json', json.load(response))
    value = json.loads(args.summary.read_text())
    rclpy.init()
    node = rclpy.create_node('real_ollama_observer')
    publisher = node.create_publisher(String, '/auv_01/monitoring_summary', 10)
    reports = []
    node.create_subscription(String, '/auv_01/diagnostics/report',
                             lambda msg: reports.append(json.loads(msg.data)), 10)
    checks = {}
    try:
        for mode in ('integration', 'llm'):
            reports.clear()
            with (args.output/f'{mode}.log').open('w') as log:
                process = subprocess.Popen([
                    sys.executable, '-c',
                    'from auv_diagnostics.diagnostic_nodes import diagnostic_main; diagnostic_main()',
                    '--ros-args', '-r', '__ns:=/auv_01', '-p', f'mode:={mode}',
                    '-p', 'report_format:=ten_field', '-p', f'model:={args.model}',
                    '-p', f'url:={args.url}', '-p', 'timeout_s:=120.0',
                    *(['-p', 'use_ollama:=true'] if mode == 'integration' else [])],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    until = time.monotonic()+15
                    while publisher.get_subscription_count() == 0 and time.monotonic() < until:
                        if process.poll() is not None:
                            raise RuntimeError(f'{mode} node stopped')
                        rclpy.spin_once(node, timeout_sec=0.1)
                    if publisher.get_subscription_count() == 0:
                        raise RuntimeError('No diagnostic subscription')
                    publisher.publish(String(data=json.dumps(value)))
                    until = time.monotonic()+150
                    while not reports and time.monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=0.1)
                    if not reports:
                        raise RuntimeError('No report from real Ollama node')
                    validate_report(reports[0], value)
                    write_json(args.output/f'{mode}_report.json', reports[0])
                    checks[mode+'_contract'] = True
                    checks[mode+'_completed_without_error'] = reports[0]['status'] != 'error'
                finally:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    write_json(args.output/'verification.json', {
        'checks': checks, 'real_ollama': True, 'model': args.model,
        'colleague_full_agent': False, 'quality_evaluation': False})
    print(json.dumps(checks))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
