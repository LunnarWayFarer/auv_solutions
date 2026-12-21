"""Проверка ROS2 и HTTP-интерфейса на записанном окне. HTTP-сервис здесь подменяет LLM."""

import argparse
import copy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import rclpy
from std_msgs.msg import String

from auv_diagnostics.api import handler
from auv_diagnostics.diagnostic import DiagnosticAgent, Ollama
from auv_diagnostics.monitoring import summarize


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('/review'))
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    source = (args.root/'reports/ardusub-stage/integration-5f283775aba9/telemetry_window_1.json')
    window = json.loads(source.read_text())

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def do_POST(self):
            request = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            payload = json.loads(request['messages'][1]['content'])
            mode = round((payload['window']['start_s']-5)/5)
            if mode == 2:
                self.send_error(503)
                return
            answer = {'anomaly_type': 'unknown', 'confidence': None,
                      'evidence': [{'field': 'features.depth_m.mean',
                                    'value': 999.0 if mode == 1
                                    else payload['features']['depth_m']['mean']}],
                      'recommendations': ['Inspect the next window.'], 'rag_references': []}
            body = json.dumps({'message': {'content': json.dumps(answer)}}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    api = ThreadingHTTPServer(('127.0.0.1', 0), handler(DiagnosticAgent(
        Ollama('http-test-double', f'http://127.0.0.1:{server.server_port}'))))
    threading.Thread(target=api.serve_forever, daemon=True).start()
    rclpy.init()
    observer = rclpy.create_node('diagnostic_pipeline_check')
    publisher = observer.create_publisher(String, '/auv_01/telemetry_window', 10)
    reports = {}
    subscription = observer.create_subscription(
        String, '/auv_01/diagnostics/report',
        lambda message: reports.update({json.loads(message.data)['window_id']:
                                        json.loads(message.data)}), 10)
    processes, logs = [], []
    functions = ['monitor_main', 'diagnostic_main', 'recorder_main']
    try:
        for function in functions:
            log = (args.output/f'{function}.log').open('w')
            logs.append(log)
            parameters = ['--ros-args', '-r', '__ns:=/auv_01']
            if function == 'diagnostic_main':
                parameters += ['-p', 'model:=http-test-double', '-p',
                               f'url:=http://127.0.0.1:{server.server_port}', '-p',
                               f'knowledge:={args.root}/knowledge/documents.json']
            if function == 'recorder_main':
                parameters += ['-p', f'output:={args.output}/reports.jsonl']
            processes.append(subprocess.Popen(
                ['python3', '-c', f'from auv_diagnostics.diagnostic_nodes import {function}; '
                 f'{function}()', *parameters], stdout=log, stderr=subprocess.STDOUT,
                env=os.environ.copy()))
        deadline = time.monotonic()+20
        while time.monotonic() < deadline and publisher.get_subscription_count() == 0:
            rclpy.spin_once(observer, timeout_sec=0.1)
        if publisher.get_subscription_count() == 0:
            raise RuntimeError('Monitoring subscriber did not start')
        # Подписчики отчёта должны обнаружиться до первого окна (volatile QoS).
        until = time.monotonic()+2
        while time.monotonic() < until:
            rclpy.spin_once(observer, timeout_sec=0.1)
        for index in range(4):
            value = copy.deepcopy(window)
            value['window_id'] = f'check-{index}'
            value['window']['start_s'] += index*5
            value['window']['end_s'] += index*5
            for sample in value['samples']:
                sample['stamp_s'] += index*5
                if index == 3:
                    sample['dvl_valid'] = False
            publisher.publish(String(data=json.dumps(value)))
            deadline = time.monotonic()+15
            while value['window_id'] not in reports and time.monotonic() < deadline:
                rclpy.spin_once(observer, timeout_sec=0.1)
        until = time.monotonic()+1
        while time.monotonic() < until:
            rclpy.spin_once(observer, timeout_sec=0.1)
        expected = ['ok', 'invalid_response', 'model_error', 'insufficient_data']
        checks = {f'case_{i}_{status}': reports.get(f'check-{i}', {}).get('status') == status
                  for i, status in enumerate(expected)}
        persisted = [json.loads(line) for line in (args.output/'reports.jsonl').read_text().splitlines()]
        checks['four_persisted_reports'] = len(persisted) == 4
        checks['all_identity_preserved'] = all(r['run_id'] == window['run_id'] for r in persisted)
        api_url = f'http://127.0.0.1:{api.server_port}'
        with urlopen(api_url+'/health', timeout=5) as response:
            checks['api_health'] = json.load(response)['status'] == 'service_running'
        request = Request(api_url+'/diagnose', json.dumps(summarize(window)).encode(),
                          headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=5) as response:
            checks['api_diagnose'] = json.load(response)['status'] == 'ok'
        try:
            urlopen(Request(api_url+'/diagnose', b'{',
                            headers={'Content-Type': 'application/json'}), timeout=5)
        except HTTPError as error:
            checks['api_bad_json'] = error.code == 400
        result = {'scope': 'ROS2 monitoring + diagnostic HTTP interface + report persistence',
                  'llm_inference_tested': False, 'model': 'http-test-double', 'checks': checks}
        (args.output/'verification.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result))
        if not all(checks.values()):
            raise SystemExit(1)
    finally:
        for process in processes:
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        for log in logs:
            log.close()
        observer.destroy_subscription(subscription)
        observer.destroy_node()
        rclpy.shutdown()
        server.shutdown()
        server.server_close()
        api.shutdown()
        api.server_close()


if __name__ == '__main__':
    main()
