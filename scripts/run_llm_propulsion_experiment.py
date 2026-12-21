"""Один сценарий, два контрольных окна: реальная LLM через ROS2 и парный вариант без RAG."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/auv_diagnostics'))

import rclpy  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from auv_diagnostics.diagnostic import DiagnosticAgent, Ollama  # noqa: E402
from auv_diagnostics.evaluation import threshold  # noqa: E402
from auv_diagnostics.monitoring import write_json  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--url', default='http://host.docker.internal:11434')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    cases = [('normal', 'w0001', args.capture/'monitoring_summary_1.json'),
             ('propulsion', 'w0003', args.capture/'monitoring_summary_3.json')]
    with urlopen(args.url+'/api/tags', timeout=10) as response:
        installed = json.load(response)
    with urlopen(args.url+'/api/version', timeout=10) as response:
        version = json.load(response)
    write_json(args.output/'runtime.json', {'model': args.model, 'ollama': version,
               'installed_models': installed, 'final_project_model_selected': False,
               'scope': 'one scenario, two correlated windows; not an accuracy benchmark',
               'options': {'temperature': 0, 'num_predict': 800, 'num_ctx': 4096}})
    rclpy.init()
    observer = rclpy.create_node('llm_experiment_observer')
    publisher = observer.create_publisher(String, '/auv_01/monitoring_summary', 10)
    reports = {}
    observer.create_subscription(String, '/auv_01/diagnostics/report',
         lambda msg: reports.update({json.loads(msg.data)['window_id']: json.loads(msg.data)}), 10)
    processes, logs = [], []
    try:
        for function in ('diagnostic_main', 'recorder_main'):
            log = (args.output/f'{function}.log').open('w')
            logs.append(log)
            parameters = ['--ros-args', '-r', '__ns:=/auv_01']
            if function == 'diagnostic_main':
                parameters += ['-p', f'model:={args.model}', '-p', f'url:={args.url}',
                               '-p', 'timeout_s:=300.0', '-p',
                               f'knowledge:={ROOT}/knowledge/documents.json']
            else:
                parameters += ['-p', f'output:={args.output}/ros2_reports.jsonl']
            processes.append(subprocess.Popen([sys.executable, '-c',
                f'from auv_diagnostics.diagnostic_nodes import {function}; {function}()',
                *parameters], stdout=log, stderr=subprocess.STDOUT))
        deadline = time.monotonic()+20
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(observer, timeout_sec=0.1)
        if publisher.get_subscription_count() == 0:
            raise RuntimeError('Diagnostic ROS2 subscriber did not start')
        until = time.monotonic()+2
        while time.monotonic() < until:
            rclpy.spin_once(observer, timeout_sec=0.1)
        comparisons = []
        for label, window_id, path in cases:
            summary = json.loads(path.read_text())
            publisher.publish(String(data=json.dumps(summary)))
            deadline = time.monotonic()+330
            while window_id not in reports and time.monotonic() < deadline:
                rclpy.spin_once(observer, timeout_sec=0.2)
            if window_id not in reports:
                raise RuntimeError('No ROS2 report before deadline')
            report = reports[window_id]
            write_json(args.output/f'rag_{label}.json', report)
            comparisons.append({'window_id': window_id, 'expected_class': label,
                                'threshold': threshold(summary),
                                'rag': report['anomaly_type'], 'rag_status': report['status'],
                                'rag_correct': report['status'] == 'ok'
                                and report['anomaly_type'] == label,
                                'rag_latency_ms': report['latency_ms']})
        until = time.monotonic()+1
        while time.monotonic() < until:
            rclpy.spin_once(observer, timeout_sec=0.1)
        runtime = Ollama(args.model, args.url, timeout_s=300)
        for (label, _, path), comparison in zip(cases, comparisons):
            summary = json.loads(path.read_text())
            report = DiagnosticAgent(runtime).diagnose(summary)
            write_json(args.output/f'without_rag_{label}.json', report)
            comparison.update(without_rag=report['anomaly_type'],
                              without_rag_status=report['status'],
                              without_rag_correct=report['status'] == 'ok'
                              and report['anomaly_type'] == label,
                              without_rag_latency_ms=report['latency_ms'])
        write_json(args.output/'comparison.json', {'independent_scenarios': 1,
                   'control_windows': 2, 'results': comparisons,
                   'acceptance_accuracy_measured': False,
                   'llm_inference_tested': True,
                   'retrieval_backend': 'lexical', 'chroma_tested': False})
        print(json.dumps(comparisons))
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
        observer.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
