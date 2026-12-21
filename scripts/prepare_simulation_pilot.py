"""Capture nine Stonefish runs and derive three network replay cases."""

import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

from auv_diagnostics.integration_agent import DiagnosticAgentIntegration, validate_report
from auv_diagnostics.monitoring import summarize, write_json
from auv_diagnostics.network import replay
from prepare_pilot_dataset import CASES


def load(path):
    return json.loads(path.read_text())


def combine(capture, run_id):
    parts = [load(capture/f'telemetry_window_{index}.json') for index in (2, 3)]
    value = copy.deepcopy(parts[0])
    value.update(run_id=run_id, window_id='w0001', sample_rate_hz=10.0)
    value['window']['start_s'], value['window']['end_s'] = 10.0, 20.0
    value['samples'] = [row for part in parts for row in part['samples']]
    value['sensor_series'] = {source: [row for part in parts
                                      for row in part['sensor_series'][source]]
                              for source in parts[0]['sensor_series']}
    return value


def network_window(original, kind, seed):
    value = copy.deepcopy(original)
    value['run_id'] += '-'+kind.rsplit('_', 1)[-1]
    samples = value['samples']
    packets = [{'sequence': index, 'sent_s': row['stamp_s'], 'sample': row,
                'sensor_series': {source: [entry for entry in series
                    if (10.0 if index == 0 else row['stamp_s']) <= entry['stamp_s']
                    < (samples[index+1]['stamp_s'] if index+1 < len(samples) else 20.0)]
                    for source, series in original['sensor_series'].items()}}
               for index, row in enumerate(samples)]
    options = {'seed': seed, 'delay_s': 0.05}
    if kind == 'communication_delay':
        options['delay_s'] = 0.7
    elif kind == 'communication_loss':
        options['loss'] = 0.25
    else:
        options['link_outage'] = (12, 16)
    result = replay(packets, **options)
    value['samples'] = []
    value['sensor_series'] = {source: [] for source in original['sensor_series']}
    for delivery in result['deliveries']:
        row = copy.deepcopy(delivery['packet']['sample'])
        latency = delivery['received_s']-row['stamp_s']
        row['received_s'] = delivery['received_s']
        row['sources_age_s'] = {source: age+latency
                                for source, age in row['sources_age_s'].items()}
        value['samples'].append(row)
        for source, series in delivery['packet']['sensor_series'].items():
            value['sensor_series'][source].extend(series)
    value['communication'] = {key: result[key] for key in (
        'sent_count', 'received_unique_count', 'loss_pct', 'latency_mean_ms', 'latency_max_ms')}
    value['communication']['observed_events'] = result['observed_events']
    return value, result['evaluation_events']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    cases, outcomes = [], []
    steady = None
    for index, (case_id, label, explanation) in enumerate(CASES):
        directory = args.output/case_id
        directory.mkdir()
        if label == 'communication_anomaly':
            value, events = network_window(steady, case_id, 260000+index)
            annotation = {'evaluation_events': events}
            source_type = 'recorded_simulation_network_replay'
            source_run = steady['run_id']
        else:
            capture = directory/'capture'
            with (directory/'capture.log').open('w') as log:
                subprocess.run([sys.executable, str(args.root/'scripts/capture_propulsion_experiment.py'),
                                '--output', str(capture), '--case', case_id],
                               stdout=log, stderr=subprocess.STDOUT, check=True, timeout=100)
            source_run = load(capture/'monitoring_summary_1.json')['run_id']
            value = combine(capture, source_run)
            annotation = load(capture/'labels.json')
            source_type = 'stonefish_simulation'
            if case_id == 'normal_steady':
                steady = copy.deepcopy(value)
        annotation.update(expected_class=label, explanation=explanation,
                          effect_start_s=annotation.get('fault_start_s', 10.0),
                          recommendation_criteria={
                              'none': 'Учесть команды и переходные процессы.',
                              'propulsion_failure': 'Проверить команду и отклик левого привода.',
                              'navigation_drift': 'Проверить оценку положения, время и DVL.',
                              'communication_anomaly': 'Проверить доставку и восстановление связи.',
                          }[label], review_status='pending_second_reviewer')
        summary = summarize(value)
        report, log = DiagnosticAgentIntegration().diagnose(summary)
        validate_report(report, summary)
        write_json(directory/'window_1.json', value)
        write_json(directory/'summary_1.json', summary)
        write_json(directory/'evaluation.json', annotation)
        write_json(directory/'report.json', report)
        cases.append({'id': case_id, 'run_id': value['run_id'], 'source_run_id': source_run,
                      'source_type': source_type, 'split': 'development',
                      'input': f'{case_id}/window_1.json',
                      'summary': f'{case_id}/summary_1.json',
                      'annotation': f'{case_id}/evaluation.json'})
        outcomes.append({'case_id': case_id, 'expected_class': label,
                         'report': report, 'log': log, 'correct': report['status'] == 'ok'
                         and report['anomaly_type'] == label})
        print(case_id, report['status'], report['anomaly_type'], flush=True)
    write_json(args.output/'manifest.json', {
        'schema_version': '1.0', 'purpose': 'development_and_interface_checks',
        'source_type': 'nine_stonefish_runs_and_three_network_replays',
        'window_seconds': 10, 'llm_tested': False, 'acceptance_accuracy_measured': False,
        'limitations': ['ArduSub is tested separately; captures use a fixed command publisher.',
                        'Navigation faults modify the reported estimate before monitoring.',
                        'Network cases share the normal_steady source run.',
                        'Native series contain all messages received by the collector.',
                        'Second-person annotation review is pending.'], 'cases': cases})
    write_json(args.output/'verification.json', {
        'case_count': len(cases), 'correct': sum(row['correct'] for row in outcomes),
        'llm_tested': False, 'acceptance_accuracy_measured': False, 'results': outcomes})
    write_json(args.output/'sha256.json', {
        str(path.relative_to(args.output)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(args.output.rglob('*.json'))})


if __name__ == '__main__':
    main()
