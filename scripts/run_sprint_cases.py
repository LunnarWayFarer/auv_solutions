"""Fresh Stonefish captures, network replays and separate evaluation labels."""

import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.integration_agent import DiagnosticAgentIntegration  # noqa: E402
from auv_diagnostics.annotations import window_labels  # noqa: E402
from auv_diagnostics.monitoring import summarize, write_json  # noqa: E402
from auv_diagnostics.navigation import NavigationTracker  # noqa: E402
from auv_diagnostics.network import replay  # noqa: E402


def plan():
    cases = []
    for level in (0.2, 0.3, 0.45):
        cases.append({'id': f'normal_{level}', 'case': 'normal_steady',
                      'command': level, 'split': 'calibration'})
    cases.append({'id': 'normal_vertical', 'case': 'normal_steady',
                  'vertical-command': 0.2, 'split': 'calibration'})
    for mode in ('deceleration', 'reverse'):
        cases.append({'id': 'normal_'+mode, 'case': 'normal_'+mode, 'split': 'test'})
    for i, (kind, size, rate, onset) in enumerate((
            ('jump', 0.5, 0.6, 8), ('jump', 1.5, 0.6, 12), ('jump', 3, 0.6, 10),
            ('ramp', 3, 0.15, 8), ('ramp', 3, 0.35, 12), ('recovery', 3, 0.6, 10))):
        cases.append({'id': f'navigation_{i}', 'case': 'navigation_'+kind,
                      'navigation-size': size, 'navigation-rate': rate,
                      'fault-start': onset, 'split': 'test'})
    for motor in ('horizontal_right', 'vertical_front', 'vertical_rear'):
        for kind in ('stop', 'partial'):
            for repeat in range(2):
                cases.append({'id': f'{motor}_{kind}_{repeat}', 'case': 'propulsion_'+kind,
                              'thruster': motor, 'vertical-command': 0.2,
                              'fault-start': 8+repeat*4, 'remaining-thrust': 0.2+repeat*0.3,
                              'split': 'test'})
    for kind in ('stop', 'partial'):
        cases.append({'id': 'horizontal_left_'+kind, 'case': 'propulsion_'+kind,
                      'thruster': 'horizontal_left', 'split': 'test'})
    return cases


def network_replay(window, mode):
    value = copy.deepcopy(window)
    start, end = [window['window'][key] for key in ('start_s', 'end_s')]
    samples = window['samples']
    packets = [{'sequence': i, 'sent_s': row['stamp_s'], 'sample': row,
                'sensor_series': {source: [entry for entry in series
                    if (start if i == 0 else row['stamp_s']) <= entry['stamp_s']
                    < (samples[i+1]['stamp_s'] if i+1 < len(samples) else end)]
                    for source, series in window['sensor_series'].items()}}
               for i, row in enumerate(samples)]
    options = {'seed': 260021, 'delay_s': 0.05}
    if mode == 'delay':
        options['delay_s'] = 0.7
    elif mode == 'loss':
        options['loss'] = 0.25
    elif mode == 'link_outage':
        options['link_outage'] = (12, 16)
    elif mode == 'node_outage':
        options['node_outage'] = (12, 16)
    else:
        raise ValueError(mode)
    result = replay(packets, **options)
    value['samples'] = []
    value['sensor_series'] = {source: [] for source in window['sensor_series']}
    for delivered in result['deliveries']:
        row = copy.deepcopy(delivered['packet']['sample'])
        latency = delivered['received_s']-row['stamp_s']
        row['received_s'] = delivered['received_s']
        row['sources_age_s'] = {source: age+latency
                                for source, age in row['sources_age_s'].items()}
        value['samples'].append(row)
        for source, series in delivered['packet']['sensor_series'].items():
            value['sensor_series'][source].extend(series)
    value['communication'] = {key: result[key] for key in (
        'sent_count', 'received_unique_count', 'loss_pct', 'latency_mean_ms', 'latency_max_ms')}
    value['communication']['observed_events'] = result['observed_events']
    return value, result['evaluation_events']


def load(path):
    return json.loads(path.read_text())


def record(directory, config, windows, annotation, source_run, source_type):
    tracker, agent = NavigationTracker(), DiagnosticAgentIntegration()
    reports = []
    for index, value in enumerate(windows):
        summary = summarize(value, tracker)
        report, log = agent.diagnose(summary)
        write_json(directory/f'window_{index}.json', value)
        write_json(directory/f'summary_{index}.json', summary)
        write_json(directory/f'report_{index}.json', report)
        reports.append({'window_id': value['window_id'], 'report': report, 'log': log})
    annotation = copy.deepcopy(annotation)
    annotation['window_labels'] = window_labels(annotation, windows)
    write_json(directory/'evaluation.json', annotation)
    write_json(directory/'reports.json', reports)
    return {'id': config['id'], 'configuration': config, 'split': config['split'],
            'run_id': windows[0]['run_id'], 'source_run_id': source_run,
            'source_type': source_type, 'annotation': f"{config['id']}/evaluation.json",
            'windows': [f"{config['id']}/window_{i}.json" for i in range(len(windows))],
            'summaries': [f"{config['id']}/summary_{i}.json" for i in range(len(windows))]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    configs = plan()
    write_json(args.output/'frozen_plan.json', configs)
    manifest, captured = [], {}
    for config in configs:
        directory = args.output/config['id']
        directory.mkdir()
        capture = directory/'capture'
        command = [sys.executable, str(args.root/'scripts/capture_propulsion_experiment.py'),
                   '--output', str(capture)]
        for key, value in config.items():
            if key not in ('id', 'split'):
                command.extend(['--'+key, str(value)])
        with (directory/'capture.log').open('w') as log:
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=100)
        windows = [load(capture/f'telemetry_window_{i}.json') for i in range(4)]
        annotation = load(capture/'labels.json')
        captured[config['id']] = windows
        manifest.append(record(directory, config, windows, annotation,
                               windows[0]['run_id'], 'fresh_stonefish'))
        write_json(args.output/'progress.json', {'completed': len(manifest), 'cases': manifest})
        print(config['id'], 'captured', flush=True)
    for source, modes in (('normal_0.3', ('delay', 'loss', 'link_outage', 'node_outage')),
                          ('navigation_2', ('delay', 'loss'))):
        for mode in modes:
            case_id = source+'_'+mode
            directory = args.output/case_id
            directory.mkdir()
            windows, events = [], []
            for original in captured[source]:
                value, labels = network_replay(original, mode)
                value['run_id'] += '-'+mode
                windows.append(value)
                events.extend(labels)
            source_split = next(c['split'] for c in configs if c['id'] == source)
            config = {'id': case_id, 'case': mode, 'source': source, 'split': source_split}
            annotation = {
                'fault_type': ['communication']+(['navigation'] if source.startswith('nav') else []),
                'fault_start_s': 0 if mode in ('delay', 'loss') else 12,
                'navigation_fault_start_s': 10 if source.startswith('nav') else None,
                'component': 'delivery_channel', 'mode': mode, 'evaluation_events': events,
                'review_status': 'pending_second_reviewer', 'window_seconds': 5,
                'single_class_policy': 'communication takes priority; secondary fault scored separately'}
            manifest.append(record(directory, config, windows, annotation,
                                   captured[source][0]['run_id'], 'recorded_network_replay'))
            print(case_id, 'replayed', flush=True)
    write_json(args.output/'manifest.json', {
        'schema_version': '1.0', 'window_seconds': 5, 'cases': manifest,
        'acceptance_accuracy_measured': False, 'human_annotation_review': False,
        'plan_sha256': hashlib.sha256((args.output/'frozen_plan.json').read_bytes()).hexdigest(),
        'limitations': ['Fixed test controller, not ArduSub, in injected-fault captures.',
                        'Network replay is a software transport model, not an acoustic modem.',
                        'Replayed windows share their source run and must stay in the same split.',
                        'Test labels need a second reviewer before acceptance evaluation.']})
    write_json(args.output/'sha256.json', {str(p.relative_to(args.output)):
               hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(args.output.rglob('*.json'))})


if __name__ == '__main__':
    main()
