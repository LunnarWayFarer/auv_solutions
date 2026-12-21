"""Build twelve deterministic synthetic development cases and separate annotations."""

import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.integration_agent import DiagnosticAgentIntegration, validate_report  # noqa: E402
from auv_diagnostics.monitoring import THRUSTER_IDS, summarize, write_json  # noqa: E402
from auv_diagnostics.network import replay  # noqa: E402


CASES = (
    ('normal_steady', 'none', 'Постоянная команда, исправное движение.'),
    ('normal_deceleration', 'none', 'Штатное снижение команды и оборотов.'),
    ('normal_reverse', 'none', 'Штатная смена направления команды.'),
    ('propulsion_stop', 'propulsion_failure', 'Отключение левого канала при прежнем запросе.'),
    ('propulsion_partial', 'propulsion_failure', 'Снижение применённого задания левого канала.'),
    ('propulsion_progressive', 'propulsion_failure', 'Постепенное снижение отклика левого канала.'),
    ('navigation_ramp', 'navigation_drift', 'Нарастающее смещение оценки положения.'),
    ('navigation_jump', 'navigation_drift', 'Скачок оценки положения во время движения.'),
    ('navigation_recovery', 'navigation_drift', 'Смещение оценки с последующим восстановлением.'),
    ('communication_delay', 'communication_anomaly', 'Задержка доставки после десятой секунды.'),
    ('communication_loss', 'communication_anomaly', 'Потери доставки после десятой секунды.'),
    ('communication_outage', 'communication_anomaly', 'Разрыв связи и возобновление доставки.'),
)
RATES = {name: 10.0 for name in ('pressure', 'imu', 'dvl', 'navigation', 'thruster_state')}


def generate_samples(kind, seed):
    rng = random.Random(seed)
    rows, truth, commands = [], [], []
    position, rpm = [0.0, 0.0, -5.0], [0.3*400*60/(2*math.pi)]*2+[0.0, 0.0]
    for index in range(200):
        stamp = index/10
        command = 0.3
        if kind == 'normal_deceleration' and stamp >= 12:
            command = 0.15
        if kind == 'normal_reverse' and stamp >= 12:
            command = -0.3
        requested = [command, command, 0.0, 0.0]
        applied = list(requested)
        if stamp >= 10:
            if kind == 'propulsion_stop':
                applied[0] = 0.0
            if kind == 'propulsion_partial':
                applied[0] *= 0.2
            if kind == 'propulsion_progressive':
                applied[0] *= max(0, 1-(stamp-10)/5)
        rpm = [old+(target*400*60/(2*math.pi)-old)*(1-math.exp(-0.1/0.5))
               for old, target in zip(rpm, applied)]
        velocity = [(rpm[0]+rpm[1])/2/4000, 0.0, 0.0]
        position = [p+v*0.1 for p, v in zip(position, velocity)]
        drift = 0.0
        if kind == 'navigation_ramp':
            drift = max(0, stamp-10)*0.6
        if kind == 'navigation_jump' and stamp >= 12:
            drift = 3.0
        if kind == 'navigation_recovery' and 12 <= stamp < 18:
            drift = 3.0
        estimate = [p+rng.gauss(0, 0.01) for p in position]
        estimate[1] += drift
        depth = 5+rng.gauss(0, 0.005)
        thrusters = [{'id': name, 'command': requested[i],
                      'applied_command': applied[i], 'setpoint_rad_s': applied[i]*400,
                      'rpm': rpm[i], 'thrust_n': 10*math.copysign(applied[i]**2, applied[i]),
                      'torque_nm': 0.01*applied[i]}
                     for i, name in enumerate(THRUSTER_IDS)]
        rows.append({'stamp_s': stamp, 'sequence': index,
                     'sources_age_s': {name: 0.01 for name in RATES},
                     'pressure_pa': depth*1031*9.81, 'depth_m': depth,
                     'orientation_xyzw': [0.0, 0.0, 0.0, 1.0],
                     'angular_velocity_rad_s': [0.0, 0.0, 0.0],
                     'linear_acceleration_m_s2': [0.0, 0.0, -9.81],
                     'dvl_velocity_body_m_s': [v+rng.gauss(0, 0.005) for v in velocity],
                     'dvl_altitude_m': 20-depth, 'dvl_valid': True,
                     'position_estimate_m': estimate, 'thrusters': thrusters,
                     'expected_motion': None})
        truth.append({'stamp_s': stamp, 'position_m': position[:]})
        commands.append({'stamp_s': stamp, 'requested': requested, 'applied': applied})
    return rows, truth, commands


def deliver(rows, kind, seed):
    packets = [{'sequence': row['sequence'], 'sent_s': row['stamp_s'], 'sample': row}
               for row in rows]
    options = {'seed': seed, 'delay_s': 0.05}
    if kind == 'communication_delay':
        options['delay_s'] = 0.7
    if kind == 'communication_loss':
        options['loss'] = 0.25
    if kind == 'communication_outage':
        options['link_outage'] = (12, 16)
    # Keep an intact initial window, then apply delivery impairments to window two.
    first = replay(packets[:100], seed=seed, delay_s=0.05)
    second = replay(packets[100:], **options)
    return first['deliveries']+second['deliveries'], second['evaluation_events']


def telemetry_window(deliveries, run_id, index):
    start, end = index*10.0, (index+1)*10.0
    entries = [d for d in deliveries if start <= d['packet']['sent_s'] < end]
    samples = []
    for delivery in entries:
        sample = copy.deepcopy(delivery['packet']['sample'])
        latency = delivery['received_s']-delivery['packet']['sent_s']
        sample['received_s'] = delivery['received_s']
        sample['sources_age_s'] = {key: age+latency
                                   for key, age in sample['sources_age_s'].items()}
        samples.append(sample)
    samples.sort(key=lambda s: s['stamp_s'])
    latencies = [d['received_s']-d['packet']['sent_s'] for d in entries]
    communication = {'sent_count': 100, 'received_unique_count': len(entries),
                     'loss_pct': 100-len(entries),
                     'latency_mean_ms': 1000*sum(latencies)/len(latencies) if latencies else None,
                     'latency_max_ms': 1000*max(latencies) if latencies else None,
                     'counter_source': 'sender_sequence_and_receiver_timestamps'}
    return {'schema_version': '1.0', 'run_id': run_id, 'vehicle_id': 'auv_01',
            'window_id': f'w{index:04}', 'frame_id': 'map_enu', 'body_frame_id': 'body_frd',
            'window': {'start_s': start, 'end_s': end, 'clock_domain': 'simulation'},
            'sample_rate_hz': 10.0, 'source_rates_hz': RATES,
            'complete': True, 'samples': samples, 'communication': communication}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    agent, cases, outcomes = DiagnosticAgentIntegration(), [], []
    for index, (case_id, label, explanation) in enumerate(CASES):
        seed = 260000+index
        run_id = 'run-'+hashlib.sha256(str(seed).encode()).hexdigest()[:12]
        directory = args.output/case_id
        directory.mkdir()
        rows, truth, commands = generate_samples(case_id, seed)
        deliveries, evaluation_events = deliver(rows, case_id, seed)
        write_json(directory/'source_samples.json', rows)
        write_json(directory/'evaluation.json', {
            'schema_version': '1.0', 'expected_class': label,
            'fault_start_s': None if label == 'none' else 10.0,
            'effect_start_s': 12.0 if case_id in (
                'navigation_jump', 'navigation_recovery', 'communication_outage') else
                (None if label == 'none' else 10.0),
            'explanation': explanation,
            'recommendation_criteria': {
                'none': 'Учесть штатную команду и отсутствие устойчивого отклонения.',
                'propulsion_failure': 'Сопоставить команду и отклик левого привода.',
                'navigation_drift': 'Проверить время и навигацию по доступному отсчёту DVL.',
                'communication_anomaly': 'Проверить доставку и восстановление связи.',
            }[label],
            'review_status': 'pending_second_reviewer', 'ground_truth': truth,
            'commands': commands, 'evaluation_events': evaluation_events})
        for window_index in range(2):
            window = telemetry_window(deliveries, run_id, window_index)
            summary = summarize(window)
            write_json(directory/f'window_{window_index}.json', window)
            write_json(directory/f'summary_{window_index}.json', summary)
            assert summary['telemetry']['samples'] == window['samples']
        result, log = agent.diagnose(summary)
        validate_report(result, summary)
        write_json(directory/'report.json', result)
        outcomes.append({'case_id': case_id, 'expected_class': label,
                         'report': result, 'correct': result['status'] == 'ok'
                         and result['anomaly_type'] == label, 'log': log})
        cases.append({'id': case_id, 'run_id': run_id, 'seed': seed, 'split': 'development',
                      'source_type': 'synthetic', 'description': explanation,
                      'input': f'{case_id}/window_1.json',
                      'summary': f'{case_id}/summary_1.json',
                      'annotation': f'{case_id}/evaluation.json'})
    write_json(args.output/'manifest.json', {
        'schema_version': '1.0', 'purpose': 'development_and_interface_checks',
        'source_type': 'synthetic_analytic_fixture', 'window_seconds': 10,
        'llm_tested': False, 'acceptance_accuracy_measured': False,
        'limitations': ['Sensor rows are generated at a common 10 Hz rate.',
                        'Rotor lag is analytic; vehicle motion is simplified.',
                        'Thrust and torque are fixture values, not Stonefish results.',
                        'Second-person annotation review is pending.'],
        'cases': cases})
    write_json(args.output/'verification.json', {
        'case_count': len(cases), 'correct': sum(r['correct'] for r in outcomes),
        'llm_tested': False, 'acceptance_accuracy_measured': False, 'results': outcomes})
    files = sorted(args.output.rglob('*.json'))
    write_json(args.output/'sha256.json', {
        str(file.relative_to(args.output)): hashlib.sha256(file.read_bytes()).hexdigest()
        for file in files})
    print(json.dumps({'cases': len(cases), 'correct': sum(r['correct'] for r in outcomes)}))


if __name__ == '__main__':
    main()
