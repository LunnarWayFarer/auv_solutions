"""Check captured rows and annotations, estimate normal-run error levels."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.diagnostic import validate_summary  # noqa: E402
from auv_diagnostics.annotations import window_annotation  # noqa: E402
from auv_diagnostics.integration_agent import validate_report  # noqa: E402
from auv_diagnostics.monitoring import summarize, write_json  # noqa: E402
from auv_diagnostics.navigation import NavigationTracker  # noqa: E402


def load(path):
    return json.loads(path.read_text())


def stats(values):
    rows = sorted(values)
    return {'count': len(rows), 'mean': statistics.mean(rows),
            'population_std': statistics.pstdev(rows),
            'abs_p99': sorted(abs(x) for x in rows)[math.ceil(.99*len(rows))-1],
            'min': rows[0], 'max': rows[-1]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--previous', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = load(args.dataset/'manifest.json')
    rows, noise, groups, checks = [], {}, {}, []
    source_splits = {c['run_id']: c['split'] for c in manifest['cases']
                     if c['source_type'] == 'fresh_stonefish'}
    for case in manifest['cases']:
        # Replay shares the split of the original capture, never a new independent run.
        split = source_splits[case['source_run_id']]
        if case['split'] != split:
            raise ValueError('Replay must retain the partition of its original source run')
        if case['source_run_id'] in groups and groups[case['source_run_id']] != split:
            raise ValueError('Source run occurs across evaluation partitions')
        groups[case['source_run_id']] = split
        tracker = NavigationTracker()
        label = load(args.dataset/case['annotation'])
        for index, (input_path, summary_path) in enumerate(zip(case['windows'], case['summaries'])):
            window, saved = load(args.dataset/input_path), load(args.dataset/summary_path)
            recomputed = summarize(window, tracker)
            # Floating acos/statistics may differ between supported Python runtimes.
            a = saved['features']['navigation_dead_reckoning_residual_m']
            b = recomputed['features']['navigation_dead_reckoning_residual_m']
            if a['valid'] != b['valid'] or (a['valid'] and not math.isclose(
                    a['mean'], b['mean'], abs_tol=1e-10)):
                raise ValueError('Saved navigation summary differs from chronological recomputation')
            validate_summary(saved)
            validate_report(load(args.dataset/case['id']/f'report_{index}.json'), saved)
            if saved['telemetry']['samples'] != window['samples'] or (
                    saved['telemetry']['sensor_series'] != window['sensor_series']):
                raise ValueError('Received telemetry was altered before agent input')
            rows.append({'case_id': case['id'], 'source_run_id': case['source_run_id'],
                         'split': split, 'window_id': window['window_id'],
                         'start_s': window['window']['start_s'], 'end_s': window['window']['end_s'],
                         'fault_start_s': label.get('fault_start_s'),
                         'expected_event': window_annotation(label,
                             window['window']['start_s'], window['window']['end_s'])['primary_class'],
                         'component': label.get('component'),
                         'review_status': 'pending_second_reviewer',
                         'diagnosis_review': '', 'recommendation_review': '', 'comment': ''})
        checks.append({'case_id': case['id'], 'windows': len(case['windows']),
                       'split': split, 'all_inputs_and_reports_valid': True})
        if case['split'] == 'calibration' and case['source_type'] == 'fresh_stonefish':
            directory = args.dataset/case['id']/'capture'
            samples = [s for index in (2, 3) for s in
                       load(directory/f'telemetry_window_{index}.json')['samples']]
            truth = {row['stamp_s']: row['position_m'] for row in
                     load(directory/'evaluation_ground_truth.json')}
            fields = {'depth_measurement_minus_truth_m': [s['depth_m']+truth[s['stamp_s']][2]
                                                         for s in samples],
                      'position_estimate_error_norm_m': [math.dist(
                          s['position_estimate_m'], truth[s['stamp_s']]) for s in samples]}
            for name in ('horizontal_left', 'horizontal_right', 'vertical_front', 'vertical_rear'):
                motor_rows = [next(t for t in s['thrusters'] if t['id'] == name) for s in samples]
                fields[name+'_rpm_minus_setpoint'] = [t['rpm']-t['command']*400*60/(2*math.pi)
                                                       for t in motor_rows]
            noise[case['id']] = {name: stats(values) for name, values in fields.items()}
            noise[case['id']]['navigation_residual_by_window_m'] = [
                load(args.dataset/path)['features']['navigation_dead_reckoning_residual_m']
                for path in case['summaries']]
    with (args.output/'annotation-review.csv').open('w', newline='', encoding='utf-8-sig') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    hashes = load(args.dataset/'sha256.json')
    mismatches = [name for name, digest in hashes.items()
                  if hashlib.sha256((args.dataset/name).read_bytes()).hexdigest() != digest]
    if mismatches:
        raise ValueError(f'Captured file hashes differ: {mismatches}')
    write_json(args.output/'normal-error-levels.json', {
        'interval_s': [10, 20], 'runs': noise,
        'scope': 'observed simulation sensor, time-alignment and settled model errors; not hardware noise',
        'truth_is_evaluation_only': True, 'transient_windows_excluded': True})
    write_json(args.output/'threshold-passport.json', {
        'status': 'provisional_engineering_thresholds_not_literature_approved',
        'unchanged_before_test_runs': True,
        'thresholds': {
            'propulsion_relative_rpm_error': {'value': 0.4, 'unit': 'fraction',
                'condition': 'abs(command.change)<0.05 and abs(expected_rpm)>300',
                'reference': '400 rad/s full-scale project motor model'},
            'navigation_residual_mean': {'value': 1.0, 'unit': 'm',
                'reference': 'DVL integration from first valid run position, five-second mean',
                'limitation': 'Small or short faults and initial offsets can be missed'},
            'communication_loss': {'value': 10, 'unit': 'percent',
                'reference': 'sent vs uniquely received delivery counters'},
            'communication_delay': {'value': 500, 'unit': 'ms',
                'reference': 'mean send/receive delay in one clock domain'}},
        'measurements': 'normal-error-levels.json',
        'literature_justification': 'pending_Murad',
        'conditions': ['No threshold retuning on the reported test cases.',
                       'Normal-run deviations support only these simulator conditions.',
                       'A sample standard deviation alone does not establish an operating threshold.']})
    write_json(args.output/'verification.json', {
        'cases': len(checks), 'fresh_runs': sum(c['source_type'] == 'fresh_stonefish'
                                              for c in manifest['cases']),
        'windows': len(rows), 'source_groups': len(groups), 'hashes_verified': len(hashes),
        'label_review_done_by_human': False, 'all_input_contracts_valid': True,
        'grouped_evaluation_splits': groups, 'results': checks})
    if args.previous:
        tracker, regression = NavigationTracker(), []
        for index in range(4):
            window = load(args.previous/f'telemetry_window_{index}.json')
            old = summarize(window)['features']['navigation_dead_reckoning_residual_m']
            new = summarize(window, tracker)['features']['navigation_dead_reckoning_residual_m']
            regression.append({'window_id': window['window_id'], 'window': window['window'],
                               'old': old, 'corrected': new})
        if regression[-1]['corrected']['mean'] < 2:
            raise ValueError('Persistent navigation jump was lost across window boundary')
        write_json(args.output/'navigation-jump-regression.json', {
            'fault_start_s': 12, 'correct_control_window': 'w0002',
            'original_captures_preserved': True, 'results': regression})
    print(json.dumps({'cases': len(checks), 'windows': len(rows), 'checks_passed': True}))


if __name__ == '__main__':
    main()
