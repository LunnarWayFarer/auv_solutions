"""Evaluate unchanged ten-field reports without converting windows into independent runs."""

from collections import Counter, defaultdict
import json
import math
import random

from .integration_agent import CLASS_MAP, validate_report


def identity(value):
    return tuple(value[k] for k in ('run_id', 'vehicle_id', 'window_id'))


def read_report_lines(lines):
    result = []
    for line in lines:
        if not line.strip():
            continue
        try:
            result.append(json.loads(line))
        except json.JSONDecodeError:
            # Identity cannot be recovered; the corresponding expected window
            # remains missing instead of disappearing from the denominator.
            result.append(None)
    return result


def wilson(successes, total):
    if not total:
        return None
    z = 1.959963984540054
    p = successes/total
    denominator = 1+z*z/total
    centre = (p+z*z/(2*total))/denominator
    margin = z*math.sqrt(p*(1-p)/total+z*z/(4*total*total))/denominator
    return [max(0, centre-margin), min(1, centre+margin)]


def evaluate_reports(expected, reports, bootstrap_repeats=2000):
    expected_by_key = {identity(row): row for row in expected}
    if not expected or len(expected_by_key) != len(expected):
        raise ValueError('Expected nonempty unique evaluation windows')
    actual, malformed = defaultdict(list), 0
    for report in reports:
        try:
            actual[identity(report)].append(report)
        except (KeyError, TypeError):
            malformed += 1
    labels = (*CLASS_MAP.values(), 'unknown')
    matrix = {truth: {prediction: 0 for prediction in labels} for truth in CLASS_MAP.values()}
    rows, source_groups, cases = [], defaultdict(list), defaultdict(list)
    for key, item in expected_by_key.items():
        candidates = actual.get(key, [])
        prediction, error = 'unknown', None
        if len(candidates) != 1:
            error = 'missing_report' if not candidates else 'duplicate_report'
        else:
            try:
                validate_report(candidates[0], item['summary'])
                if candidates[0]['status'] == 'ok':
                    prediction = candidates[0]['anomaly_type']
                else:
                    error = candidates[0]['status']
            except (ValueError, KeyError, TypeError):
                error = 'invalid_report'
        truth = CLASS_MAP[item['primary_class']]
        correct = prediction == truth
        matrix[truth][prediction] += 1
        row = {'case_id': item['case_id'], 'source_run_id': item['source_run_id'],
               'window_id': key[2], 'expected_class': truth, 'prediction': prediction,
               'correct': correct, 'error': error, 'transition': item['transition_window'],
               'secondary_classes': item['secondary_classes'], 'window_end_s': item['end_s'],
               'fault_start_s': item['fault_start_s']}
        rows.append(row)
        source_groups[item['source_run_id']].append(correct)
        cases[item['case_id']].append(row)
    correct = sum(row['correct'] for row in rows)
    normal = [r for r in rows if r['expected_class'] == 'none']
    faulty = [r for r in rows if r['expected_class'] != 'none']
    transition = [r for r in rows if r['transition']]
    settled = [r for r in rows if not r['transition']]
    fault_cases, found, delays = 0, 0, []
    for case_id, group in cases.items():
        events = [r for r in group if r['expected_class'] != 'none']
        if not events:
            continue
        fault_cases += 1
        detected = [r for r in events if r['correct']]
        found += bool(detected)
        if detected:
            first = min(detected, key=lambda r: r['window_end_s'])
            delays.append({'case_id': case_id,
                           'window_end_minus_onset_s': first['window_end_s']-first['fault_start_s']})
    rng, clusters, bootstrap = random.Random(260028), list(source_groups.values()), []
    for _ in range(bootstrap_repeats):
        chosen = [rng.choice(clusters) for _ in clusters]
        bootstrap.append(sum(sum(g) for g in chosen)/sum(len(g) for g in chosen))
    bootstrap.sort()
    interval = [bootstrap[int(.025*(len(bootstrap)-1))],
                bootstrap[int(.975*(len(bootstrap)-1))]] if bootstrap else None
    def count_group(group):
        return {'correct': sum(r['correct'] for r in group), 'total': len(group)}

    return {'windows': len(rows), 'correct': correct, 'accuracy': correct/len(rows),
            'wilson_window_interval': wilson(correct, len(rows)),
            'source_group_bootstrap_interval': interval,
            'source_groups': len(source_groups), 'case_count': len(cases),
            'cases_all_windows_correct': sum(all(r['correct'] for r in g) for g in cases.values()),
            'fault_cases': fault_cases, 'fault_cases_detected': found,
            'normal_windows': len(normal), 'fault_windows': len(faulty),
            'false_alarms': sum(r['prediction'] not in ('none', 'unknown') for r in normal),
            'fpr': sum(r['prediction'] not in ('none', 'unknown') for r in normal)/len(normal)
            if normal else None,
            'missed_fault_windows': sum(r['prediction'] == 'none' for r in faulty),
            'response_errors': dict(Counter(r['error'] for r in rows if r['error'])),
            'unexpected_report_identities': len(set(actual)-set(expected_by_key)),
            'unidentifiable_reports': malformed, 'transition_windows': count_group(transition),
            'other_windows': count_group(settled), 'confusion_matrix': matrix,
            'detection_delays': delays, 'results': rows,
            'limitations': ['Window-end delay excludes inference and transport latency.',
                            'Timing acceptance tolerance must be agreed before final testing.',
                            'Bootstrap groups source captures and all their network replays.',
                            'Secondary faults require a separate evaluation, not this single class.',
                            'A software score is not independent human annotation review.']}
