"""Validate the development manifest, input rows, annotations and reproducible reports."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.diagnostic import validate_summary  # noqa: E402
from auv_diagnostics.evaluation import threshold  # noqa: E402
from auv_diagnostics.integration_agent import (  # noqa: E402
    CLASS_MAP, DiagnosticAgentIntegration, validate_report,
)
from auv_diagnostics.monitoring import summarize, validate_window, write_json  # noqa: E402


def load(path):
    return json.loads(path.read_text())


def equivalent(first, second, path=''):
    if isinstance(first, dict) and isinstance(second, dict):
        return first.keys() == second.keys() and all(
            equivalent(value, second[key], path+'.'+key) for key, value in first.items())
    if isinstance(first, list) and isinstance(second, list):
        return len(first) == len(second) and all(
            equivalent(a, b, path) for a, b in zip(first, second))
    if type(first) in (int, float) and type(second) in (int, float):
        # acos near 1 amplifies rounding when orientation is almost constant.
        tolerance = 1e-7 if path.endswith('.orientation_change_rad') else 1e-12
        return math.isclose(first, second, rel_tol=1e-12, abs_tol=tolerance)
    return type(first) is type(second) and first == second


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    manifest = load(args.dataset/'manifest.json')
    assert len(manifest['cases']) == 12
    assert len({case['id'] for case in manifest['cases']}) == 12
    for relative, digest in load(args.dataset/'sha256.json').items():
        path = (args.dataset/relative).resolve()
        assert path.is_relative_to(args.dataset.resolve()), 'Manifest path escapes dataset'
        assert hashlib.sha256(path.read_bytes()).hexdigest() == digest, relative
    agent, results, classes, splits = DiagnosticAgentIntegration(), [], Counter(), {}
    for case in manifest['cases']:
        assert case['split'] == 'development'
        group = case.get('source_run_id', case['run_id'])
        assert splits.setdefault(group, case['split']) == case['split']
        window = validate_window(load(args.dataset/case['input']))
        annotation = load(args.dataset/case['annotation'])
        stored = validate_summary(load(args.dataset/case['summary']))
        assert equivalent(stored, summarize(window)), 'Stored summary differs from recalculation'
        assert stored['telemetry']['samples'] == window['samples']
        assert stored['telemetry'].get('sensor_series') == window.get('sensor_series')
        assert window['window']['end_s']-window['window']['start_s'] == 10
        assert window['run_id'] == case['run_id']
        assert annotation['review_status'] == 'pending_second_reviewer'
        assert annotation['explanation'] and annotation['recommendation_criteria']
        report, _ = agent.diagnose(stored)
        validate_report(report, stored)
        assert report == load(args.dataset/Path(case['summary']).parent/'report.json')
        label = annotation['expected_class']
        assert label in CLASS_MAP.values()
        classes[label] += 1
        results.append({'case_id': case['id'], 'expected_class': label,
                        'integration_class': report['anomaly_type'],
                        'legacy_threshold_class': CLASS_MAP.get(threshold(stored)),
                        'status': report['status'],
                        'correct': report['status'] == 'ok' and report['anomaly_type'] == label,
                        'full_sample_count': len(window['samples']),
                        'sensor_series_counts': {name: len(rows)
                            for name, rows in window.get('sensor_series', {}).items()}})
    assert set(classes.values()) == {3}
    write_json(args.output, {
        'dataset_checks_passed': True, 'case_count': len(results), 'classes': dict(classes),
        'annotation_review_pending': True, 'acceptance_accuracy_measured': False,
        'integration_correct': sum(row['correct'] for row in results),
        'legacy_threshold_correct': sum(row['legacy_threshold_class'] == row['expected_class']
                                        for row in results), 'results': results})
    print(json.dumps({'dataset_checks_passed': True,
                      'correct': sum(row['correct'] for row in results)}))


if __name__ == '__main__':
    main()
