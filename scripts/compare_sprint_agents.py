"""Paired engineering comparison; repeats are not independent test cases."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.diagnostic import DiagnosticAgent, KnowledgeBase, Ollama  # noqa: E402
from auv_diagnostics.integration_agent import (  # noqa: E402
    DiagnosticAgentIntegration, LLMIntegrationAdapter,
)
from auv_diagnostics.monitoring import write_json  # noqa: E402


def load(path):
    return json.loads(path.read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--knowledge', type=Path, required=True)
    parser.add_argument('--model', default='qwen2.5:1.5b')
    parser.add_argument('--url', default='http://127.0.0.1:11434')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    runtime = Ollama(args.model, args.url, 120)
    start = time.monotonic()
    warmup = runtime.generate([{'role': 'user', 'content': 'Return {"ok": true}'}])
    write_json(args.output/'runtime.json', {
        'model': args.model, 'warmup_reply': warmup,
        'warmup_ms': (time.monotonic()-start)*1000,
        'repeats': 3, 'temperature': 0, 'num_ctx': 8192,
        'colleague_full_agent': False, 'rag_backend': 'lexical',
        'acceptance_accuracy_measured': False,
        'knowledge_sha256': hashlib.sha256(args.knowledge.read_bytes()).hexdigest()})
    manifest = load(args.dataset/'manifest.json')
    by_id = {c['id']: c for c in manifest['cases']}
    # Freeze input paths/hashes before the first diagnostic response.
    choices = [('normal_deceleration', 3, 'none'), ('normal_reverse', 3, 'none'),
               ('navigation_0', 3, 'navigation_drift'),
               ('navigation_1', 3, 'navigation_drift'),
               ('navigation_2', 3, 'navigation_drift'),
               ('navigation_5', 3, 'navigation_drift'),
               ('horizontal_right_stop_0', 3, 'propulsion_failure'),
               ('vertical_front_partial_1', 3, 'propulsion_failure'),
               ('vertical_rear_stop_1', 3, 'propulsion_failure'),
               ('normal_0.3_delay', 3, 'communication_anomaly'),
               ('normal_0.3_loss', 3, 'communication_anomaly'),
               ('navigation_2_loss', 3, 'communication_anomaly')]
    selection = []
    for case_id, index, label in choices:
        case = by_id[case_id]
        path = args.dataset/case['summaries'][index]
        selection.append({'case_id': case_id, 'index': index, 'expected_class': label,
                          'input': str(path), 'source_run_id': case['source_run_id'],
                          'sha256': hashlib.sha256(path.read_bytes()).hexdigest()})
    write_json(args.output/'frozen_selection.json', selection)
    agents = {'llm_without_rag': LLMIntegrationAdapter(DiagnosticAgent(runtime)),
              'llm_with_rag': LLMIntegrationAdapter(
                  DiagnosticAgent(runtime, KnowledgeBase(args.knowledge)))}
    results = []
    for case in selection:
        summary = load(Path(case['input']))
        rule, log = DiagnosticAgentIntegration().diagnose(summary)
        row = {**case, 'rule': {'report': rule, 'log': log}, 'methods': {}}
        for repeat in range(3):
            # Alternate execution order to avoid assigning every first call to one method.
            names = list(agents) if repeat % 2 == 0 else list(reversed(agents))
            for name in names:
                runtime.last_stats = None
                report, raw = agents[name].diagnose(summary)
                row['methods'].setdefault(name, []).append({
                    'repeat': repeat+1, 'report': report, 'raw': raw,
                    'runtime_stats': runtime.last_stats,
                    'model_called': runtime.last_stats is not None,
                    'correct': report['status'] == 'ok'
                               and report['anomaly_type'] == case['expected_class']})
        results.append(row)
        write_json(args.output/'results.json', results)
        print(case['case_id'], {name: [r['report']['anomaly_type'] for r in repeats]
                               for name, repeats in row['methods'].items()}, flush=True)
    aggregate = {'cases': len(results), 'source_groups': len({r['source_run_id'] for r in results}),
                 'repeats_are_independent_cases': False, 'acceptance_accuracy_measured': False,
                 'semantic_explanation_review': 'pending_human_review', 'methods': {}}
    for name in ('rules', *agents):
        if name == 'rules':
            reports = [r['rule']['report'] for r in results]
            correct = sum(p['status'] == 'ok' and p['anomaly_type'] == r['expected_class']
                          for p, r in zip(reports, results))
            aggregate['methods'][name] = {'correct_cases': correct, 'case_count': len(results)}
        else:
            records = [entry for row in results for entry in row['methods'][name]]
            majority = 0
            for row in results:
                votes = Counter((r['report']['status'], r['report']['anomaly_type'])
                                for r in row['methods'][name])
                majority += votes.most_common(1)[0][0] == ('ok', row['expected_class'])
            aggregate['methods'][name] = {
                'correct_cases_by_majority': majority, 'case_count': len(results),
                'model_calls': sum(r['model_called'] for r in records),
                'statuses': dict(Counter(r['report']['status'] for r in records)),
                'latency_mean_ms': sum(r['raw']['latency_ms'] for r in records)/len(records)}
    write_json(args.output/'metrics.json', aggregate)


if __name__ == '__main__':
    main()
