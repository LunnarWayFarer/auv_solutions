"""Сравнение методов на отдельных файлах сводок. Разметка остаётся в манифесте."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.core import decode  # noqa: E402
from auv_diagnostics.diagnostic import (  # noqa: E402
    ChromaKnowledge, DiagnosticAgent, KnowledgeBase, Ollama, validate_summary,
)
from auv_diagnostics.evaluation import (  # noqa: E402
    NearestCentroid, metrics, threshold, validate_split,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--model')
    parser.add_argument('--url', default='http://localhost:11434')
    parser.add_argument('--knowledge', type=Path)
    parser.add_argument('--chroma', type=Path)
    parser.add_argument('--embedding-model')
    parser.add_argument('--timeout', type=float, default=30)
    args = parser.parse_args()
    cases = decode(args.manifest.read_text(encoding='utf-8'))
    validate_split(cases)
    for case in cases:
        path = args.manifest.parent/case['input']
        case['summary'] = validate_summary(decode(path.read_text(encoding='utf-8')))
        if case['summary']['run_id'] != case['source_run_id']:
            raise ValueError('source_run_id must match the monitoring summary')
        case['input_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
    training = [c for c in cases if c['split'] == 'train']
    testing = [c for c in cases if c['split'] == 'test']
    if not testing:
        raise ValueError('No independent test scenarios supplied')
    centroid = NearestCentroid().fit(training)
    methods = {'threshold': threshold, 'nearest_centroid': centroid.predict}
    if args.model:
        if not args.knowledge:
            parser.error('--model requires --knowledge for the paired RAG comparison')
        runtime = Ollama(args.model, args.url, args.timeout)
        kb = KnowledgeBase(args.knowledge)
        if args.chroma:
            if not args.embedding_model:
                parser.error('--chroma requires --embedding-model')
            kb = ChromaKnowledge(args.knowledge, args.chroma, runtime, args.embedding_model)
        methods['llm_without_rag'] = DiagnosticAgent(runtime).diagnose
        methods['llm_with_rag'] = DiagnosticAgent(runtime, kb).diagnose
    args.output.mkdir(parents=True, exist_ok=False)
    evaluation = {'dataset_sha256': hashlib.sha256(args.manifest.read_bytes()).hexdigest(),
                  'model': args.model, 'methods': {}, 'llm_tested': bool(args.model)}
    for name, method in methods.items():
        rows = []
        for case in testing:
            start = time.monotonic()
            result = method(case['summary'])
            if isinstance(result, str):
                result = {'status': 'ok', 'anomaly_type': result}
            rows.append({**result, 'case_id': case['id'],
                         'expected_class': case['expected_class'],
                         'input_sha256': case['input_sha256'],
                         'latency_ms': (time.monotonic()-start)*1000})
        (args.output/f'{name}.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2)+'\n')
        evaluation['methods'][name] = metrics(rows)
    (args.output/'metrics.json').write_text(json.dumps(evaluation, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(evaluation, ensure_ascii=False))


if __name__ == '__main__':
    main()
