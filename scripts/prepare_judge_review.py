"""Prepare blinded jobs, optionally run two or more explicitly selected local judges."""

import argparse
import hashlib
from pathlib import Path
import random
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from audit_independent_check import read_workbook  # noqa: E402
from auv_diagnostics.diagnostic import Ollama  # noqa: E402
from auv_diagnostics.judge import SCHEMA, messages, validate_scores  # noqa: E402
from auv_diagnostics.monitoring import write_json  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workbook', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--models', nargs='*', default=[])
    parser.add_argument('--generator-model', default='qwen2.5:7b')
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--url', default='http://127.0.0.1:11434')
    args = parser.parse_args()
    if args.run and (len(set(args.models)) < 2 or len(set(args.models)) != len(args.models)):
        parser.error('Running the review requires at least two distinct judge model IDs')
    if args.run and args.generator_model in args.models:
        parser.error('Use judge model IDs different from the generator model')
    args.output.mkdir(parents=True, exist_ok=False)
    sheets = read_workbook(args.workbook)
    jobs = [{'id': int(c['A']), 'facts': c['B'], 'texts': [c[k] for k in ('C', 'D', 'E')]}
            for row, c in sheets['Объяснения'].items() if row > 1]
    write_json(args.output/'jobs.json', {
        'workbook_sha256': hashlib.sha256(args.workbook.read_bytes()).hexdigest(),
        'jobs': jobs, 'human_scores_in_prompt': False, 'workbook_modified': False,
        'human_review_required': True, 'judge_models': args.models,
        'ratings_generated': args.run,
        'limitation': 'Distinct model IDs do not guarantee independent errors or expert validity.'})
    if not args.run:
        print(f'Prepared {len(jobs)} blinded sets; no ratings generated.')
        return
    results = []
    for model in args.models:
        runtime = Ollama(model, args.url, 120)
        for job in jobs:
            order = [0, 1, 2]
            random.Random(f'2600:{model}:{job["id"]}').shuffle(order)
            record = {'model': model, 'set_id': job['id'], 'display_order': order}
            try:
                answer = runtime.generate_structured(
                    messages(job['facts'], [job['texts'][i] for i in order]), SCHEMA)
                scores = validate_scores(answer)
                record.update(status='ok', raw_answer=answer, ratings=[
                    {**row, 'workbook_column': 'CDE'[order[row['text_id']]]} for row in scores])
            except (ValueError, KeyError, TypeError, OSError) as error:
                record.update(status='error', error=str(error))
            results.append(record)
            write_json(args.output/'model-ratings.json', results)


if __name__ == '__main__':
    main()
