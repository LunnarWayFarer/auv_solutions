"""Запись оценки отчёта оператором без изменения исходного диагноза."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path


def feedback(report, verdict, comment):
    if verdict not in ('accepted', 'rejected', 'needs_review') or not comment.strip():
        raise ValueError('Expected a verdict and a nonempty comment')
    if report.get('schema_version') != '1.0' or not isinstance(report.get('status'), str):
        raise ValueError('Unsupported diagnostic report')
    result = {key: report[key] for key in ('run_id', 'vehicle_id', 'window_id')}
    result.update(verdict=verdict, comment=comment, recorded_at=datetime.now(timezone.utc).isoformat())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--verdict', choices=['accepted', 'rejected', 'needs_review'], required=True)
    parser.add_argument('--comment', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = feedback(json.loads(args.report.read_text(encoding='utf-8')), args.verdict, args.comment)
    with args.output.open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(result, ensure_ascii=False, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
