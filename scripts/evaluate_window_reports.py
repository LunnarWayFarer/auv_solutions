"""Evaluate actual exported agent JSONL against event timing in the captured dataset."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.annotations import window_annotation  # noqa: E402
from auv_diagnostics.monitoring import write_json  # noqa: E402
from auv_diagnostics.report_evaluation import evaluate_reports, read_report_lines  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset-zip', type=Path, required=True)
    parser.add_argument('--reports', type=Path, required=True, help='Actual ten-field JSONL reports')
    parser.add_argument('--agent-id', required=True, help='Identity of the evaluated exported version')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Choose a new output file')
    expected = []
    with ZipFile(args.dataset_zip) as archive:
        manifest = json.loads(archive.read('manifest.json'))
        for case in manifest['cases']:
            annotation = json.loads(archive.read(case['annotation']))
            for source, summary_path in zip(case['windows'], case['summaries']):
                window = json.loads(archive.read(source))
                summary = json.loads(archive.read(summary_path))
                bounds = window['window']
                expected.append({**{k: summary[k] for k in ('run_id', 'vehicle_id', 'window_id')},
                    'summary': summary, 'case_id': case['id'], 'source_run_id': case['source_run_id'],
                    **window_annotation(annotation, bounds['start_s'], bounds['end_s']),
                    'end_s': bounds['end_s'], 'fault_start_s': annotation.get('fault_start_s')})
    reports = read_report_lines(args.reports.read_text().splitlines())
    result = evaluate_reports(expected, reports)
    result.update(agent_id=args.agent_id,
                  reports_sha256=hashlib.sha256(args.reports.read_bytes()).hexdigest(),
                  dataset_zip_sha256=hashlib.sha256(args.dataset_zip.read_bytes()).hexdigest())
    write_json(args.output, result)
    print(json.dumps({k: result[k] for k in ('windows', 'correct', 'accuracy', 'source_groups',
          'fault_cases_detected', 'fault_cases', 'fpr')}))


if __name__ == '__main__':
    main()
