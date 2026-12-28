"""Read-only technical audit of the team's blinded review workbook and captured ZIP."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.annotations import window_annotation  # noqa: E402
from auv_diagnostics.monitoring import write_json  # noqa: E402

NS = {'s': 'http://schemas.openxmlformats.org/spreadsheetml/2006/main'}


def read_workbook(path):
    """Extract values without recalculating, editing or saving the human form."""
    with ZipFile(path) as archive:
        strings = []
        if 'xl/sharedStrings.xml' in archive.namelist():
            strings = [''.join(n.itertext()) for n in
                       ET.fromstring(archive.read('xl/sharedStrings.xml')).findall('s:si', NS)]
        relationships = {r.attrib['Id']: r.attrib['Target'] for r in
                         ET.fromstring(archive.read('xl/_rels/workbook.xml.rels'))}
        sheets = {}
        for sheet in ET.fromstring(archive.read('xl/workbook.xml')).findall('s:sheets/s:sheet', NS):
            relation = sheet.attrib['{http://schemas.openxmlformats.org/officeDocument/2006/relationships}id']
            target = relationships[relation]
            target = target.lstrip('/') if target.startswith('/') else 'xl/'+target
            rows = {}
            for row in ET.fromstring(archive.read(target)).findall('s:sheetData/s:row', NS):
                cells = {}
                for cell in row:
                    coordinate = cell.attrib['r']
                    value, kind = cell.find('s:v', NS), cell.attrib.get('t')
                    if cell.find('s:f', NS) is not None:
                        parsed = '='+cell.find('s:f', NS).text
                    elif kind == 'inlineStr':
                        parsed = ''.join(t.text or '' for t in cell.findall('.//s:t', NS))
                    elif value is None:
                        continue
                    elif kind == 's':
                        parsed = strings[int(value.text)]
                    elif kind in ('str', 'e'):
                        parsed = value.text
                    else:
                        parsed = float(value.text)
                    cells[re.sub(r'\d+', '', coordinate)] = parsed
                if cells:
                    rows[int(row.attrib['r'])] = cells
            sheets[sheet.attrib['name']] = rows
        return sheets


def audit(workbook, dataset_zip, original):
    sheets = read_workbook(workbook)
    expected, hashes, mismatches = {}, Counter(), []
    annotation_changes, metadata = [], []
    with ZipFile(dataset_zip) as archive:
        manifest = json.loads(archive.read('manifest.json'))
        checksum_manifest = json.loads(archive.read('sha256.json'))
        for name in archive.namelist():
            if name.endswith('/'):
                continue
            digest = hashlib.sha256(archive.read(name)).hexdigest()
            if name in checksum_manifest and digest != checksum_manifest[name]:
                raise ValueError(f'Archive checksum mismatch: {name}')
            path = original/name
            if path.is_file():
                equal = digest == hashlib.sha256(path.read_bytes()).hexdigest()
                kind = 'raw_windows' if '/window_' in name else (
                    'summaries' if '/summary_' in name else 'annotations_or_manifest')
                hashes[kind+('_identical' if equal else '_different')] += 1
                if not equal and name.endswith('/evaluation.json'):
                    a, b = json.loads(path.read_text()), json.loads(archive.read(name))
                    annotation_changes.append({'file': name, 'changes': {
                        k: {'original': a.get(k), 'received': b.get(k)}
                        for k in a.keys() | b.keys() if a.get(k) != b.get(k)}})
        for case in manifest['cases']:
            annotation = json.loads(archive.read(case['annotation']))
            for path, summary_path in zip(case['windows'], case['summaries']):
                window = json.loads(archive.read(path))
                summary = json.loads(archive.read(summary_path))
                bounds = window['window']
                value = window_annotation(annotation, bounds['start_s'], bounds['end_s'])
                expected[case['id'], bounds['start_s']] = value
                metadata.append({'case_id': case['id'], 'source_run_id': case['source_run_id'],
                                 **{k: summary[k] for k in ('run_id', 'vehicle_id', 'window_id')},
                                 **value, 'start_s': bounds['start_s'], 'end_s': bounds['end_s'],
                                 'fault_start_s': annotation.get('fault_start_s')})
        translated = {'норма': 'normal', 'движители': 'propulsion',
                      'навигация': 'navigation', 'связь': 'communication'}
        seen = set()
        for row, cells in sheets['Разметка'].items():
            if row == 1:
                continue
            match = re.fullmatch(r'(\d+)\s*[–−-]\s*(\d+)', str(cells['E']))
            if not match:
                raise ValueError(f'Unsupported window interval at row {row}')
            key = cells['B'], int(match[1])
            if key in seen:
                raise ValueError('Duplicate workbook window')
            seen.add(key)
            if key not in expected or translated.get(cells['F']) != expected[key]['primary_class']:
                mismatches.append({'row': row, 'case_id': cells['B'], 'label': cells['F']})
        if seen != set(expected):
            raise ValueError('Workbook and dataset contain different windows')
    human_labels = sum(bool(c.get('K')) for r, c in sheets['Разметка'].items() if r > 1)
    human_scores = [c.get(k) for r, c in sheets['Объяснения'].items()
                    if r > 1 for k in ('F', 'G', 'H') if c.get(k) not in (None, '')]
    return {'scope': 'automatic_consistency_only_not_independent_human_review',
            'workbook_sha256': hashlib.sha256(workbook.read_bytes()).hexdigest(),
            'dataset_zip_sha256': hashlib.sha256(dataset_zip.read_bytes()).hexdigest(),
            'source_file_comparison': dict(hashes), 'annotation_changes': annotation_changes,
            'window_count': len(expected), 'source_groups': len({r['source_run_id'] for r in metadata}),
            'case_count': len({r['case_id'] for r in metadata}),
            'label_counts': dict(Counter(v['primary_class'] for v in expected.values())),
            'transition_windows': sum(v['transition_window'] for v in expected.values()),
            'workbook_label_mismatches': mismatches,
            'human_label_cells_filled': human_labels, 'human_score_cells_filled': len(human_scores),
            'explanation_sets': len(sheets['Объяснения'])-1,
            'explanation_texts': 3*(len(sheets['Объяснения'])-1),
            'human_inputs_modified': False, 'model_ratings_generated': False,
            'raw_agent_v31_predictions_available': False, 'windows': metadata}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workbook', type=Path, required=True)
    parser.add_argument('--dataset-zip', type=Path, required=True)
    parser.add_argument('--original', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Choose a new output file')
    result = audit(args.workbook, args.dataset_zip, args.original)
    write_json(args.output, result)
    print(json.dumps({k: result[k] for k in ('window_count', 'label_counts',
          'workbook_label_mismatches', 'human_label_cells_filled', 'human_score_cells_filled')}))


if __name__ == '__main__':
    main()
