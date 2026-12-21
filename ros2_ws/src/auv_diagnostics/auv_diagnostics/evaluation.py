"""Общие признаки, сравнительные методы и метрики по независимым сценариям."""

import math
import statistics

CLASSES = ('normal', 'propulsion', 'navigation', 'communication')


def vector(summary):
    features = summary['features']
    residuals = []
    for thruster in features.get('thrusters', {}).values():
        command, actual, expected = (thruster.get(key, {})
                                     for key in ('command', 'rpm', 'command_steady_rpm'))
        if (all(s.get('valid') for s in (command, actual, expected))
                and abs(command['change']) < 0.05 and abs(expected['mean']) > 300):
            residuals.append(abs(actual['mean']-expected['mean'])/abs(expected['mean']))
    navigation = features.get('position_prediction_residual_m', {})
    if not navigation.get('valid'):
        navigation = features.get('navigation_dead_reckoning_residual_m', {})
    communication = features.get('communication', {})
    return [max(residuals, default=0),
            navigation['mean'] if navigation.get('valid') else 0,
            (communication.get('loss_pct') or 0)/100,
            (communication.get('latency_mean_ms') or 0)/1000]


def threshold(summary):
    if summary['status'] != 'ok':
        return 'unknown'
    propulsion, navigation, loss, delay = vector(summary)
    if propulsion > 0.4:
        return 'propulsion'
    if navigation > 1:
        return 'navigation'
    if loss > 0.1 or delay > 0.5:
        return 'communication'
    return 'normal'


class NearestCentroid:
    """Простой обучаемый метод с масштабированием только по обучающей выборке."""

    def fit(self, cases):
        if set(c['expected_class'] for c in cases) != set(CLASSES):
            raise ValueError('Training data must include all four classes')
        rows = [vector(c['summary']) for c in cases]
        self.mean = [statistics.mean(col) for col in zip(*rows)]
        self.scale = [statistics.pstdev(col) or 1 for col in zip(*rows)]
        self.centroids = {}
        for label in CLASSES:
            group = [self.transform(vector(c['summary'])) for c in cases
                     if c['expected_class'] == label]
            self.centroids[label] = [statistics.mean(col) for col in zip(*group)]
        return self

    def transform(self, row):
        return [(x-m)/s for x, m, s in zip(row, self.mean, self.scale)]

    def predict(self, summary):
        if summary['status'] != 'ok':
            return 'unknown'
        row = self.transform(vector(summary))
        return min(CLASSES, key=lambda label: math.dist(row, self.centroids[label]))


def validate_split(cases):
    seen, groups = set(), {}
    for case in cases:
        if case['id'] in seen:
            raise ValueError('Duplicate scenario ID')
        seen.add(case['id'])
        split = case['split']
        if split not in ('train', 'validation', 'test'):
            raise ValueError('Unknown dataset split')
        if case['expected_class'] not in CLASSES:
            raise ValueError('Unknown ground-truth class')
        group = case['source_run_id']
        if group in groups and groups[group] != split:
            raise ValueError('Windows from the same run occur in different splits')
        groups[group] = split


def metrics(rows):
    if not rows or len({r['case_id'] for r in rows}) != len(rows):
        raise ValueError('Expected nonempty results with unique scenario IDs')
    matrix = {label: {pred: 0 for pred in (*CLASSES, 'unknown')} for label in CLASSES}
    errors, latencies = 0, []
    for row in rows:
        truth = row['expected_class']
        if truth not in CLASSES:
            raise ValueError('Unknown class in evaluation labels')
        pred = row['anomaly_type'] if row['status'] == 'ok' else 'unknown'
        if pred not in (*CLASSES, 'unknown'):
            pred = 'unknown'
        matrix[truth][pred] += 1
        errors += row['status'] != 'ok'
        latency = row.get('latency_ms')
        if type(latency) in (int, float) and math.isfinite(latency) and latency >= 0:
            latencies.append(latency)
    per_class = {}
    for label in CLASSES:
        tp = matrix[label][label]
        support = sum(matrix[label].values())
        predicted = sum(matrix[t][label] for t in CLASSES)
        precision = tp/predicted if predicted else 0
        recall = tp/support if support else 0
        per_class[label] = {'support': support, 'precision': precision, 'recall': recall,
                            'f1': 2*precision*recall/(precision+recall)
                            if precision+recall else 0}
    normal = sum(matrix['normal'].values())
    false_alarms = sum(matrix['normal'][c] for c in CLASSES if c != 'normal')
    sorted_latencies = sorted(latencies)
    return {'count': len(rows), 'accuracy': sum(matrix[c][c] for c in CLASSES)/len(rows),
            'macro_f1': statistics.mean(v['f1'] for v in per_class.values()),
            'fpr': false_alarms/normal if normal else None,
            'normal_unknown_rate': matrix['normal']['unknown']/normal if normal else None,
            'response_error_rate': errors/len(rows), 'confusion_matrix': matrix,
            'per_class': per_class,
            'latency_mean_ms': statistics.mean(latencies) if latencies else None,
            'latency_p95_ms': sorted_latencies[math.ceil(0.95*len(latencies))-1]
            if latencies else None}
