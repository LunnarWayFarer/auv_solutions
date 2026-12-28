"""Evaluation-only event labels from injection timing, never diagnostic thresholds."""

import math


CLASSES = ('normal', 'propulsion', 'navigation', 'communication')


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def window_annotation(annotation, start_s, end_s):
    """Half-open intervals: any positive fault overlap makes the window faulty.

    A communication fault is primary when physical telemetry is also affected.
    Secondary labels remain explicit; they are not silently discarded.
    """
    if not finite(start_s) or not finite(end_s) or start_s >= end_s:
        raise ValueError('Expected finite increasing window bounds')
    kinds = annotation['fault_type']
    kinds = [kinds] if isinstance(kinds, str) else kinds
    if not isinstance(kinds, list) or not kinds or any(k not in CLASSES for k in kinds):
        raise ValueError('Unknown annotation fault type')
    active, fractions, boundaries = [], {}, []
    for kind in kinds:
        if kind == 'normal':
            continue
        onset = annotation.get('navigation_fault_start_s') if (
            kind == 'navigation' and len(kinds) > 1) else annotation.get('fault_start_s')
        if not finite(onset) or onset < 0:
            raise ValueError('Missing finite nonnegative fault onset')
        finish = annotation.get('fault_end_s')
        if annotation.get('case') == 'navigation_recovery' and finish is None:
            finish = onset+6
        if kind == 'communication' and annotation.get('mode') in ('link_outage', 'node_outage'):
            restored = [e['stamp_s'] for e in annotation.get('evaluation_events', [])
                        if e.get('event') in ('link_connected', 'node_started')
                        and finite(e.get('stamp_s')) and e['stamp_s'] > onset]
            if finish is None and restored:
                finish = min(restored)
            if finish is None:
                raise ValueError('Outage annotation needs its restoration time')
        if finish is not None and (not finite(finish) or finish <= onset):
            raise ValueError('Invalid fault end')
        boundaries.extend([onset]+([finish] if finish is not None else []))
        overlap = max(0, min(end_s, finish if finish is not None else end_s)-max(start_s, onset))
        if overlap > 0:
            active.append(kind)
            fractions[kind] = overlap/(end_s-start_s)
    active = sorted(set(active), key=lambda k: ('communication', 'propulsion', 'navigation').index(k))
    return {'primary_class': active[0] if active else 'normal',
            'secondary_classes': active[1:], 'fault_fraction': fractions,
            'transition_window': any(start_s < t < end_s for t in boundaries)}


def window_labels(annotation, windows):
    return {window['window_id']: window_annotation(annotation, **{
        key: window['window'][key] for key in ('start_s', 'end_s')})['primary_class']
            for window in windows}
