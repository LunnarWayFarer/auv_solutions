"""Offline per-directed-link metrics, grouped by the send-time cohort."""

import math


def directed_windows(packets, deliveries, window_seconds=5):
    if not packets or type(window_seconds) not in (int, float) or not (
            math.isfinite(window_seconds) and window_seconds > 0):
        raise ValueError('Packets and positive finite window length required')
    for packet in packets:
        stamp = packet['sent_s']
        if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < 0:
            raise ValueError('Expected finite nonnegative send time')
    links = sorted({(p['sender'], p['receiver']) for p in packets})
    sent = {(p['sender'], p['receiver'], p['sequence']): p for p in packets}
    if len(sent) != len(packets):
        raise ValueError('Duplicate source packet identity')
    received = {}
    for delivery in deliveries:
        if type(delivery['received_s']) not in (int, float) or not math.isfinite(delivery['received_s']):
            raise ValueError('Expected finite receive time')
        key = delivery['sender'], delivery['receiver'], delivery['packet']['sequence']
        if key not in sent or key in received:
            raise ValueError('Unknown or duplicate received packet')
        if (delivery['packet']['sent_s'] != sent[key]['sent_s']
                or delivery['received_s'] < sent[key]['sent_s']):
            raise ValueError('Invalid source or receive time')
        received[key] = delivery
    rows = []
    count = math.floor(max(p['sent_s'] for p in packets)/window_seconds)+1
    for index in range(count):
        start, end = index*window_seconds, (index+1)*window_seconds
        for sender, receiver in links:
            cohort = {k: p for k, p in sent.items() if k[:2] == (sender, receiver)
                      and start <= p['sent_s'] < end}
            delivered = [received[k] for k in cohort if k in received]
            delays = [d['received_s']-d['packet']['sent_s'] for d in delivered]
            rows.append({'window_id': f'w{index:04}', 'start_s': start, 'end_s': end,
                         'sender': sender, 'receiver': receiver, 'sent_count': len(cohort),
                         'received_unique_count': len(delivered),
                         'pdr': len(delivered)/len(cohort) if cohort else None,
                         'loss_pct': 100*(1-len(delivered)/len(cohort)) if cohort else None,
                         'latency_mean_ms': 1000*sum(delays)/len(delays) if delays else None,
                         'late_receive_count': sum(d['received_s'] >= end for d in delivered),
                         'metric_scope': 'finalized_send_cohort_not_online_counter'})
    return rows
