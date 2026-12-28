"""Logical network checks; no acoustic propagation or multiple physical AUV claim."""

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/auv_diagnostics'))

from auv_diagnostics.monitoring import write_json  # noqa: E402
from auv_diagnostics.network import replay_network  # noqa: E402
from auv_diagnostics.network_metrics import directed_windows  # noqa: E402


def packets(moving_membership=False):
    result = []
    for step in range(40):
        stamp = step/2
        for node in ('auv_01', 'auv_02'):
            if moving_membership and node == 'auv_02' and not (5 <= stamp < 12 or stamp >= 16):
                continue
            for sender, receiver in ((node, 'gateway'), ('gateway', node)):
                result.append({'sender': sender, 'receiver': receiver,
                               'sequence': step, 'sent_s': stamp})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    checks = {}
    for name in ('healthy', 'membership', 'asymmetric_link', 'node_outage'):
        source = packets(name == 'membership')
        changes = []
        if name == 'asymmetric_link':
            changes = [{'stamp_s': t, 'kind': 'link', 'sender': 'auv_02', 'receiver': 'gateway',
                        'available': available} for t, available in ((8, False), (12, True))]
        if name == 'node_outage':
            changes = [{'stamp_s': t, 'kind': 'node', 'node': 'auv_02', 'available': available}
                       for t, available in ((8, False), (12, True))]
        result = replay_network(source, changes, delay_s=.1, discover_nodes=True)
        window_metrics = directed_windows(source, result['deliveries'])
        write_json(args.output/(name+'.json'), {
            **result, 'packet_inputs': source, 'window_metrics': window_metrics,
            'scope': 'logical_three_node_network_replay_not_acoustic_simulation'})
        if name == 'healthy':
            checks['healthy_pdr_one'] = all(link['pdr'] == 1 for link in result['links'])
        elif name == 'membership':
            events = [e for e in result['observed_events']
                      if e['node'] == 'auv_02' and e['receiver'] == 'gateway']
            checks['join_observed_after_first_packet'] = any(
                e['event'] == 'node_discovered' and e['stamp_s'] >= 5 for e in events)
            checks['silence_and_return_observed'] = {e['event'] for e in events} >= {
                'node_unreachable', 'node_reachable'}
            checks['no_premature_absence_alarm'] = all(e['stamp_s'] >= 5 for e in events)
        elif name == 'asymmetric_link':
            links = {(r['sender'], r['receiver']): r['pdr'] for r in result['links']}
            checks['asymmetric_loss_is_directional'] = (
                links['auv_02', 'gateway'] < 1 and links['gateway', 'auv_02'] == 1
                and links['auv_01', 'gateway'] == 1)
        else:
            affected = [r for r in result['links'] if 'auv_02' in (r['sender'], r['receiver'])]
            checks['node_outage_affects_both_directions'] = all(r['pdr'] < 1 for r in affected)
            checks['observation_does_not_claim_root_cause'] = all(
                e['reason'] == 'message_timeout' for e in result['observed_events']
                if e['event'] == 'node_unreachable')
    write_json(args.output/'verification.json', {'checks': checks,
        'acoustic_physics_tested': False, 'physical_multi_auv_tested': False,
        'existing_diagnostic_input_schema_changed': False})
    if not all(checks.values()):
        raise SystemExit(1)
    print(checks)


if __name__ == '__main__':
    main()
