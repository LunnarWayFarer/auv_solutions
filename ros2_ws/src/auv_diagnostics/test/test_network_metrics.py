import unittest

from auv_diagnostics.network import replay_network
from auv_diagnostics.network_metrics import directed_windows


class NetworkMetricsTests(unittest.TestCase):
    def test_late_packet_belongs_to_send_window(self):
        packet = {'sender': 'a', 'receiver': 'b', 'sequence': 1, 'sent_s': 4.9}
        result = replay_network([packet], delay_s=.2)
        row = directed_windows([packet], result['deliveries'])[0]
        self.assertEqual(row['pdr'], 1)
        self.assertEqual(row['late_receive_count'], 1)
        self.assertAlmostEqual(row['latency_mean_ms'], 200)

    def test_no_sent_packets_is_not_zero_pdr(self):
        packets = [{'sender': 'a', 'receiver': 'b', 'sequence': 1, 'sent_s': 6}]
        rows = directed_windows(packets, [])
        self.assertIsNone(rows[0]['pdr'])
        self.assertEqual(rows[1]['pdr'], 0)

    def test_asymmetric_links_are_not_merged(self):
        packets = [{'sender': 'a', 'receiver': 'b', 'sequence': 1, 'sent_s': 0},
                   {'sender': 'b', 'receiver': 'a', 'sequence': 1, 'sent_s': 0}]
        result = replay_network(packets, [{'stamp_s': 0, 'kind': 'link',
            'sender': 'a', 'receiver': 'b', 'available': False}])
        rows = directed_windows(packets, result['deliveries'])
        self.assertEqual([r['pdr'] for r in rows], [0, 1])

    def test_discovery_uses_observed_first_packet(self):
        packet = {'sender': 'new', 'receiver': 'gateway', 'sequence': 1, 'sent_s': 5}
        result = replay_network([packet], discover_nodes=True, delay_s=.1)
        self.assertEqual(result['observed_events'], [{'stamp_s': 5.1, 'node': 'new',
            'event': 'node_discovered', 'reason': 'first_received_packet', 'receiver': 'gateway'}])

    def test_unknown_duplicate_and_backwards_deliveries_are_rejected(self):
        packet = {'sender': 'a', 'receiver': 'b', 'sequence': 1, 'sent_s': 1}
        result = replay_network([packet])
        delivered = result['deliveries'][0]
        for rows in ([delivered, delivered], [{**delivered, 'received_s': .5}],
                     [{**delivered, 'received_s': float('nan')}],
                     [{**delivered, 'sender': 'unknown'}]):
            with self.assertRaises(ValueError):
                directed_windows([packet], rows)


if __name__ == '__main__':
    unittest.main()
