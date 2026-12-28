import unittest

from auv_diagnostics.annotations import window_annotation, window_labels


class AnnotationTests(unittest.TestCase):
    def test_outage_starts_in_third_window_and_overlaps_fourth(self):
        label = {'fault_type': ['communication'], 'fault_start_s': 12,
                 'mode': 'link_outage', 'evaluation_events': [
                     {'stamp_s': 16, 'event': 'link_connected'}]}
        windows = [{'window_id': f'w{i:04}', 'window': {'start_s': i*5, 'end_s': (i+1)*5}}
                   for i in range(4)]
        self.assertEqual(list(window_labels(label, windows).values()),
                         ['normal', 'normal', 'communication', 'communication'])
        self.assertEqual(window_annotation(label, 10, 15)['fault_fraction'], {'communication': .6})

    def test_half_open_boundaries(self):
        label = {'fault_type': 'navigation', 'fault_start_s': 10, 'fault_end_s': 15}
        self.assertEqual(window_annotation(label, 5, 10)['primary_class'], 'normal')
        self.assertEqual(window_annotation(label, 10, 15)['primary_class'], 'navigation')
        self.assertFalse(window_annotation(label, 10, 15)['transition_window'])
        self.assertEqual(window_annotation(label, 15, 20)['primary_class'], 'normal')

    def test_recovery_is_a_transition_even_if_window_mean_is_low(self):
        label = {'fault_type': 'navigation', 'fault_start_s': 10, 'case': 'navigation_recovery'}
        result = window_annotation(label, 15, 20)
        self.assertEqual(result['primary_class'], 'navigation')
        self.assertTrue(result['transition_window'])
        self.assertEqual(result['fault_fraction'], {'navigation': .2})

    def test_two_faults_keep_secondary_label(self):
        label = {'fault_type': ['communication', 'navigation'], 'fault_start_s': 0,
                 'navigation_fault_start_s': 10, 'mode': 'loss'}
        result = window_annotation(label, 10, 15)
        self.assertEqual(result['primary_class'], 'communication')
        self.assertEqual(result['secondary_classes'], ['navigation'])
        self.assertEqual(window_annotation(label, 5, 10)['secondary_classes'], [])

    def test_normal_is_not_an_anomaly(self):
        self.assertEqual(window_annotation({'fault_type': 'normal'}, 0, 5), {
            'primary_class': 'normal', 'secondary_classes': [],
            'fault_fraction': {}, 'transition_window': False})

    def test_invalid_or_incomplete_timing_is_rejected(self):
        for label in ({'fault_type': 'navigation'},
                      {'fault_type': 'anything', 'fault_start_s': 0},
                      {'fault_type': 'communication', 'fault_start_s': 12, 'mode': 'node_outage'}):
            with self.assertRaises(ValueError):
                window_annotation(label, 0, 5)


if __name__ == '__main__':
    unittest.main()
