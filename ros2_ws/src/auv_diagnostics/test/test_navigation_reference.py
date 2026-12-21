import copy
import unittest

from auv_diagnostics.monitoring import summarize
from auv_diagnostics.navigation import NavigationTracker
from test_monitoring_network import sample_window


def window(index, offset=0, run='navigation-test'):
    value = sample_window()
    value.update(run_id=run, window_id=f'w{index:04}')
    value['window'].update(start_s=index*5, end_s=(index+1)*5)
    for row in value['samples']:
        row['stamp_s'] += index*5
        row.update(orientation_xyzw=[0, 0, 0, 1], dvl_velocity_body_m_s=[1, 0, 0],
                   position_estimate_m=[row['stamp_s']+offset, 0, 0])
    return value


def residual(value, tracker):
    return summarize(value, tracker)['features']['navigation_dead_reckoning_residual_m']


class NavigationReferenceTests(unittest.TestCase):
    def test_persistent_jump_stays_visible_after_window_boundary(self):
        tracker = NavigationTracker()
        self.assertAlmostEqual(residual(window(0), tracker)['mean'], 0)
        self.assertAlmostEqual(residual(window(1, 3), tracker)['mean'], 3)
        self.assertAlmostEqual(residual(window(2, 3), tracker)['mean'], 3)

    def test_restored_navigation_returns_to_reference(self):
        tracker = NavigationTracker()
        residual(window(0), tracker)
        residual(window(1, 3), tracker)
        self.assertAlmostEqual(residual(window(2), tracker)['mean'], 0)

    def test_run_and_vehicle_references_are_independent(self):
        tracker = NavigationTracker()
        residual(window(0), tracker)
        self.assertAlmostEqual(residual(window(0, 8, run='other'), tracker)['mean'], 0)
        self.assertAlmostEqual(residual(window(1, 3), tracker)['mean'], 3)

    def test_gap_invalidates_reference_without_guessing_motion(self):
        tracker = NavigationTracker()
        residual(window(0), tracker)
        result = summarize(window(2, 3), tracker)
        self.assertFalse(result['features']['navigation_dead_reckoning_residual_m']['valid'])
        self.assertEqual(result['status'], 'insufficient_data')
        self.assertIn('navigation_reference', result['data_quality']['missing_sources'])
        self.assertAlmostEqual(residual(window(3, 3), tracker)['mean'], 0)

    def test_repeated_window_does_not_double_integrate(self):
        tracker = NavigationTracker()
        residual(window(0), tracker)
        self.assertFalse(residual(window(0), tracker)['valid'])

    def test_invalid_source_discards_partial_integration(self):
        tracker = NavigationTracker()
        residual(window(0), tracker)
        broken = copy.deepcopy(window(1, 3))
        broken['samples'][10]['dvl_valid'] = False
        self.assertFalse(residual(broken, tracker)['valid'])
        self.assertAlmostEqual(residual(window(2, 3), tracker)['mean'], 0)

    def test_memory_is_bounded(self):
        tracker = NavigationTracker(max_runs=2)
        for i in range(3):
            residual(window(0, run=str(i)), tracker)
        self.assertEqual(len(tracker.states), 2)


if __name__ == '__main__':
    unittest.main()
