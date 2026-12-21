import copy
import json
import math
from pathlib import Path
import tempfile
import unittest

from auv_diagnostics.diagnostic import DiagnosticAgent, KnowledgeBase, validate_summary
from auv_diagnostics.evaluation import NearestCentroid, metrics, threshold, validate_split
from auv_diagnostics.network import replay_network
from auv_diagnostics.navigation import dvl_residuals, rotate
from auv_diagnostics.operator_feedback import feedback


def summary():
    return {'schema_version': '1.0', 'run_id': 'run', 'vehicle_id': 'auv_01',
            'window_id': 'w0', 'frame_id': 'map_enu', 'body_frame_id': 'body_frd',
            'window': {'start_s': 0, 'end_s': 5, 'clock_domain': 'simulation'},
            'status': 'ok', 'data_quality': {'window_complete': True, 'sample_count': 50,
                                           'missing_sources': [], 'stale_sources': []},
            'features': {'depth_m': {'mean': 5.0}}, 'summary': 'test'}


def answer():
    return {'anomaly_type': 'normal', 'confidence': None,
            'evidence': [{'field': 'features.depth_m.mean', 'value': 5.0}],
            'recommendations': ['Check the next window.'], 'rag_references': []}


class FakeRuntime:
    """Подмена только HTTP-границы в тестах, не результат эксперимента с LLM."""

    model = 'http-test-double'

    def __init__(self, response=None, error=None):
        self.response, self.error, self.calls = response or answer(), error, 0

    def generate(self, messages):
        self.calls += 1
        self.messages = messages
        if self.error:
            raise self.error
        return self.response


class DiagnosticTests(unittest.TestCase):
    def test_valid_answer_keeps_identity(self):
        report = DiagnosticAgent(FakeRuntime()).diagnose(summary())
        self.assertEqual(report['status'], 'ok')
        self.assertEqual(report['window_id'], 'w0')
        self.assertTrue(report['requires_operator_review'])

    def test_missing_and_stale_data_skip_model(self):
        for field in ('missing_sources', 'stale_sources'):
            value, runtime = summary(), FakeRuntime()
            value['data_quality'][field] = ['imu']
            report = DiagnosticAgent(runtime).diagnose(value)
            self.assertEqual(report['status'], 'insufficient_data')
            self.assertEqual(runtime.calls, 0)

    def test_ground_truth_rejected_at_any_depth(self):
        value = summary()
        value['features']['nested'] = [{'expected_class': 'normal'}]
        with self.assertRaises(ValueError):
            validate_summary(value)

    def test_nan_and_bad_window_rejected(self):
        for malformed in ([], None, 'text', {'schema_version': '1.0'}):
            with self.assertRaises(ValueError):
                validate_summary(malformed)
        value = summary()
        value['features']['depth_m']['mean'] = float('nan')
        with self.assertRaises(ValueError):
            validate_summary(value)
        value = summary()
        value['window']['end_s'] = -1
        with self.assertRaises(ValueError):
            validate_summary(value)

    def test_fabricated_evidence_and_unknown_reference_rejected(self):
        for change in ({'evidence': [{'field': 'features.depth_m.mean', 'value': 55.0}]},
                       {'rag_references': ['invented']}, {'confidence': True},
                       {'recommendations': []}, {'anomaly_type': 'fire'}):
            report = DiagnosticAgent(FakeRuntime({**answer(), **change})).diagnose(summary())
            self.assertEqual(report['status'], 'invalid_response')
            self.assertEqual(report['anomaly_type'], 'unknown')

    def test_model_timeout_is_not_normal(self):
        report = DiagnosticAgent(FakeRuntime(error=TimeoutError('timeout'))).diagnose(summary())
        self.assertEqual(report['status'], 'model_error')
        self.assertEqual(report['anomaly_type'], 'unknown')

    def test_knowledge_context_is_saved_and_cited(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'kb.json'
            path.write_text(json.dumps([{'id': 'normal', 'title': 'normal operation',
                                         'text': 'Normal transients require observation.'}]))
            runtime = FakeRuntime({**answer(), 'rag_references': ['normal']})
            report = DiagnosticAgent(runtime, KnowledgeBase(path)).diagnose(summary())
            self.assertEqual(report['status'], 'ok')
            self.assertEqual(report['context'][0]['id'], 'normal')
            self.assertIn('references', json.loads(runtime.messages[1]['content']))

    def test_operator_feedback_does_not_change_report(self):
        report = DiagnosticAgent(FakeRuntime()).diagnose(summary())
        before = copy.deepcopy(report)
        self.assertEqual(feedback(report, 'needs_review', 'Check source data')['verdict'],
                         'needs_review')
        self.assertEqual(report, before)
        with self.assertRaises(ValueError):
            feedback(report, 'accepted', '')


class EvaluationTests(unittest.TestCase):
    def test_errors_count_in_accuracy_and_recall(self):
        rows = [{'case_id': 'a', 'expected_class': 'normal', 'status': 'ok',
                 'anomaly_type': 'propulsion', 'latency_ms': 10},
                {'case_id': 'b', 'expected_class': 'navigation', 'status': 'model_error',
                 'anomaly_type': 'normal', 'latency_ms': 20},
                {'case_id': 'c', 'expected_class': 'propulsion', 'status': 'ok',
                 'anomaly_type': 'propulsion', 'latency_ms': 30}]
        result = metrics(rows)
        self.assertAlmostEqual(result['accuracy'], 1/3)
        self.assertEqual(result['fpr'], 1)
        self.assertEqual(result['per_class']['propulsion']['precision'], 0.5)
        self.assertEqual(result['per_class']['navigation']['recall'], 0)
        self.assertEqual(result['latency_p95_ms'], 30)

    def test_windows_from_one_run_cannot_cross_splits(self):
        rows = [{'id': 'a', 'split': 'train', 'source_run_id': 'r1', 'expected_class': 'normal'},
                {'id': 'b', 'split': 'test', 'source_run_id': 'r1', 'expected_class': 'normal'}]
        with self.assertRaises(ValueError):
            validate_split(rows)

    def test_command_transition_is_not_propulsion_failure(self):
        value = summary()
        value['features']['thrusters'] = {'left': {
            'command': {'valid': True, 'change': -0.6},
            'rpm': {'valid': True, 'mean': 0},
            'command_steady_rpm': {'valid': True, 'mean': 1500}}}
        self.assertEqual(threshold(value), 'normal')

    def test_untrained_classifier_rejects_missing_classes(self):
        with self.assertRaises(ValueError):
            NearestCentroid().fit([{'summary': summary(), 'expected_class': 'normal'}])


class MultiNodeTests(unittest.TestCase):
    def test_link_outage_is_local_and_recovers(self):
        packets = [{'sender': node, 'receiver': 'monitor', 'sequence': i,
                    'sent_s': i/10} for node in ('auv_01', 'auv_02', 'auv_03') for i in range(100)]
        changes = [{'kind': 'link', 'sender': 'auv_02', 'receiver': 'monitor',
                    'available': False, 'stamp_s': 2},
                   {'kind': 'link', 'sender': 'auv_02', 'receiver': 'monitor',
                    'available': True, 'stamp_s': 6}]
        result = replay_network(packets, changes)
        links = {v['sender']: v for v in result['links']}
        self.assertEqual(links['auv_01']['pdr'], 1)
        self.assertLess(links['auv_02']['pdr'], 1)
        self.assertEqual(links['auv_03']['pdr'], 1)
        events = {v['event'] for v in result['observed_events'] if v['node'] == 'auv_02'}
        self.assertEqual(events, {'node_unreachable', 'node_reachable'})
        self.assertEqual(result, replay_network(packets, changes))

    def test_two_receivers_do_not_deduplicate_each_other(self):
        packets = [{'sender': 'auv_01', 'receiver': receiver, 'sequence': 1, 'sent_s': 0}
                   for receiver in ('auv_02', 'monitor')]
        self.assertEqual(len(replay_network(packets)['deliveries']), 2)


class NavigationTests(unittest.TestCase):
    def rows(self, drift=0):
        return [{'stamp_s': i/10, 'dvl_valid': True, 'orientation_xyzw': [0, 0, 0, 1],
                 'dvl_velocity_body_m_s': [1, 0, 0],
                 'position_estimate_m': [i/10*(1+drift), 0, 0],
                 'sources_age_s': {'imu': 0.01, 'dvl': 0.01, 'navigation': 0.01}}
                for i in range(51)]

    def test_straight_motion_without_drift(self):
        self.assertAlmostEqual(max(dvl_residuals(self.rows())), 0)

    def test_drift_compared_to_independent_velocity(self):
        self.assertAlmostEqual(dvl_residuals(self.rows(0.1))[-1], 0.5)

    def test_invalid_dvl_does_not_create_a_reference(self):
        rows = self.rows()
        rows[10]['dvl_valid'] = False
        self.assertEqual(dvl_residuals(rows), [])

    def test_rotation_to_world(self):
        q = [0, 0, math.sqrt(0.5), math.sqrt(0.5)]
        actual = rotate(q, [1, 0, 0])
        self.assertAlmostEqual(actual[0], 0)
        self.assertAlmostEqual(actual[1], 1)
