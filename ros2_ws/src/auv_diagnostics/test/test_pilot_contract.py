import copy
import unittest

from auv_diagnostics.diagnostic import validate_summary
from auv_diagnostics.integration_agent import DiagnosticAgentIntegration, validate_report
from auv_diagnostics.integration_agent import LLMIntegrationAdapter
from auv_diagnostics.diagnostic import DiagnosticAgent
from auv_diagnostics.monitoring import summarize
from test_diagnostic import FakeRuntime, answer, summary
from test_monitoring_network import sample_window


class PilotContractTests(unittest.TestCase):
    def test_llm_adapter_preserves_ten_fields_and_evidence(self):
        value = summary()
        report, raw = LLMIntegrationAdapter(DiagnosticAgent(FakeRuntime())).diagnose(value)
        validate_report(report, value)
        self.assertEqual(report['anomaly_type'], 'none')
        self.assertEqual(report['evidence'], raw['evidence'])

    def test_llm_unknown_and_model_error_never_become_normal(self):
        for runtime, expected in (
                (FakeRuntime({**answer(), 'anomaly_type': 'unknown'}), 'insufficient_data'),
                (FakeRuntime(error=TimeoutError('timeout')), 'error')):
            report, _ = LLMIntegrationAdapter(DiagnosticAgent(runtime)).diagnose(summary())
            self.assertEqual(report['status'], expected)
            self.assertIsNone(report['anomaly_type'])

    def test_model_prompt_is_bounded_while_agent_retains_original_rows(self):
        import json

        value = summarize(sample_window())
        original = copy.deepcopy(value)
        runtime = FakeRuntime()
        DiagnosticAgent(runtime).diagnose(value)
        selected = json.loads(runtime.messages[1]['content'])['telemetry']
        self.assertLessEqual(len(selected['samples']), 8)
        self.assertEqual(selected['samples'][0]['stamp_s'], value['telemetry']['samples'][0]['stamp_s'])
        self.assertEqual(selected['samples'][-1]['stamp_s'], value['telemetry']['samples'][-1]['stamp_s'])
        self.assertEqual(selected['samples'][-1]['thruster_rpm'], [0.0]*4)
        self.assertEqual(value, original)

    def test_all_samples_are_forwarded_without_aliasing(self):
        window = sample_window()
        result = summarize(window)
        self.assertEqual(result['telemetry']['samples'], window['samples'])
        window['samples'][0]['depth_m'] = 999
        self.assertEqual(result['telemetry']['samples'][0]['depth_m'], 5.0)
        validate_summary(result)

    def test_ten_second_window_needs_more_than_five_seconds_of_data(self):
        window = sample_window()
        window['window']['end_s'] = 10
        self.assertFalse(summarize(window)['data_quality']['window_complete'])

    def test_native_sensor_series_are_forwarded(self):
        window = sample_window()
        window['sensor_series'] = {'imu': [{'stamp_s': 0.1, 'message': {'value': 1}}]}
        self.assertEqual(summarize(window)['telemetry']['sensor_series'], window['sensor_series'])

    def test_nested_annotation_is_rejected(self):
        window = sample_window()
        window['samples'][0]['sensor'] = {'fault_label': 'propulsion'}
        with self.assertRaises(ValueError):
            summarize(window)

    def test_null_means_do_not_escape_or_block_next_request(self):
        summary = summarize(sample_window())
        bad = copy.deepcopy(summary)
        for thruster in bad['features']['thrusters'].values():
            thruster['command_steady_rpm']['mean'] = None
        agent = DiagnosticAgentIntegration()
        report, _ = agent.diagnose(bad)
        self.assertEqual(report['status'], 'error')
        self.assertIsNone(report['anomaly_type'])
        report, _ = agent.diagnose(summary)
        self.assertEqual(report['status'], 'ok')
        validate_report(report, summary)

    def test_stale_physical_data_with_delivery_evidence(self):
        window = sample_window()
        window['samples'][0]['sources_age_s']['imu'] = 5
        window['communication'] = {'loss_pct': 25.0, 'latency_mean_ms': 100.0}
        summary = summarize(window)
        self.assertEqual(summary['status'], 'insufficient_data')
        report, _ = DiagnosticAgentIntegration().diagnose(summary)
        self.assertEqual(report['anomaly_type'], 'communication_anomaly')
        validate_report(report, summary)

    def test_missing_data_without_delivery_evidence_stays_unknown(self):
        window = sample_window()
        window['samples'] = []
        summary = summarize(window)
        report, _ = DiagnosticAgentIntegration().diagnose(summary)
        self.assertEqual(report['status'], 'insufficient_data')
        validate_report(report, summary)

    def test_timeout_keeps_ten_field_error_contract(self):
        def timeout():
            raise TimeoutError('request timed out')

        summary = summarize(sample_window())
        report, _ = DiagnosticAgentIntegration(timeout).diagnose(summary)
        self.assertEqual(report['status'], 'error')
        validate_report(report, summary)


if __name__ == '__main__':
    unittest.main()
