import copy
import unittest

from auv_diagnostics.integration_agent import report_for
from auv_diagnostics.report_evaluation import evaluate_reports, read_report_lines


def item(index, label='normal', case='case', source='physical-run', transition=False):
    summary = {'run_id': case, 'vehicle_id': 'auv_01', 'window_id': f'w{index:04}', 'features': {}}
    return {**summary, 'summary': summary, 'primary_class': label, 'secondary_classes': [],
            'case_id': case, 'source_run_id': source, 'end_s': (index+1)*5,
            'fault_start_s': 5 if label != 'normal' else None, 'transition_window': transition}


class ReportEvaluationTests(unittest.TestCase):
    def test_bad_json_does_not_remove_an_expected_window(self):
        parsed = read_report_lines(['{broken', ''])
        result = evaluate_reports([item(0)], parsed, 20)
        self.assertEqual(result['windows'], 1)
        self.assertEqual(result['correct'], 0)
        self.assertEqual(result['unidentifiable_reports'], 1)
        self.assertEqual(result['response_errors'], {'missing_report': 1})

    def test_missing_and_duplicate_reports_remain_in_denominator(self):
        expected = [item(0), item(1)]
        report = report_for(expected[0]['summary'], 'ok', 'none')
        result = evaluate_reports(expected, [report, copy.deepcopy(report)], 20)
        self.assertEqual(result['windows'], 2)
        self.assertEqual(result['correct'], 0)
        self.assertEqual(result['response_errors'], {'duplicate_report': 1, 'missing_report': 1})

    def test_fault_presence_and_onset_delay_are_separate_from_window_accuracy(self):
        expected = [item(0), item(1, 'propulsion', transition=True), item(2, 'propulsion')]
        reports = [report_for(e['summary'], 'ok', label) for e, label in
                   zip(expected, ('none', 'none', 'propulsion_failure'))]
        result = evaluate_reports(expected, reports, 20)
        self.assertEqual(result['correct'], 2)
        self.assertEqual(result['fault_cases_detected'], 1)
        self.assertEqual(result['fault_cases'], 1)
        self.assertEqual(result['transition_windows'], {'correct': 0, 'total': 1})
        self.assertEqual(result['detection_delays'][0]['window_end_minus_onset_s'], 10)

    def test_shared_replays_are_one_source_group(self):
        expected = [item(0, case='original'), item(0, case='replay')]
        reports = [report_for(e['summary'], 'ok', 'none') for e in expected]
        result = evaluate_reports(expected, reports, 20)
        self.assertEqual(result['case_count'], 2)
        self.assertEqual(result['source_groups'], 1)
        self.assertEqual(result['source_group_bootstrap_interval'], [1, 1])

    def test_unknown_is_an_error_but_not_a_false_alarm(self):
        expected = [item(0)]
        report = report_for(expected[0]['summary'], 'insufficient_data')
        result = evaluate_reports(expected, [report], 20)
        self.assertEqual(result['correct'], 0)
        self.assertEqual(result['false_alarms'], 0)
        self.assertEqual(result['response_errors'], {'insufficient_data': 1})

    def test_normal_window_with_fault_report_is_a_false_alarm(self):
        expected = [item(0)]
        report = report_for(expected[0]['summary'], 'ok', 'navigation_drift')
        result = evaluate_reports(expected, [report], 20)
        self.assertEqual(result['fpr'], 1)


if __name__ == '__main__':
    unittest.main()
