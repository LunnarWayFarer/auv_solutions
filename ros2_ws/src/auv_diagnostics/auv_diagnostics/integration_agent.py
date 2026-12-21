"""Ten-field integration report, based on the team's numeric baseline.

Adapted from diagnostic_agent_integration.py supplied by Khanzada Mubashir Hassan.
Ollama is optional and is used only to check transport and timeout handling.
"""

import json
import math
import time
from urllib.request import Request, urlopen

from .diagnostic import feature_value, validate_summary
from .evaluation import threshold


REPORT_FIELDS = ('schema_version', 'run_id', 'vehicle_id', 'window_id', 'status',
                 'anomaly_type', 'confidence', 'evidence', 'recommendations', 'rag_references')
CLASS_MAP = {'normal': 'none', 'propulsion': 'propulsion_failure',
             'navigation': 'navigation_drift', 'communication': 'communication_anomaly'}


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def report_for(summary, status, anomaly=None, evidence=(), recommendations=()):
    result = {key: summary.get(key) for key in ('run_id', 'vehicle_id', 'window_id')}
    result.update(schema_version='1.0', status=status, anomaly_type=anomaly, confidence=None,
                  evidence=list(evidence), recommendations=list(recommendations), rag_references=[])
    return {key: result[key] for key in REPORT_FIELDS}


def validate_report(report, summary=None):
    if not isinstance(report, dict) or set(report) != set(REPORT_FIELDS):
        raise ValueError('Expected exactly ten report fields')
    if report['schema_version'] != '1.0' or report['status'] not in (
            'ok', 'insufficient_data', 'error'):
        raise ValueError('Invalid report version or status')
    for key in ('run_id', 'vehicle_id', 'window_id'):
        if not isinstance(report[key], str) or not report[key]:
            raise ValueError('Missing report identity')
        if summary is not None and report[key] != summary[key]:
            raise ValueError('Report identity differs from input')
    if report['status'] == 'ok':
        if report['anomaly_type'] not in CLASS_MAP.values():
            raise ValueError('Invalid anomaly type')
    elif (report['anomaly_type'] is not None or report['confidence'] is not None
          or report['evidence'] or report['rag_references']):
        raise ValueError('Failed diagnosis must have null class and empty evidence')
    confidence = report['confidence']
    if confidence is not None and (not finite(confidence) or not 0 <= confidence <= 1):
        raise ValueError('Invalid confidence')
    for key in ('evidence', 'recommendations', 'rag_references'):
        if not isinstance(report[key], list):
            raise ValueError('Report collections must be arrays')
    if any(not isinstance(text, str) or not text.strip()
           for text in report['recommendations']+report['rag_references']):
        raise ValueError('Invalid recommendation or reference')
    for item in report['evidence']:
        if not isinstance(item, dict) or set(item) != {'field', 'value'}:
            raise ValueError('Invalid evidence')
        if summary is not None and feature_value(summary, item['field']) != item['value']:
            raise ValueError('Evidence differs from input')
    json.dumps(report, allow_nan=False)
    return report


class OllamaPing:
    def __init__(self, model, url='http://localhost:11434', timeout_s=120):
        self.model, self.url, self.timeout_s = model, url.rstrip('/'), timeout_s

    def __call__(self):
        body = {'model': self.model, 'stream': False, 'format': 'json',
                'options': {'temperature': 0},
                'messages': [{'role': 'user', 'content': 'Reply with {"ok": true}'}]}
        request = Request(self.url+'/api/chat', json.dumps(body).encode(),
                          headers={'Content-Type': 'application/json'})
        with urlopen(request, timeout=self.timeout_s) as response:
            answer = json.loads(json.loads(response.read())['message']['content'])
        if not isinstance(answer, dict) or answer.get('ok') is not True:
            raise ValueError('Unexpected Ollama ping reply')


class DiagnosticAgentIntegration:
    def __init__(self, ping=None):
        self.ping = ping

    def diagnose(self, summary):
        start = time.monotonic()
        log = {'mode': 'integration', 'llm_diagnosis': False}
        try:
            validate_summary(summary)
            # Delivery counters can establish a communication fault even when
            # physical telemetry is stale. They cannot establish a motor fault.
            communication = summary['features'].get('communication', {})
            loss, delay = communication.get('loss_pct'), communication.get('latency_mean_ms')
            communication_paths = []
            if finite(loss) and 10 < loss <= 100:
                communication_paths.append('features.communication.loss_pct')
            if finite(delay) and delay > 500:
                communication_paths.append('features.communication.latency_mean_ms')
            quality = summary['data_quality']
            if communication_paths:
                label, paths = 'communication', communication_paths
            elif (summary['status'] != 'ok' or not quality['window_complete']
                  or quality['missing_sources'] or quality['stale_sources']):
                return report_for(summary, 'insufficient_data', recommendations=[
                    'Проверить полноту и свежесть показаний.']), log
            else:
                label, paths = threshold(summary), []
                for name, thruster in summary['features'].get('thrusters', {}).items():
                    for field in ('command', 'rpm'):
                        stat = thruster.get(field, {})
                        if stat.get('valid') and finite(stat.get('mean')):
                            paths.append(f'features.thrusters.{name}.{field}.mean')
                for field in ('position_prediction_residual_m',
                              'navigation_dead_reckoning_residual_m'):
                    stat = summary['features'].get(field, {})
                    if stat.get('valid') and finite(stat.get('mean')):
                        paths.append(f'features.{field}.mean')
            if label not in CLASS_MAP:
                raise ValueError('Numeric baseline returned no diagnosis')
            if self.ping:
                self.ping()
            recommendations = {
                'normal': 'Сопоставить со следующим окном, продолжить наблюдение.',
                'propulsion': 'Проверить передачу команды и отклик движителей, учесть реверс.',
                'navigation': 'Проверить навигацию, время и координаты, сопоставить с DVL.',
                'communication': 'Проверить доставку сообщений и восстановление обмена.',
            }
            evidence = [{'field': path, 'value': feature_value(summary, path)} for path in paths]
            result = report_for(summary, 'ok', CLASS_MAP[label], evidence,
                                [recommendations[label]])
            validate_report(result, summary)
        except (ValueError, KeyError, TypeError, OSError, RuntimeError) as error:
            log['error'] = str(error)
            result = report_for(summary if isinstance(summary, dict) else {}, 'error',
                                recommendations=['Проверить входные данные и журнал агента.'])
        log['latency_ms'] = (time.monotonic()-start)*1000
        return result, log


class LLMIntegrationAdapter:
    """Map the existing project LLM agent to the team's ten-field contract."""

    def __init__(self, agent):
        self.agent = agent

    def diagnose(self, summary):
        raw = self.agent.diagnose(summary)
        status = raw['status']
        label = raw.get('anomaly_type')
        if status == 'ok' and label in CLASS_MAP:
            report = report_for(summary, 'ok', CLASS_MAP[label], raw['evidence'],
                                raw['recommendations'])
            report['confidence'] = raw['confidence']
            report['rag_references'] = raw['rag_references']
        else:
            mapped = 'insufficient_data' if status == 'insufficient_data' or (
                status == 'ok' and label == 'unknown') else 'error'
            report = report_for(summary, mapped, recommendations=raw['recommendations'])
        validate_report(report, summary)
        return report, raw
