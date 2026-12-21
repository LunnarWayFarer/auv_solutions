"""ROS2-узлы мониторинга и диагностики с очередью и отдельной записью отчёта."""

import json
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Thread

from rclpy.node import Node
from std_msgs.msg import String

from .core import decode
from .diagnostic import ChromaKnowledge, DiagnosticAgent, KnowledgeBase, Ollama, validate_summary
from .monitoring import summarize
from .navigation import NavigationTracker
from .integration_agent import (
    DiagnosticAgentIntegration, LLMIntegrationAdapter, OllamaPing, report_for, validate_report,
)
from .nodes import spin


class Monitor(Node):
    def __init__(self):
        super().__init__('monitoring_agent')
        self.navigation_tracker = NavigationTracker()
        self.publisher = self.create_publisher(String, 'monitoring_summary', 10)
        self.errors = self.create_publisher(String, 'diagnostics/status', 10)
        self.create_subscription(String, 'telemetry_window', self.receive, 10)

    def receive(self, message):
        try:
            result = summarize(decode(message.data), self.navigation_tracker)
            self.publisher.publish(String(data=json.dumps(result, ensure_ascii=False,
                                                         allow_nan=False)))
        except (ValueError, KeyError, TypeError) as error:
            self.errors.publish(String(data=json.dumps({'status': 'invalid_input',
                                                       'error': str(error)})))


class Diagnostics(Node):
    def __init__(self):
        super().__init__('diagnostic_agent')
        mode = self.declare_parameter('mode', 'llm').value
        if mode not in ('llm', 'integration'):
            raise ValueError('mode must be llm or integration')
        model = self.declare_parameter('model', '').value
        url = self.declare_parameter('url', 'http://host.docker.internal:11434').value
        timeout = self.declare_parameter('timeout_s', 30.0).value
        kb_path = self.declare_parameter('knowledge', '').value
        db = self.declare_parameter('chroma_path', '').value
        embedding = self.declare_parameter('embedding_model', '').value
        report_format = self.declare_parameter('report_format', 'legacy').value
        if report_format not in ('legacy', 'ten_field'):
            raise ValueError('report_format must be legacy or ten_field')
        if mode == 'integration':
            use_ollama = self.declare_parameter('use_ollama', False).value
            self.agent = DiagnosticAgentIntegration(
                OllamaPing(model, url, timeout) if use_ollama else None)
        else:
            runtime = Ollama(model, url, timeout)
            kb = KnowledgeBase(kb_path) if kb_path else None
            if db:
                if not kb_path or not embedding:
                    raise ValueError('Chroma requires knowledge and embedding_model')
                kb = ChromaKnowledge(kb_path, db, runtime, embedding)
            self.agent = DiagnosticAgent(runtime, kb)
            if report_format == 'ten_field':
                self.agent = LLMIntegrationAdapter(self.agent)
        self.pending, self.ready = Queue(maxsize=2), Queue(maxsize=3)
        self.publisher = self.create_publisher(String, 'diagnostics/report', 10)
        self.errors = self.create_publisher(String, 'diagnostics/status', 10)
        self.create_subscription(String, 'monitoring_summary', self.receive, 10)
        self.create_timer(0.05, self.flush)
        self.stopping = False
        self.worker = Thread(target=self.work, daemon=True)
        self.worker.start()

    def receive(self, message):
        try:
            value = validate_summary(decode(message.data))
            self.pending.put_nowait(value)
        except Full:
            self.errors.publish(String(data=json.dumps(
                {'status': 'busy', 'run_id': value['run_id'], 'vehicle_id': value['vehicle_id'],
                 'window_id': value['window_id'], 'error': 'Diagnostic queue is full'})))
        except (ValueError, KeyError, TypeError) as error:
            self.errors.publish(String(data=json.dumps({'status': 'invalid_input',
                                                       'error': str(error)})))

    def work(self):
        while not self.stopping:
            try:
                value = self.pending.get(timeout=0.1)
            except Empty:
                continue
            try:
                result = self.agent.diagnose(value)
                if isinstance(result, tuple):
                    result, _log = result
            except Exception as error:
                self.get_logger().error(f'Diagnostic request failed: {error}')
                result = report_for(value, 'error', recommendations=[
                    'Проверить журнал диагностического агента.'])
            # Ограниченная очередь не даёт модели накопить отчёты в памяти.
            while not self.stopping:
                try:
                    self.ready.put(result, timeout=0.1)
                    break
                except Full:
                    pass

    def flush(self):
        while True:
            try:
                result = self.ready.get_nowait()
            except Empty:
                break
            self.publisher.publish(String(data=json.dumps(result, ensure_ascii=False,
                                                         allow_nan=False)))

    def destroy_node(self):
        self.stopping = True
        return super().destroy_node()


class DiagnosticRecorder(Node):
    def __init__(self):
        super().__init__('diagnostic_report_recorder')
        path = Path(self.declare_parameter('output', '/tmp/auv-diagnostic-reports.jsonl').value)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.file = path.open('a', encoding='utf-8')
        self.seen = set()
        self.create_subscription(String, 'diagnostics/report', self.receive, 10)

    def receive(self, message):
        try:
            report = decode(message.data)
            if set(report) == set(report_for({}, 'error')):
                validate_report(report)
            elif report['schema_version'] != '1.0' or report['status'] not in (
                    'ok', 'insufficient_data', 'model_error', 'invalid_response'):
                raise ValueError('Unsupported report')
            key = tuple(report[k] for k in ('run_id', 'vehicle_id', 'window_id'))
            if not all(isinstance(v, str) and v for v in key):
                raise ValueError('Missing report identity')
            if key in self.seen:
                return
            self.file.write(json.dumps(report, ensure_ascii=False, allow_nan=False)+'\n')
            self.file.flush()
            self.seen.add(key)
        except (ValueError, KeyError, TypeError) as error:
            self.get_logger().error(str(error))

    def destroy_node(self):
        self.file.close()
        return super().destroy_node()


def monitor_main():
    spin(Monitor)


def diagnostic_main():
    spin(Diagnostics)


def recorder_main():
    spin(DiagnosticRecorder)
