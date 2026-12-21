"""Локальный HTTP-интерфейс для проверки в Postman или Insomnia."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from threading import Lock

from .core import decode
from .diagnostic import ChromaKnowledge, DiagnosticAgent, KnowledgeBase, Ollama


def handler(agent):
    lock = Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def reply(self, code, value):
            body = json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/health':
                self.reply(200, {'status': 'service_running', 'model': agent.runtime.model,
                                 'model_availability_checked': False})
            else:
                self.reply(404, {'error': 'Unknown route'})

        def do_POST(self):
            if self.path != '/diagnose':
                self.reply(404, {'error': 'Unknown route'})
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 1_000_000:
                    self.reply(413, {'error': 'Expected JSON body up to 1 MB'})
                    return
                if not lock.acquire(blocking=False):
                    self.reply(429, {'status': 'busy'})
                    return
                try:
                    report = agent.diagnose(decode(self.rfile.read(size).decode('utf-8')))
                finally:
                    lock.release()
                self.reply(200 if report['status'] in ('ok', 'insufficient_data') else 502, report)
            except (ValueError, KeyError, TypeError, UnicodeError) as error:
                self.reply(400, {'status': 'invalid_input', 'error': str(error)})

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True)
    parser.add_argument('--url', default='http://localhost:11434')
    parser.add_argument('--knowledge', type=Path)
    parser.add_argument('--chroma', type=Path)
    parser.add_argument('--embedding-model')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    runtime = Ollama(args.model, args.url)
    kb = KnowledgeBase(args.knowledge) if args.knowledge else None
    if args.chroma:
        if not args.knowledge or not args.embedding_model:
            parser.error('--chroma requires --knowledge and --embedding-model')
        kb = ChromaKnowledge(args.knowledge, args.chroma, runtime, args.embedding_model)
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler(DiagnosticAgent(runtime, kb)))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
