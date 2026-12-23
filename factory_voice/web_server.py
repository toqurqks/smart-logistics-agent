"""Local browser client with a dedicated ROS 2 mock factory."""
import io
import json
import re
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from time import monotonic
from uuid import uuid4

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from factory_voice.audio import recognize
from factory_voice.intent import normalize_spoken
from factory_voice.nodes import MockServer, Trigger, transcript

ROOT = Path(__file__).parent / 'web'
PORT = 8765
busy = Lock()


@lru_cache(maxsize=1)
def whisper():
    from faster_whisper import WhisperModel
    return WhisperModel('small', device='cpu', compute_type='int8', local_files_only=True)


def transcribe(data):
    from faster_whisper.audio import decode_audio
    samples = decode_audio(io.BytesIO(data), sampling_rate=16000)
    if not 3200 <= len(samples) <= 16000 * 12 or abs(samples).max() < .005:
        return ''
    return recognize(whisper(), (samples * 32767).astype('<i2').tobytes())


class Factory(Node):
    def __init__(self):
        super().__init__('web_monitor')
        self.events = {}
        self.pub = self.create_publisher(String, '/voice/transcript', 10)
        self.create_subscription(String, '/voice/status', self.status, 10)
        self.create_subscription(String, '/mock/factory/receipts', self.receipt, 20)

    def status(self, msg):
        self.events['status'] = json.loads(msg.data)

    def receipt(self, msg):
        self.events['receipt'] = json.loads(msg.data)

    def submit(self, raw):
        if re.fullmatch(r'(?:블[록럭])?내려(?:놔|놓기|놓아|줘|놔줘|놓아줘)[.!]*', ''.join(raw.split())):
            return dict(text=raw, status='DROP')
        # Translate only a final lift verb. The original parser checks the full request.
        text = re.sub(r'(?:들어(?:\s*올려)?|집어(?:올려)?|들기|올려)\s*(?:줘요?|주세요|주라)?[.!]*$',
                      '분류해 줘', raw)
        uid = str(uuid4())
        self.events.clear()
        self.pub.publish(transcript(text, uid))
        deadline = monotonic() + 9
        while monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
            status = self.events.get('status', {})
            receipt = self.events.get('receipt', {})
            if status.get('request_id') != uid:
                continue
            if status['status'] != 'ACCEPTED':
                return dict(status, text=raw, normalized=normalize_spoken(text))
            if (receipt.get('request_id') == uid and receipt['calls'] == 1
                    and receipt['quantity'] == 1 and receipt['color'] in ('RED', 'BLUE')):
                return dict(status, text=raw, normalized=normalize_spoken(text), receipt=receipt)
        return dict(text=raw, status='UNKNOWN', reason='모의 서버 수신을 확인하지 못했습니다.')


class Handler(BaseHTTPRequestHandler):
    def reply(self, data, mime='application/json', code=200):
        if isinstance(data, dict):
            data = json.dumps(data).encode()
        self.send_response(code)
        self.send_header('Content-Type', mime + '; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        files = {'/': ('index.html', 'text/html'), '/app.js': ('app.js', 'text/javascript'),
                 '/style.css': ('style.css', 'text/css')}
        if self.path not in files:
            return self.send_error(404)
        name, mime = files[self.path]
        self.reply((ROOT / name).read_bytes(), mime)

    def do_POST(self):
        host = self.headers.get('Host')
        if (host not in (f'localhost:{PORT}', f'127.0.0.1:{PORT}')
                or self.headers.get('Origin', 'http://' + host) != 'http://' + host
                or self.headers.get('X-Factory') != 'web'):
            return self.send_error(403)
        size = self.headers.get('Content-Length', '')
        if self.path not in ('/audio', '/command') or not size.isdigit() or not 0 < int(size) <= 1000000:
            return self.send_error(400)
        data = self.rfile.read(int(size))
        if not busy.acquire(False):
            return self.reply(dict(status='BUSY', reason='이전 명령을 처리하고 있습니다.'))
        try:
            raw = (transcribe(data) if self.path == '/audio' else data.decode()).strip()
            if not 0 < len(raw) <= 150:
                return self.reply(dict(status='IGNORED', reason='짧고 또렷하게 다시 말씀해 주세요.'))
            self.reply(factory.submit(raw))
        except Exception as error:
            print(error)
            self.reply(dict(status='ERROR', reason='처리 오류입니다. 텍스트로 다시 시도해 주세요.'))
        finally:
            busy.release()


if __name__ == '__main__':
    server = ThreadingHTTPServer(('127.0.0.1', PORT), Handler)
    rclpy.init()
    executor = SingleThreadedExecutor()
    factory = Factory()
    nodes = [factory, Trigger(parameter_overrides=[Parameter('llm', value='mock')]), MockServer()]
    for node in nodes:
        executor.add_node(node)
    print(f'http://127.0.0.1:{PORT}')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()
