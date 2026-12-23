import argparse
import signal
from threading import Event
from concurrent.futures import ThreadPoolExecutor
import json
from time import monotonic, sleep
from uuid import UUID, uuid4

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from factory_interfaces.srv import SubmitSortJob

from .intent import (DEFAULT_MODEL, clarification, local_intent, mock, normalize_spoken,
                     ollama_parser, validate, unique_fields)

SERVICE = '/mock/factory/submit_sort_job'


def message(**fields):
    return String(data=json.dumps(fields, ensure_ascii=False))


def transcript(text, uid=None):
    return message(utterance_id=uid or str(uuid4()), text=text.strip())


class Trigger(Node):
    def __init__(self, **kwargs):
        super().__init__('voice_trigger', **kwargs)
        mode = self.declare_parameter('llm', 'ollama').value
        if mode not in ('mock', 'ollama'):
            raise ValueError('llm은 mock 또는 ollama만 가능합니다')
        model = self.declare_parameter('model', DEFAULT_MODEL).value
        self.parse = mock if mode == 'mock' else ollama_parser(model)
        self.get_logger().info('의도 분석 모델 ' + (model if mode == 'ollama' else 'mock'))
        self.discovery = self.declare_parameter('discovery_sec', 2.0).value
        self.timeout = self.declare_parameter('response_sec', 5.0).value
        self.client = self.create_client(SubmitSortJob, SERVICE)
        if self.client.srv_name != SERVICE:
            raise ValueError('서비스 경로 변경 금지')
        self.corrections = self.create_publisher(String, '/voice/normalized', 20)
        self.output = self.create_publisher(String, '/voice/status', 10)
        self.seen = set()
        self.active = None
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.create_subscription(String, '/voice/transcript', self.receive, 100)
        self.create_timer(0.02, self.advance)

    def report(self, uid, stage, status, reason, start):
        msg = message(request_id=uid, stage=stage, status=status, reason=reason,
                      elapsed_ms=round((monotonic() - start) * 1000))
        self.output.publish(msg)
        self.get_logger().info(msg.data)

    def receive(self, msg):
        start = monotonic()
        try:
            item = json.loads(msg.data, object_pairs_hook=unique_fields)
            uid, text = item['utterance_id'], item['text']
            if (set(item) != {'utterance_id', 'text'} or not isinstance(uid, str)
                    or str(UUID(uid)) != uid or not isinstance(text, str)):
                raise ValueError
        except (TypeError, ValueError, KeyError):
            return self.report('', 'input', 'ERROR', '전사 JSON 또는 UUID 오류', start)
        if uid in self.seen:
            return self.report(uid, 'input', 'DUPLICATE', '이미 수신한 ID', start)
        self.seen.add(uid)
        if self.active:
            return self.report(uid, 'input', 'BUSY', '처리 중, 새로 요청하세요', start)
        if not text.strip():
            return self.report(uid, 'input', 'IGNORED', '빈 전사', start)
        corrected = normalize_spoken(text)
        self.corrections.publish(message(request_id=uid, text=corrected))
        if corrected != text:
            self.get_logger().info(f'발화 보정 [{uid}] {text} → {corrected}')
        text = corrected
        if local_intent(text)[0] == 'clarify':
            return self.report(uid, 'parse', 'CLARIFY', clarification(text), start)
        self.active, self.start, self.stage = uid, start, 'parse'
        self.pending = self.pool.submit(lambda: validate(text, self.parse(text)))

    def finish(self, status, reason):
        self.report(self.active, self.stage, status, reason, self.start)
        self.active = None

    def submit_sort_job(self):
        # Multiple trigger processes would otherwise submit the same transcript.
        subscribers = self.get_subscriptions_info_by_topic('/voice/transcript')
        if sum(info.node_name == self.get_name() for info in subscribers) > 1:
            return self.finish('ERROR', 'voice_trigger 중복 실행. launch를 하나만 유지하세요.')
        request = SubmitSortJob.Request(request_id=self.active, color=self.color, quantity=self.qty)
        self.stage = 'submit'
        self.deadline = monotonic() + self.timeout
        self.pending = self.client.call_async(request)

    def advance(self):
        if not self.active:
            return
        try:
            if self.stage == 'parse':
                if not self.pending.done():
                    return
                intent, self.color, self.qty = self.pending.result()
                if intent == 'clarify':
                    return self.finish('CLARIFY', '빨강 또는 파랑 중 한 색과 수량 한 개를 말씀해 주세요')
                if intent == 'reject':
                    return self.finish('REJECTED', '빨강 또는 파랑 블록 한 개의 분류 지시만 지원합니다')
                self.stage = 'discovery'
                self.deadline = monotonic() + self.discovery
            if self.stage == 'discovery':
                if self.client.service_is_ready():
                    self.submit_sort_job()
                elif monotonic() >= self.deadline:
                    self.finish('UNAVAILABLE', '관제 서비스 미연결')
            elif self.pending.done():
                result = self.pending.result()
                self.finish('ACCEPTED' if result.accepted else 'REJECTED', result.message)
            elif monotonic() >= self.deadline:
                self.client.remove_pending_request(self.pending)
                self.finish('UNKNOWN', '응답 시간 초과, 접수 여부 확인 필요')
        except Exception as error:
            if isinstance(error, ConnectionError):
                self.get_logger().error('로컬 Ollama 연결 실패. ollama serve 실행 상태를 확인하세요.')
            elif isinstance(error, RuntimeError) and self.stage == 'parse':
                self.get_logger().error(str(error))
            self.finish('UNKNOWN' if self.stage == 'submit' else 'ERROR',
                        '처리 실패 ' + type(error).__name__)

    def destroy_node(self):
        self.pool.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()


class MockServer(Node):
    def __init__(self, **kwargs):
        super().__init__('mock_server', **kwargs)
        self.accept = self.declare_parameter('accept', True).value
        self.delay = self.declare_parameter('delay_sec', 0.0).value
        self.receipts = self.create_publisher(String, '/mock/factory/receipts', 20)
        self.calls = {}
        self.stopping = Event()
        self.create_service(SubmitSortJob, SERVICE, self.on_request)

    def on_request(self, req, res):
        calls = self.calls.setdefault(req.request_id, [])
        calls.append((req.color, req.quantity))
        self.receipts.publish(message(request_id=req.request_id, color=req.color,
                                      quantity=req.quantity, calls=len(calls)))
        self.get_logger().info(f'id={req.request_id} color={req.color} quantity={req.quantity} calls={len(calls)}')
        res.accepted = (self.accept and len(calls) == 1 and req.color in ('RED', 'BLUE')
                        and req.quantity == 1)
        res.message = '모의 접수' if res.accepted else '모의 거절 또는 중복 ID'
        self.stopping.wait(self.delay)
        return res


def run(factory):
    # Let spin_once return before destroying DDS entities on SIGINT/SIGTERM.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = factory()
        stop = getattr(node, 'stopping', Event())
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: stop.set())
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()


def trigger():
    run(Trigger)


def server():
    run(MockServer)


def send(pub_node, pub, msg):
    until = monotonic() + 5
    while not any(info.node_name == 'voice_trigger'
                  for info in pub_node.get_subscriptions_info_by_topic('/voice/transcript')):
        if monotonic() >= until:
            raise RuntimeError('전사 구독자가 없습니다. voice_trigger를 먼저 실행하세요.')
        sleep(0.05)
    pub.publish(msg)
    pub.wait_for_all_acked(rclpy.duration.Duration(seconds=2))


def text():
    parser = argparse.ArgumentParser()
    parser.add_argument('command')
    parser.add_argument('--id', type=lambda s: str(UUID(s)))
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = Node('voice_text')
    try:
        pub = node.create_publisher(String, '/voice/transcript', 10)
        msg = transcript(args.command, args.id)
        send(node, pub, msg)
        print(msg.data)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
