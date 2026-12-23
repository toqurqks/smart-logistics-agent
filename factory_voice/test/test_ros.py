import json
import time
from threading import Thread

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from factory_voice.nodes import MockServer, Trigger, transcript
from factory_voice.intent import mock


def test_pipeline(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '88')
    rclpy.init()
    executor = SingleThreadedExecutor()
    cli, server, probe = Trigger(parameter_overrides=[Parameter('llm', value='mock')]), MockServer(), Node('voice_probe')
    nodes = [cli, probe]
    service_executor = SingleThreadedExecutor()
    service_executor.add_node(server)
    worker = Thread(target=service_executor.spin)
    worker.start()
    running = True
    events = []
    pub = probe.create_publisher(String, '/voice/transcript', 10)
    probe.create_subscription(String, '/voice/status', lambda m: events.append(json.loads(m.data)), 50)
    for node in nodes:
        executor.add_node(node)

    def until(predicate, limit=4):
        end = time.monotonic() + limit
        while not predicate():
            assert time.monotonic() < end, events
            executor.spin_once(timeout_sec=0.02)

    def send(text, uid=None):
        msg = transcript(text, uid)
        pub.publish(msg)
        return json.loads(msg.data)['utterance_id']

    def expect(uid, status):
        until(lambda: any(e['request_id'] == uid and e['status'] == status for e in events))

    red = '빨간 블록 하나 분류해 줘'
    try:
        until(lambda: pub.get_subscription_count() and cli.output.get_subscription_count()
              and cli.client.service_is_ready())
        uid = send(red)
        expect(uid, 'ACCEPTED')
        expect(send(red, uid), 'DUPLICATE')
        assert server.calls == {uid: [('RED', 1)]}
        blue = send('바람 블록 하나 옮겨줘')
        expect(blue, 'ACCEPTED')
        assert server.calls[blue] == [('BLUE', 1)]
        for text in ('파랑 블록 분유해줘', '파랑 블록 분류해줘 분류해줘', '블록 하나 분류해 줘', '빨간 블록 분류해 줘', '빨강이랑 파랑 중 하나 분류해 줘'):
            expect(send(text), 'CLARIFY')
        for text in ('빨간 블록 두 개 분류해', '초록 블록 하나 분류해',
                     '빨간 블록 하나 분류하지 마', '컨베이어 켜'):
            expect(send(text), 'REJECTED')
        expect(send(''), 'IGNORED')
        for bad in ('{', '{}', mock(red).replace('1', 'true'), mock(red).replace('RED', 'BLUE')):
            cli.parse = lambda text: bad
            expect(send(red), 'ERROR')
        cli.parse = lambda text: 1 / 0
        expect(send(red), 'ERROR')
        assert len(server.calls) == 2
        cli.parse = mock
        duplicate = Node('voice_trigger')
        try:
            duplicate.create_subscription(String, '/voice/transcript', lambda msg: None, 10)
            until(lambda: pub.get_subscription_count() == 2)
            expect(send(red), 'ERROR')
            assert len(server.calls) == 2
        finally:
            duplicate.destroy_node()
        until(lambda: pub.get_subscription_count() == 1)
        server.accept = False
        refused = send(red)
        expect(refused, 'REJECTED')
        assert server.calls[refused] == [('RED', 1)]
        server.accept, server.delay, cli.timeout = True, 0.6, 0.25
        slow = send(red)
        until(lambda: slow in server.calls)
        expect(send(red, slow), 'DUPLICATE')
        busy = send(red)
        expect(busy, 'BUSY')
        expect(slow, 'UNKNOWN')
        end = time.monotonic() + 0.6
        until(lambda: time.monotonic() >= end)
        assert busy not in server.calls and server.calls[slow] == [('RED', 1)]
        assert [e['status'] for e in events if e['request_id'] == slow] == ['DUPLICATE', 'UNKNOWN']
        service_executor.shutdown()
        worker.join()
        server.destroy_node()
        running = False
        until(lambda: not cli.client.service_is_ready())
        cli.discovery = 0.1
        expect(send(red), 'UNAVAILABLE')
        assert len(server.calls) == 4
    finally:
        if running:
            service_executor.shutdown()
            worker.join()
            server.destroy_node()
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()
