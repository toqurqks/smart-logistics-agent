"""Read-only ROS monitor. Join independently arriving events by utterance UUID."""
from collections import OrderedDict
from datetime import datetime
import json
import signal
from time import monotonic
from uuid import UUID

from PyQt5 import QtCore as C, QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32, String

from .intent import local_intent, normalize_spoken

TOPICS = {
    'transcript': '/voice/transcript', 'normalized': '/voice/normalized',
    'receipt': '/mock/factory/receipts', 'status': '/voice/status',
}
STATES = {
    'ACCEPTED': '접수 완료', 'REJECTED': '거절', 'CLARIFY': '다시 말해 주세요',
    'UNKNOWN': '접수 여부 미확인', 'UNAVAILABLE': '서버 미연결', 'BUSY': '처리 중으로 거절',
    'ERROR': '오류', 'DUPLICATE': '중복 무시', 'IGNORED': '무시',
    'WAIT': '결과 대기', 'IDLE': '발화 대기',
}
COLORS = {'RED': ('빨강', '#d84947'), 'BLUE': ('파랑', '#2563d8')}
MUTED = '#576b82'


def merge(records, kind, event):
    uid = event['utterance_id' if kind == 'transcript' else 'request_id']
    if not isinstance(uid, str) or str(UUID(uid)) != uid:
        return
    if kind in ('transcript', 'normalized') and not isinstance(event.get('text'), str):
        return
    if kind == 'status' and not isinstance(event.get('status'), str):
        return
    if kind == 'receipt' and (not isinstance(event.get('color'), str)
                              or type(event.get('quantity')) is not int
                              or type(event.get('calls')) is not int):
        return
    rec = records.setdefault(uid, {'time': datetime.now().strftime('%H:%M:%S')})
    if kind == 'status' and event['status'] == 'DUPLICATE':
        rec['duplicate'] = True
    elif kind == 'transcript':
        rec.setdefault(kind, event)
    else:
        rec[kind] = event
    if len(records) > 100:
        records.popitem(last=False)
    return uid


def describe(rec):
    raw = rec.get('transcript', {}).get('text', '')
    corrected = rec.get('normalized', {}).get('text')
    inferred = corrected is None
    text = normalize_spoken(raw) if inferred else corrected
    _, color, qty = local_intent(text)
    receipt = rec.get('receipt')
    if receipt:
        color, qty = receipt['color'], receipt['quantity']
    block, tint = COLORS.get(color, (color or '—', MUTED))
    command = f'{block} 블록  {qty}개' if qty is not None else '—'
    status = rec.get('status', {})
    code = status.get('status', 'WAIT' if rec else 'IDLE')
    return raw, text, inferred, command, tint, code


def label(text='', size=14, color=MUTED, weight=400):
    widget = W.QLabel(text)
    widget.setTextFormat(C.Qt.PlainText)
    widget.setStyleSheet(f'color:{color}; font-size:{size}px; font-weight:{weight};')
    return widget


def card(layout, title, weight):
    box = W.QFrame()
    box.setObjectName('card')
    layout.addWidget(box, weight)
    col = W.QVBoxLayout(box)
    col.setContentsMargins(20, 16, 20, 16)
    col.setSpacing(6)
    col.addWidget(label(title, 14, MUTED, 600))
    return col


class Monitor(W.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node, self.records = node, OrderedDict()
        self.last_level = 0
        self.selected = None
        self.setWindowTitle('스마트팩토리 · 음성 명령 모니터')
        self.resize(980, 695)
        self.setMinimumSize(800, 590)
        self.setStyleSheet("""
            QWidget {font-family:'Noto Sans CJK KR'; font-size:14px; color:#172d45;}
            QWidget#window {background:#f1f5f9;}
            QFrame#card {background:white; border:1px solid #dbe4ee; border-radius:14px;}
            QTableWidget {background:white; border:0; outline:0; selection-background-color:#e4efff;
                          selection-color:#153b70; alternate-background-color:#f7f9fc;}
            QHeaderView::section {background:#e9eff6; border:none; padding:7px; color:#536880;}
            QPushButton {background:white; border:1px solid #cdd9e7; border-radius:7px; padding:5px 12px;}
            QPushButton:hover {background:#dfebff;}
            QProgressBar {background:#dae3ed; border:0; border-radius:5px;}
            QProgressBar::chunk {background:#0caa8b; border-radius:5px;}
        """)
        self.setObjectName('window')
        root = W.QVBoxLayout(self)
        root.setContentsMargins(24, 19, 24, 18)
        root.setSpacing(13)
        header = W.QHBoxLayout()
        root.addLayout(header)
        header.addWidget(label('음성 명령 모니터', 25, '#132c47', 700))
        header.addStretch()
        self.links = label()
        header.addWidget(self.links)
        meter = W.QHBoxLayout()
        root.addLayout(meter)
        meter.addWidget(label('마이크 입력', 14, MUTED, 600))
        self.bar = W.QProgressBar()
        self.bar.setTextVisible(False)
        self.bar.setFixedHeight(10)
        self.bar.setRange(0, 60)
        meter.addWidget(self.bar, 1)
        self.db = label('신호 대기')
        self.db.setMinimumWidth(105)
        meter.addWidget(self.db)
        row = W.QHBoxLayout()
        row.setSpacing(14)
        root.addLayout(row)
        left = card(row, '음성 인식 원문', 6)
        self.raw = label('', 21, '#132c47', 600)
        self.norm_title = label()
        self.norm = label('', 18, '#1c549e', 600)
        left.addWidget(self.raw)
        left.addSpacing(6)
        left.addWidget(self.norm_title)
        left.addWidget(self.norm)
        left.addStretch()
        right = card(row, '블록 분류 요청', 4)
        self.command = label()
        self.receipt = label()
        self.status = label()
        self.reason = label()
        for widget in (self.command, self.receipt, self.status, self.reason):
            right.addWidget(widget)
        right.addStretch()
        for widget in (self.raw, self.norm, self.reason):
            widget.setWordWrap(True)
            widget.setMaximumHeight(68)
            widget.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Preferred)
        self.details = label('', 13)
        self.details.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        root.addWidget(self.details)
        actions = W.QHBoxLayout()
        root.addLayout(actions)
        actions.addWidget(label('최근 요청', 17, '#163452', 600))
        self.count = label()
        actions.addWidget(self.count)
        actions.addStretch()
        latest = W.QPushButton('최신 요청 보기')
        latest.clicked.connect(lambda: self.pick(None))
        actions.addWidget(latest)
        self.table = W.QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(['시각', '음성 인식 원문', '서버 수신', '처리 결과', '소요 시간'])
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(W.QAbstractItemView.SingleSelection)
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(37)
        self.table.horizontalHeader().setSectionResizeMode(1, W.QHeaderView.Stretch)
        for col, width in [(0, 97), (2, 155), (3, 155), (4, 105)]:
            self.table.setColumnWidth(col, width)
        self.table.cellClicked.connect(lambda row, _: self.pick(self.table.item(row, 0).data(C.Qt.UserRole)))
        root.addWidget(self.table, 1)
        root.addWidget(label('모의 관제  ·  접수 완료는 서버가 요청을 수락한 상태입니다. 실제 장비는 작동하지 않습니다.', 13))
        for kind, topic in TOPICS.items():
            node.create_subscription(String, topic, lambda msg, k=kind: self.receive(k, msg), 50)
        node.create_subscription(Float32, '/voice/level_dbfs', self.level, 1)
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.connections)
        self.timer.start(800)
        self.connections()
        self.refresh()

    def level(self, msg):
        if -120 <= msg.data <= 0:
            self.last_level = monotonic()
            self.bar.setValue(max(0, round(msg.data + 60)))
            self.db.setText(f'{msg.data:.0f} dBFS')

    def connections(self):
        names = self.node.get_node_names()
        def state(name):
            return {0: '미연결', 1: '연결'}.get(names.count(name), '중복')
        self.links.setText(f"음성 인식 {state('voice_stt')}   ·   명령 분석 {state('voice_trigger')}   ·   모의 서버 {state('mock_server')}")
        if monotonic() - self.last_level > 1.5:
            self.bar.setValue(0)
            self.db.setText('레벨 대기')

    def receive(self, kind, msg):
        try:
            uid = merge(self.records, kind, json.loads(msg.data))
        except (TypeError, KeyError, ValueError):
            return
        if uid:
            self.refresh()

    def pick(self, uid):
        self.selected = uid
        self.refresh()

    def refresh(self):
        if self.selected not in self.records:
            self.selected = None
        ids = list(reversed(self.records))
        current = self.selected or (ids[0] if ids else '')
        rec = self.records.get(current, {})
        raw, text, inferred, command, tint, code = describe(rec)
        receipt = rec.get('receipt')
        result = rec.get('status', {})
        self.raw.setText(raw[:100] or ('전사 원문 없음' if rec else '명령을 말씀해 주세요'))
        self.raw.setToolTip(raw)
        self.norm_title.setText('보정 문장' if not inferred or not rec else '보정 문장 · 화면 추정')
        self.norm.setText(text[:100] or '예시  ·  파랑 블록 하나 분류해 줘')
        self.norm.setToolTip(text)
        self.command.setText(command)
        self.command.setStyleSheet(f'font-size:23px;font-weight:700;color:{tint};')
        if receipt:
            info = f"서버 수신  {receipt['color']}  ·  {receipt['calls']}회"
        else:
            info = '문장 기준 추정  ·  수신 기록 없음' if command != '—' else '서버 수신 기록 없음'
        self.receipt.setText(info)
        tone = {'ACCEPTED': '#00795f', 'WAIT': '#2366b2', 'IDLE': MUTED}.get(code, '#a14b0d')
        self.status.setStyleSheet(f'font-size:17px;font-weight:600;color:{tone};')
        self.status.setText(STATES.get(code, code) + ('  ·  중복 무시' if rec.get('duplicate') else ''))
        self.reason.setText(str(result.get('reason', '')))
        self.details.setText(('선택한 요청' if self.selected else '최신 요청') + '   ' + (current or '—'))
        self.count.setText(f'  {len(ids)}건')
        self.table.setRowCount(len(ids))
        for row, uid in enumerate(ids):
            item = self.records[uid]
            original, _, _, cmd, _, state = describe(item)
            ms = item.get('status', {}).get('elapsed_ms')
            values = (item['time'], original or '—', cmd if 'receipt' in item else '—',
                      STATES.get(state, state), f'{ms} ms' if ms is not None else '—')
            for col, value in enumerate(values):
                cell = W.QTableWidgetItem(value)
                cell.setData(C.Qt.UserRole, uid)
                cell.setToolTip(value)
                cell.setTextAlignment(C.Qt.AlignVCenter | (C.Qt.AlignLeft if col == 1 else C.Qt.AlignHCenter))
                self.table.setItem(row, col, cell)
        if ids:
            self.table.selectRow(ids.index(current))


def main():
    app = W.QApplication([])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('voice_monitor')
    window = Monitor(node)
    pump = C.QTimer()
    pump.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0.0))
    pump.start(15)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: app.quit())
    window.show()
    try:
        app.exec_()
    finally:
        pump.stop()
        node.destroy_node()
        rclpy.try_shutdown()
