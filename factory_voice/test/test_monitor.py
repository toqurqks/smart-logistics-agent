from uuid import uuid4
from collections import OrderedDict

from factory_voice.monitor import merge, describe


def test_order_and_evidence():
    records = OrderedDict()
    uid = str(uuid4())
    merge(records, 'status', dict(request_id=uid, status='ACCEPTED'))
    merge(records, 'transcript', dict(utterance_id=uid, text='파랑 분류록 하나 분유해줘'))
    assert describe(records[uid])[2] and 'receipt' not in records[uid]
    merge(records, 'normalized', dict(request_id=uid, text='파랑 블록 하나 분류해 줘'))
    merge(records, 'receipt', dict(request_id=uid, color='BLUE', quantity=1, calls=1))
    merge(records, 'status', dict(request_id=uid, status='DUPLICATE'))
    raw, norm, inferred, command, _, code = describe(records[uid])
    assert raw != norm and not inferred
    assert code == 'ACCEPTED' and records[uid]['duplicate']
    assert command == '파랑 블록  1개'


def test_history_limit():
    records = OrderedDict()
    for _ in range(101):
        merge(records, 'transcript', dict(utterance_id=str(uuid4()), text='파랑 블록 분류해줘'))
    assert len(records) == 100
    assert describe(next(iter(records.values())))[3] == '—'
