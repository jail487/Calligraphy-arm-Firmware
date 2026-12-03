import csv
import json
import threading
from pathlib import Path

from asynchronous_trace import AsyncTrace


def test_trace_writes_all_streams_and_drains(tmp_path):
    path = tmp_path / 'run.csv'
    trace = AsyncTrace(path, ['value'], events=True)
    trace.put('sample', [42])
    trace.put('feedback', list(range(11)))
    trace.put('event', {'kind': 'test'})
    trace.close()
    assert not trace.thread.is_alive()
    assert trace.error is None
    assert list(csv.reader(path.open())) == [['value'], ['42']]
    assert json.loads(path.with_suffix('.j3_events.jsonl').read_text()) == {'kind': 'test'}
    assert not any(trace.dropped.values())


def test_full_queue_drops_diagnostics_without_blocking(monkeypatch, tmp_path):
    gate = threading.Event()
    original = AsyncTrace._write
    def slow_worker(self):
        gate.wait(2)
        original(self)
    monkeypatch.setattr(AsyncTrace, '_write', slow_worker)
    trace = AsyncTrace(tmp_path / 'run.csv', ['value'], maxsize=1)
    trace.put('sample', [1])
    trace.put('sample', [2])
    assert trace.dropped['sample'] == 1
    gate.set()
    trace.close()
    assert trace.error is None
