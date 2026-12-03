"""Bounded, non-blocking diagnostic trace writer for the trajectory runner."""
import csv
import json
import queue
import threading


class AsyncTrace:
    def __init__(self, path, fields, events=False, maxsize=8192):
        self.pending = queue.Queue(maxsize=maxsize)
        self.dropped = {'sample': 0, 'feedback': 0, 'event': 0}
        self.error = None
        self.path = path
        self.fields = fields
        self.events = events
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def put(self, kind, row):
        try:
            self.pending.put_nowait((kind, row))
        except queue.Full:
            self.dropped[kind] += 1

    def _write(self):
        try:
            from contextlib import ExitStack
            with ExitStack() as stack:
                sample = csv.writer(stack.enter_context(self.path.open('x', encoding='utf-8', newline='')))
                feedback = csv.writer(stack.enter_context(self.path.with_suffix('.feedback.csv').open('x', encoding='utf-8', newline='')))
                event = stack.enter_context(self.path.with_suffix('.j3_events.jsonl').open('x', encoding='utf-8')) if self.events else None
                sample.writerow(self.fields)
                feedback.writerow(['received_monotonic_s','boot_id','state_sequence','uptime_ms',
                    'ack_sequence','fault_code','enable_mask','j1_rad','j2_rad','j3_rad','rejected_command_total'])
                while not self.done.is_set() or not self.pending.empty():
                    try:
                        kind, row = self.pending.get(timeout=0.1)
                    except queue.Empty:
                        continue
                    if kind == 'sample': sample.writerow(row)
                    elif kind == 'feedback': feedback.writerow(row)
                    elif event is not None: event.write(json.dumps(row) + '\n')
        except Exception as exc:
            self.error = repr(exc)

    def close(self):
        self.done.set()
        self.thread.join(timeout=5.0)
