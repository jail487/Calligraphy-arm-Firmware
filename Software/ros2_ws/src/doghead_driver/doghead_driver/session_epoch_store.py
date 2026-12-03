"""Persist the last host arm epoch so a driver restart cannot reuse it."""
import json
import os
import tempfile


class SessionEpochStore:
    def __init__(self, path):
        self.path = os.path.abspath(os.path.expanduser(path))

    def last_epoch(self, boot_id):
        try:
            with open(self.path, 'r', encoding='utf-8') as f:
                record = json.load(f)
        except FileNotFoundError:
            return 0
        if (not isinstance(record, dict) or type(record.get('boot_id')) is not int or
                type(record.get('epoch')) is not int or not 1 <= record['epoch'] <= 0xFFFF or
                not 1 <= record['boot_id'] <= 0xFFFFFFFF):
            raise ValueError('Invalid saved session epoch')
        return record['epoch'] if record['boot_id'] == boot_id else 0

    def save(self, boot_id, epoch):
        if not 1 <= boot_id <= 0xFFFFFFFF or not 1 <= epoch <= 0xFFFF:
            raise ValueError('Invalid session epoch to save')
        directory = os.path.dirname(self.path)
        os.makedirs(directory, exist_ok=True)
        temp_path = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=directory,
                                             prefix='.doghead-session-', delete=False) as f:
                temp_path = f.name
                json.dump({'boot_id': boot_id, 'epoch': epoch}, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(temp_path, self.path)
            temp_path = None
        finally:
            if temp_path is not None and os.path.exists(temp_path):
                os.unlink(temp_path)
