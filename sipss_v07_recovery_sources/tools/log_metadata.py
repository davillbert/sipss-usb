"""Host-clock metadata for offline laboratory logs; not a board RTC."""
from datetime import datetime
from pathlib import Path
import hashlib
import json

FIELDS = ('recording_started_at_pc', 'recording_stopped_at_pc', 'downloaded_at_pc')

def now_iso():
    return datetime.now().astimezone().isoformat(timespec='milliseconds')

def clean_metadata(meta=None):
    out = {k: '' for k in FIELDS}
    for k in FIELDS:
        value = (meta or {}).get(k) or ''
        if value:
            dt = datetime.fromisoformat(value)
            if dt.utcoffset() is None:
                raise ValueError(f'{k}: timezone required')
            out[k] = dt.isoformat(timespec='milliseconds')
    return out

def sidecar(path):
    return Path(str(path) + '.meta.json')

def save_binary_metadata(path, data, meta):
    payload = {'schema': 1, 'sha256': hashlib.sha256(data).hexdigest(),
               'clock': 'PC; successful start/stop acknowledgements and completed read',
               **clean_metadata(meta)}
    sidecar(path).write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding='utf-8')

def read_binary_metadata(path, data):
    f = sidecar(path)
    if not f.exists():
        return clean_metadata()
    obj = json.loads(f.read_text(encoding='utf-8'))
    if obj.get('sha256') != hashlib.sha256(data).hexdigest():
        raise ValueError('BIN metadata does not match journal SHA256')
    return clean_metadata(obj)
