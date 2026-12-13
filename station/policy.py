"""A bounded, advisory observation policy. The runtime has no robot driver."""
import hashlib
import hmac
import json
import math
import secrets
import time

ID = 'joint-drift-v1'
LINEAR = 'joint-classifier-v1'


def valid_model(model):
    if not isinstance(model, dict) or set(model) != {'format','name','labels','weights','bias'}:
        return False
    text = lambda x: isinstance(x, str) and 0 < len(x.strip()) <= 48 and x.isprintable()
    number = lambda x: type(x) in (int,float) and -10000 <= x <= 10000
    return (model['format'] == 'aethr.joint-classifier.rad.v1' and text(model['name'])
            and isinstance(model['labels'], list) and len(model['labels']) == 2
            and all(text(x) for x in model['labels']) and model['labels'][0] != model['labels'][1]
            and isinstance(model['weights'], list) and len(model['weights']) == 6
            and all(number(x) for x in model['weights']) and number(model['bias']))


def model_id(model):
    return hashlib.sha256(json.dumps(model, ensure_ascii=True, sort_keys=True,
                                    separators=(',', ':')).encode()).hexdigest()

CATALOG = {ID: {'name': 'Joint drift', 'version': '1.0.0', 'kind': 'Deterministic observer',
                'input': 'Six measured joint angles', 'output': 'Largest change from reference (°)'}}


def signed(key, purpose, payload):
    if not key:
        return None
    data = json.dumps([purpose, payload], sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    return {'body': payload, 'mac': hmac.new(key, data, hashlib.sha256).hexdigest()}


def verified(key, purpose, envelope):
    if not key or not isinstance(envelope, dict) or not isinstance(envelope.get('body'), dict):
        return None
    mac = envelope.get('mac')
    expected = signed(key, purpose, envelope['body'])['mac']
    if isinstance(mac, str) and mac.isascii() and hmac.compare_digest(mac, expected):
        return envelope['body']


class PolicyRuntime:
    def __init__(self, key=None, clock=time.monotonic):
        self.key = key
        self.clock = clock
        self.active = None
        self.last_action = None
        self.reference = None
        self.model = None
        self.result = None
        self.epoch = secrets.token_hex(12)
        self.revision = 0
        self.source = None
        self.ticket = ''
        self.deadline = 0
        self.samples = 0
        self.stamp = None

    def status(self):
        if self.clock() >= self.deadline:
            self.ticket = secrets.token_hex(12)
            self.deadline = self.clock() + 8
        return {'active': self.active, 'revision': self.revision, 'epoch': self.epoch,
                'ticket': self.ticket, 'last_action': self.last_action, 'model_name': self.model['name'] if self.model else None,
                'model_hash': model_id(self.model) if self.model else None, 'result': self.result, 'samples': self.samples}

    def observe(self, obs):
        if self.source != obs['session']:
            self.reference = None
            self.result = None
            self.samples = 0
            self.source = obs['session']
        cmd = verified(self.key, 'selection', obs.get('policy_command'))
        if (cmd and cmd.get('session') == self.source and cmd.get('epoch') == self.epoch
                and cmd.get('ticket') == self.ticket and self.clock() < self.deadline
                and cmd.get('revision') == self.revision and (cmd.get('active') in (None, ID) or
                    (cmd.get('active') == LINEAR and valid_model(cmd.get('model'))))):
            self.active = cmd['active']
            self.last_action = cmd.get('action')
            self.model = cmd.get('model') if self.active == LINEAR else None
            self.revision += 1
            self.deadline = 0
            self.reference = None
            self.samples = 0
        if self.active and obs.get("received_at") and obs["received_at"] == self.stamp and obs["fresh"] and self.samples:
            return self.status()
        self.result = None
        if self.active and obs['fresh'] and obs.get('position_rad') is not None:
            self.stamp = obs.get("received_at")
            pos = obs['position_rad']
            if self.model:
                score = self.model['bias'] + sum(w*x for w,x in zip(self.model['weights'], pos))
                self.result = {'label': self.model['labels'][int(score >= 0)], 'score': round(score,6)}
                self.samples += 1
                return self.status()
            if self.reference is None:
                self.reference = pos[:]
            delta = [abs(math.degrees(p-r)) for p,r in zip(pos, self.reference)]
            joint = max(range(6), key=delta.__getitem__)
            self.result = {'joint': joint+1, 'degrees': round(delta[joint], 4)}
            self.samples += 1
        return self.status()
