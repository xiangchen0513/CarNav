"""Bounded receive-only handoff; no Tk access and no command publishing."""

from collections import deque
import math
import threading
import time


class StatusInbox:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.latest = (None, 0.0)
        self.events = deque(maxlen=128)
        self.signature = None
        self.dropped = 0

    def put(self, value):
        now = self.clock()
        if not isinstance(value, dict):
            return False
        stamp = value.get('sent_at')
        if type(stamp) not in (int, float) or not math.isfinite(stamp) or not 0 <= now-stamp <= .5:
            return False
        if not isinstance(value.get('limits'), dict) or 'owner' not in value or 'enabled' not in value:
            return False
        feedback = value.get('feedback') or {}
        if not isinstance(feedback, dict):
            return False
        signature = tuple(value.get(key) for key in (
            'owner', 'enabled', 'enabling', 'stop_pending', 'stop_ok', 'message')) + tuple(
            feedback.get(key) for key in ('connected', 'error', 'warning', 'state', 'mode'))
        with self.lock:
            if self.latest[0] is not None and stamp < self.latest[0]['sent_at']:
                return False
            # Decoded messages are immutable after publication to the inbox.
            self.latest = (value, now)
            if signature != self.signature:
                if len(self.events) == self.events.maxlen:
                    self.dropped += 1
                self.events.append(value)
                self.signature = signature
        return True

    def take(self):
        with self.lock:
            latest, events, dropped = self.latest, list(self.events), self.dropped
            self.events.clear()
            self.dropped = 0
        return latest, events, dropped
