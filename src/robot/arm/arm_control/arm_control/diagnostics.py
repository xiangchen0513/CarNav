"""Log transitions without flooding the control loop with heartbeat messages."""

import time


class TransitionLog:
    def __init__(self, logger, clock=time.monotonic):
        self.logger, self.clock = logger, clock
        self.previous = {}

    def emit(self, key, message, level='info', repeat_sec=None):
        now = self.clock()
        previous = self.previous.get(key)
        if previous and previous[:2] == (message, level):
            if repeat_sec is None or now - previous[2] < repeat_sec:
                return
        self.previous[key] = (message, level, now)
        # rclpy Humble binds severity to the call site; keep separate call sites.
        if level == 'warning':
            self.logger.warning(message)
        elif level == 'error':
            self.logger.error(message)
        else:
            self.logger.info(message)
