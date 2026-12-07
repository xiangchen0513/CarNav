"""One serialized SDK enable attempt, with cancellation and compensating STOP."""

import threading
import time


class EnableCancelled(RuntimeError):
    pass


def check_cancelled(cancel):
    if cancel.is_set():
        raise EnableCancelled('Enable cancelled')


class EnableOperation:
    def __init__(self, backend, prepare_stop=False, feedback_timeout=.5, clock=time.monotonic):
        self.backend = backend
        self.prepare_stop = prepare_stop
        self.feedback_timeout = feedback_timeout
        self.clock = clock
        self.cancelled = threading.Event()
        self.done = threading.Event()
        self.lock = threading.Lock()
        self.result = None
        self.thread = threading.Thread(target=self._run, name='arm-enable', daemon=False)

    def start(self):
        self.thread.start()

    def cancel(self):
        """True means the worker owns the pending STOP; False means it has finished."""
        with self.lock:
            self.cancelled.set()
            return not self.done.is_set()

    def _run(self):
        error = None
        try:
            check_cancelled(self.cancelled)
            if self.prepare_stop:
                self._prepare_stopped_state()
            check_cancelled(self.cancelled)
            self.backend.enable(self.cancelled)
        except Exception as exc:
            error = str(exc)
        # Committing success and requesting cancellation are mutually exclusive.
        with self.lock:
            if error is None and not self.cancelled.is_set():
                self.result = dict(ready=True, error=None, stop_error=None)
                self.done.set()
                return
        stop_error = None
        try:
            # No later enable step can follow this STOP, even if a call returned late.
            self.backend.stop()
        except Exception as exc:
            stop_error = str(exc)
        with self.lock:
            self.result = dict(ready=False, error=error or 'Enable cancelled', stop_error=stop_error)
            self.done.set()

    def _prepare_stopped_state(self):
        # Only an explicit Enable request can enter here. State 5 is not treated
        # as ready: require a new, clean, stationary state-4 report after STOP.
        requested = self.clock()
        self.backend.stop()
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            check_cancelled(self.cancelled)
            state = self.backend.snapshot()
            age = self.clock() - state['received']
            if not state['connected'] or not 0 <= age <= self.feedback_timeout:
                raise RuntimeError('STOP preparation feedback disconnected or stale')
            if state['error'] or state['queued'] or state['state'] not in (4, 5):
                raise RuntimeError(
                    f'STOP preparation rejected: state={state["state"]}, '
                    f'error={state["error"]}, queued={state["queued"]}')
            if state['received'] >= requested and state['state'] == 4 and state['stationary']:
                return
            self.cancelled.wait(.01)
        raise TimeoutError('STOP preparation failed: no fresh stationary state=4; Enable not executed')

    def join(self):
        self.thread.join()
