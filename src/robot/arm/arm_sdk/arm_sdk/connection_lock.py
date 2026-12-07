import fcntl
import hashlib
import os
from pathlib import Path


class ControllerLock:
    """Cooperative, same-host lock. Does not lock out Studio or another PC."""

    def __init__(self, address):
        key = hashlib.sha256(address.encode()).hexdigest()[:20]
        self.path = Path('/tmp') / f'arm-controller-{key}.lock'
        self.fd = os.open(self.path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(self.fd)
            self.fd = None
            raise RuntimeError(f'Another local driver owns {address}') from None

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
