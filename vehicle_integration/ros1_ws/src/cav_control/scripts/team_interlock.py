"""Two wall-clock heartbeats in this run's private, same-host bridge directory."""
import os
from pathlib import Path
import time


class TeamInterlock:
    def __init__(self, side, directory):
        self.local = Path(directory) / side
        self.peer = Path(directory) / ('navigation-ready' if side == 'chassis-armed' else 'chassis-armed')
        self.last_write = None

    @classmethod
    def for_autodrive(cls, side):
        if os.environ.get('CAV_HYBRID_AUTO') == '1':
            return cls(side, os.environ['CAV_LINK_DIR'])
        return None

    def signal(self, enabled):
        now = time.monotonic()
        if enabled:
            if self.last_write is None or now - self.last_write >= .08:
                self.local.touch()
                self.last_write = now
        elif self.last_write is not None:
            self.local.unlink(missing_ok=True)
            self.last_write = None

    def peer_live(self):
        try:
            updated = self.peer.stat().st_mtime
            return 0 <= time.time() - updated <= .45
        except FileNotFoundError:
            return False
