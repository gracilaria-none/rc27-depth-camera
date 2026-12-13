"""Single-slot mailbox between ROS callbacks and the detector thread."""

from threading import Condition
from time import monotonic_ns


class LatestFrame:
    def __init__(self):
        self._ready = Condition()
        self._pending = None
        self._last_stamp = None
        self._closed = False
        self.overwritten = 0
        self.out_of_order = 0

    def put(self, stamp, value):
        with self._ready:
            if self._closed:
                return
            # Ignore duplicate and late pairs, but allow a recording/camera to restart.
            if self._last_stamp is not None and 0 <= self._last_stamp - stamp < 1_000_000_000:
                self.out_of_order += 1
                return
            self._last_stamp = stamp
            if self._pending is not None:
                self.overwritten += 1
            self._pending = (monotonic_ns(), stamp, value)
            self._ready.notify()

    def take(self):
        with self._ready:
            self._ready.wait_for(lambda: self._closed or self._pending is not None)
            item, self._pending = self._pending, None
            return item

    def close(self):
        with self._ready:
            self._closed = True
            self._pending = None
            self._ready.notify_all()
