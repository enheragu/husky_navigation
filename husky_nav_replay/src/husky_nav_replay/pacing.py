"""Paced replay bookkeeping (no ROS): which published clouds FAST-LIO has not processed yet.

The streamed replay (rosbag play -> node -> FAST-LIO) runs open-loop: when the PC is busy a process stops for seconds, a
queue on the way overflows and ROS drops the oldest messages without a warning. The paced replay publishes a cloud only
while fewer than `window` clouds are pending, and publishes synchronously, so nothing can be dropped: a busy PC only
makes it slower.

A cloud with header stamp h (first column time) is settled once FAST-LIO publishes an /odometry/fastlio stamped
>= h + margin_s: FAST-LIO stamps its odometry with the scan END time (h + ~0.1 s at 10 Hz). A later odometry also
settles earlier clouds that FAST-LIO consumed without publishing (its first scan only builds the map).
"""
import threading
from collections import deque


class Pacer(object):
    def __init__(self, window=10, margin_s=0.05):
        if int(window) < 1:
            raise ValueError("window must be >= 1")
        self.window = int(window)
        self.margin = float(margin_s)
        self._pending = deque()
        self._cv = threading.Condition()
        self.last_ack = float("-inf")
        self.sent = 0
        self.acks = 0
        self.max_pending = 0

    def _settle(self):
        """Drop the settled clouds; returns how many are still pending (call with the lock held)."""
        while self._pending and self._pending[0] + self.margin <= self.last_ack:
            self._pending.popleft()
        return len(self._pending)

    def ack(self, odom_stamp_s):
        """An odometry of the consumer (thread-safe: called from the subscriber thread)."""
        with self._cv:
            self.acks += 1
            if odom_stamp_s > self.last_ack:
                self.last_ack = float(odom_stamp_s)
            self._settle()
            self._cv.notify_all()

    @property
    def pending(self):
        with self._cv:
            return self._settle()

    def on_sent(self, cloud_stamp_s):
        with self._cv:
            self._pending.append(float(cloud_stamp_s))
            self.sent += 1
            self.max_pending = max(self.max_pending, len(self._pending))

    def wait_slot(self, timeout_s):
        """Block until another cloud may be sent. False if the timeout passed first."""
        with self._cv:
            return self._cv.wait_for(lambda: self._settle() < self.window, timeout=timeout_s)

    def wait_idle(self, timeout_s):
        """Block until every sent cloud is settled. False if the timeout passed first."""
        with self._cv:
            return self._cv.wait_for(lambda: self._settle() == 0, timeout=timeout_s)
