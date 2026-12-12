"""Only an explicitly active, accepted trial action may forward motor commands."""
import time

from geometry_msgs.msg import Twist

GUARDED_VELOCITY_TOPIC = '/coverage/guarded_cmd_vel'


class MotorGate:
    """Authority for one motor publisher, called from the trial's single executor."""

    def __init__(self, publish):
        self._publish = publish
        self._opened_at = None

    def open(self):
        self._opened_at = time.time_ns()

    def close(self):
        self._opened_at = None
        self._publish(Twist())

    def receive(self, command, info):
        # Nav2 runs on the same host. Ignore samples written before this
        # action opened the gate, including DDS samples delivered late.
        if self._opened_at is not None and info['source_timestamp'] >= self._opened_at:
            self._publish(command)
