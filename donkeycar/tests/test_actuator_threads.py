"""
Threaded PWMSteering and PWMThrottle sharing one I2C bus must both get to
write.  On real hardware they share a PCA9685 behind ExplicitBusI2C, whose
try_lock() is non-blocking; the CircuitPython drivers spin on it.  When the
update() loops rewrote the pulse without pausing, one thread starved the
other and the throttle never left its zero pulse.  No hardware is needed:
the fake bus below reproduces the same locking pattern.
"""
import threading
import time

import pytest

from donkeycar.parts import actuator
from donkeycar.parts.actuator import PWMSteering, PWMThrottle


class FakeSharedBus:
    """Mimics ExplicitBusI2C + adafruit_bus_device: spin on a non-blocking
    lock, hold it during a transfer that releases the GIL, then unlock."""

    def __init__(self):
        self._lock = threading.Lock()

    def transfer(self):
        while not self._lock.acquire(blocking=False):
            time.sleep(0)
        try:
            time.sleep(0.0002)  # the ioctl write releases the GIL
        finally:
            self._lock.release()


class FakeController:
    def __init__(self, bus):
        self.bus = bus
        self.writes = 0
        self.last_pulse = None

    def set_pulse(self, pulse):
        self.bus.transfer()
        self.writes += 1
        self.last_pulse = pulse


@pytest.fixture
def no_esc_init_delay(monkeypatch):
    # PWMThrottle sleeps 1 s after arming the ESC; not needed here
    monkeypatch.setattr(actuator.time, "sleep",
                        _sleep_except_long(actuator.time.sleep))


def _sleep_except_long(real_sleep):
    def sleep(seconds):
        real_sleep(0 if seconds >= 1 else seconds)
    return sleep


def test_steering_and_throttle_threads_both_write(no_esc_init_delay):
    bus = FakeSharedBus()
    steering_ctl = FakeController(bus)
    throttle_ctl = FakeController(bus)
    steering = PWMSteering(steering_ctl, left_pulse=550, right_pulse=290)
    throttle = PWMThrottle(throttle_ctl, max_pulse=450, zero_pulse=370,
                           min_pulse=300)
    init_writes = throttle_ctl.writes  # ESC arming sequence

    threads = [threading.Thread(target=steering.update, daemon=True),
               threading.Thread(target=throttle.update, daemon=True)]
    for t in threads:
        t.start()
    steering.run_threaded(0.5)
    throttle.run_threaded(0.3)
    time.sleep(0.5)
    steering.running = False
    throttle.running = False
    for t in threads:
        t.join(timeout=2)

    assert steering_ctl.writes > 10
    assert throttle_ctl.writes - init_writes > 10, \
        "throttle thread was starved and never wrote its pulse"
    assert throttle_ctl.last_pulse == 394
    assert steering_ctl.last_pulse == 355


def test_update_loop_does_not_spin(no_esc_init_delay):
    ctl = FakeController(FakeSharedBus())
    steering = PWMSteering(ctl, left_pulse=550, right_pulse=290)
    t = threading.Thread(target=steering.update, daemon=True)
    t.start()
    time.sleep(0.2)
    steering.running = False
    t.join(timeout=2)
    # one write per ACTUATOR_UPDATE_PERIOD at most (plus transfer time)
    assert ctl.writes <= 0.2 / actuator.ACTUATOR_UPDATE_PERIOD + 5
