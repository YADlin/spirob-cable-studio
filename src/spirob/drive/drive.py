"""Verified RMCS-2303 register protocol plus an explicit offline simulator.

One worker owns one drive. No auto-resume after communication failure.
"""
import math
import time
from .model import COUNTS_PER_REV, MAX_MOTOR_RPM, Rejected, signed_count

CONTROL, ACCEL, SPEED = 2, 12, 14
# A garbled reply (8 Dec 2026, ID 5: b'0\xff' inside a register-22 reply) used to end the whole
# session, and so did a damaged reply to the move command (12 Dec 2026, ID 5, write 18). Reads have
# no side effect and every write is an absolute value, so both are sent again after a damaged reply.
# Silence, a closed port and exception replies from the drive are not retried.
READ_RETRIES = 2
WRITE_RETRIES = 2
DISABLE, HOLD = 0x0700, 0x0701
POSITION_DISABLED, POSITION_ENABLED = 0x0200, 0x0201


class DriveFault(RuntimeError):
    pass


def _garbled(exc, client=None):
    """A reply that arrived but could not be parsed (corrupt bytes), as opposed to silence
    or a closed port, which are not retried."""
    from pymodbus.exceptions import ConnectionException, ModbusIOException
    if isinstance(exc, ConnectionException):
        return False
    if type(exc).__name__ == 'SerialDeadlineError':
        # A damaged frame never parses, so it also ends at the deadline; bytes did arrive.
        # BoundedSerialClient.last_io records them; anything without that record is silence.
        io = getattr(client, 'last_io', None)
        return isinstance(io, dict) and io.get('rx_bytes', 0) > 0
    return isinstance(exc, (ValueError, IndexError, KeyError, UnicodeDecodeError, ModbusIOException))


def validate_rpm(rpm):
    if type(rpm) is not int or not 1 <= rpm <= MAX_MOTOR_RPM:
        raise Rejected(f"Motor RPM must be an integer from 1 to {MAX_MOTOR_RPM}")


class SerialDrive:
    demo = False

    def __init__(self, settings, journal, client=None):
        from pymodbus import FramerType
        from .transport import BoundedSerialClient
        self.settings, self.journal = settings, journal
        self.owns_client = client is None
        self.client = client if client is not None else BoundedSerialClient(
            port=settings.port, framer=FramerType.ASCII, baudrate=9600,
            bytesize=8, parity="N", stopbits=1, timeout=0.3, retries=0)

    def open(self):
        if not self.client.connected and not self.client.connect():
            raise DriveFault(f"Cannot open {self.settings.port}; see terminal for the USB/OS error")

    def close(self):
        if self.owns_client:
            self.client.close()

    def read(self, address):
        for attempt in range(READ_RETRIES + 1):
            # Prevent PyModbus silently reopening after a known disconnect.
            if not self.client.connected:
                raise DriveFault("Serial port disconnected")
            try:
                r = self.client.read_holding_registers(address=address, count=1,
                                                     device_id=self.settings.device_id)
            except Exception as exc:
                if attempt < READ_RETRIES and _garbled(exc, self.client):
                    self._note_retry(address, attempt, exc)
                    continue
                raise DriveFault(f"ID {self.settings.device_id} on {self.settings.port}, read {address}"
                                 f"{f' (attempt {attempt + 1})' if attempt else ''}: {exc}") from exc
            if r is not None and not r.isError() and len(r.registers) == 1:
                return r.registers[0]
            if r is not None and r.isError():      # the drive answered with an exception: not transient
                raise DriveFault(f"ID {self.settings.device_id}: invalid read at {address}: {r}")
            if attempt < READ_RETRIES:              # empty or wrong-length reply: read again
                self._note_retry(address, attempt, f'malformed reply {r}')
                continue
            raise DriveFault(f"ID {self.settings.device_id}: invalid read at {address}: {r}")

    def _note_retry(self, address, attempt, error):
        try:
            self.journal.event("read_retry", address=address, attempt=attempt + 1, error=str(error)[:200])
        except Exception:
            pass                                   # logging must never stop feedback

    def write(self, address, value, emergency=False):
        if not self.client.connected:
            raise DriveFault("Serial port disconnected; command not sent")
        def record(event, **data):
            try:
                self.journal.event(event, address=address, value=value, **data)
            except Exception:
                if not emergency:
                    raise
        record("write_requested")
        for attempt in range(WRITE_RETRIES + 1):
            if not self.client.connected:
                raise DriveFault("Serial port disconnected; command not sent")
            r = failure = None
            try:
                r = self.client.write_register(address=address, value=value,
                                              device_id=self.settings.device_id)
            except Exception as exc:
                failure = exc
            if failure is None and r is not None and not r.isError() \
                    and r.address == address and r.registers == [value]:
                break
            if failure is not None:
                retry = _garbled(failure, self.client)
            else:
                retry = r is None or not r.isError()   # wrong echo; an exception reply is final
            if not retry or attempt == WRITE_RETRIES:
                again = f' (attempt {attempt + 1})' if attempt else ''
                if failure is not None:
                    raise DriveFault(f"ID {self.settings.device_id} on {self.settings.port}, "
                                     f"write {address}{again}: {failure}") from failure
                raise DriveFault(f"ID {self.settings.device_id}: write not acknowledged at {address}{again}: {r}")
            try:                                       # logging must never stop the resend
                record("write_retry", attempt=attempt + 1, error=str(failure or r)[:200])
            except Exception:
                pass
        record("write_acknowledged")

    def position(self):
        # High/low/high minimizes split-word rollover errors. Atomic snapshots
        # are undocumented by the manufacturer; no stale value is substituted.
        for _ in range(2):
            h1, low, h2 = self.read(22), self.read(20), self.read(22)
            if h1 == h2:
                value = (h2 << 16) | low
                return value - (1 << 32) if value & 0x80000000 else value
        raise DriveFault("Inconsistent position words")

    def target(self, count, cancelled=lambda: False):
        return self.stage_target(count, cancelled) and self.commit_target(count, cancelled)

    def stage_target(self, count, cancelled=lambda: False):
        """Write only the low word; RMCS-2303 commits on the high-word write."""
        signed_count(count)
        self._staged_target = None
        if cancelled():
            return False
        self.write(16, count & 0xFFFF)
        self._staged_target = count
        return not cancelled()

    def commit_target(self, count, cancelled=lambda: False):
        signed_count(count)
        if cancelled():
            self._staged_target = None
            return False
        if getattr(self, '_staged_target', None) != count:
            raise DriveFault('Target must be staged before commit')
        try:
            self.write(18, (count & 0xFFFFFFFF) >> 16)
        finally:
            self._staged_target = None
        return True

    def disable(self):
        self.write(CONTROL, DISABLE, emergency=True)

    def hold(self):
        self.write(CONTROL, HOLD, emergency=True)

    def configure(self):
        if self.read(10) != 334:
            raise DriveFault("LPR is not 334. Check motor/configuration")
        self.write(CONTROL, POSITION_DISABLED)
        self.write(ACCEL, self.settings.acceleration_raw)
        self.write(SPEED, self.settings.motor_rpm)
        if self.read(ACCEL) != self.settings.acceleration_raw or self.read(SPEED) != self.settings.motor_rpm:
            raise DriveFault("Speed/acceleration readback mismatch")

    def enable(self):
        self.write(CONTROL, POSITION_ENABLED)

    def set_speed(self, rpm, cancelled=lambda: False):
        validate_rpm(rpm)
        if cancelled():
            return False
        self.write(SPEED, rpm)
        if self.read(SPEED) != rpm:
            raise DriveFault("Speed readback mismatch; new target not sent")
        return not cancelled()


class DemoDrive:
    """Constant-speed simulated encoder, not a motor or cable dynamics model."""
    demo = True

    def __init__(self, settings, journal):
        self.settings, self.journal = settings, journal
        # More than two turns deliberately proves that positions are not wrapped.
        self.count = float(COUNTS_PER_REV * 2 + 12345)
        self.goal = self.count
        self.enabled = False
        self.last = time.monotonic()
        self.failed = False
        self.motor_rpm = settings.motor_rpm

    def open(self):
        pass

    def close(self):
        self.enabled = False

    def configure(self):
        self.motor_rpm = self.settings.motor_rpm

    def set_speed(self, rpm, cancelled=lambda: False):
        validate_rpm(rpm)
        if cancelled():
            return False
        self.position()  # Integrate elapsed time using the previous speed.
        self.motor_rpm = rpm
        self.journal.event("demo_speed", motor_rpm=rpm)
        return not cancelled()

    def position(self):
        if self.failed:
            raise DriveFault("Injected demo communication loss")
        now = time.monotonic()
        if self.enabled:
            step = self.settings.speed_for_rpm(self.motor_rpm) / self.settings.mm_per_count * (now - self.last)
            delta = self.goal - self.count
            self.count += math.copysign(min(abs(delta), step), delta)
        self.last = now
        return round(self.count)

    def target(self, count, cancelled=lambda: False):
        return self.stage_target(count, cancelled) and self.commit_target(count, cancelled)

    def stage_target(self, count, cancelled=lambda: False):
        signed_count(count)
        self._staged_target = None
        if cancelled():
            return False
        self._staged_target = count
        return True

    def commit_target(self, count, cancelled=lambda: False):
        if cancelled():
            self._staged_target = None
            return False
        if getattr(self, '_staged_target', None) != count:
            raise DriveFault('Target must be staged before commit')
        self.position()
        self.goal = float(count)
        self._staged_target = None
        self.journal.event("demo_target", count=count)
        return True

    def enable(self):
        self.enabled = True

    def disable(self):
        self.position()
        self.enabled = False

    def hold(self):
        self.goal = self.position()
        self.enabled = True
