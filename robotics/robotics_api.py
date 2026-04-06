"""
robotics_api.py
===============

Python API for an STM32F429 robotics controller communicating over UART
using the URP (UART Robotics Protocol) binary framing layer.

Peripherals exposed
-------------------
  IMU        -- MPU-6050 6-axis IMU (accelerometer + gyroscope + temperature)
  LightSensor -- LM393 comparator-based digital light/line sensor
  Motor      -- Stepper motor axes (A4988 / DRV8825 driver, up to 4 axes)

Construction
------------
Production code (real serial port)::

    with RoboticsAPI.from_serial("COM3") as api:
        data = api.imu.read()

Testing (injected mock transport)::

    transport = MockTransport()
    api = RoboticsAPI(transport)

The two paths are kept completely separate via named constructors.
RoboticsAPI.__init__ always requires a concrete transport object —
there is no conditional logic and no optional-port workaround.

Design notes
------------
- Every write command blocks for a firmware ACK before returning, so
  the caller always knows whether the firmware applied the command.
- Streaming uses non-blocking callbacks invoked from the reader thread;
  keep callbacks short and non-blocking.
- All public methods return None on timeout, never raise. Callers
  should treat a None return as a signal to retry or abort.
- Motor responses are keyed by (MsgType, motor_id) so that four
  simultaneous axes never cross-resolve each other's pending requests.
"""

import threading
import time
import logging
from dataclasses import dataclass
from typing import Optional, Callable

from .frame_codec import Frame, FrameCodec
from .protocol import (
    MsgType, GyroFS, AccelFS, DLPF, Direction,
    LightState, MotorStateCode, ResultCode,
)

log = logging.getLogger(__name__)


# =============================================================================
# Response data classes
# =============================================================================

@dataclass
class IMUData:
    accel_x: float   # m/s²
    accel_y: float
    accel_z: float
    gyro_x:  float   # °/s
    gyro_y:  float
    gyro_z:  float
    temp_c:  float


@dataclass
class AccelData:
    x: float
    y: float
    z: float


@dataclass
class GyroData:
    x: float
    y: float
    z: float


@dataclass
class SelfTestResult:
    passed:  bool
    accel_x: bool
    accel_y: bool
    accel_z: bool
    gyro_x:  bool
    gyro_y:  bool
    gyro_z:  bool


@dataclass
class MotorState:
    motor_id:      int
    state:         MotorStateCode
    position:      int   # absolute microsteps from home
    steps_per_sec: int


@dataclass
class ConfigAck:
    cmd_type:    int
    result_code: ResultCode


@dataclass
class MotorAck:
    result_code: ResultCode


# =============================================================================
# Internal plumbing
# =============================================================================

class _PendingRequest:
    """
    Pairs a command send with its expected response type.

    The calling thread registers a pending request, sends the command,
    then blocks on wait(). The reader thread (or MockTransport.inject()
    in tests) calls resolve() when the matching response arrives.
    """

    def __init__(self, expected_response: MsgType,
                 timeout: float = 2.0):
        self._event  = threading.Event()
        self._result = None
        self.expected_response = expected_response
        self.timeout = timeout

    def resolve(self, value) -> None:
        self._result = value
        self._event.set()

    def wait(self) -> Optional[object]:
        if self._event.wait(timeout=self.timeout):
            return self._result
        return None


class _PendingRegistry:
    """
    Thread-safe map of currently outstanding requests.

    Keys are either a MsgType (for IMU / light / global responses) or
    a (MsgType, motor_id) tuple (for motor responses), which ensures
    that simultaneous commands to different motor axes never
    cross-resolve each other's pending requests.
    """

    def __init__(self):
        self._pending: dict = {}
        self._lock = threading.Lock()

    def register(self, key, req: _PendingRequest) -> None:
        with self._lock:
            self._pending[key] = req

    def resolve(self, key, value) -> bool:
        with self._lock:
            req = self._pending.pop(key, None)
        if req:
            req.resolve(value)
            return True
        return False


class _SeqGen:
    """Thread-safe 8-bit wrapping sequence number generator."""

    def __init__(self):
        self._seq  = 0
        self._lock = threading.Lock()

    def next(self) -> int:
        with self._lock:
            s = self._seq
            self._seq = (self._seq + 1) & 0xFF
            return s


# =============================================================================
# IMU proxy  (MPU-6050)
# =============================================================================

class IMU:
    """
    Full bidirectional access to the MPU-6050 via the STM32.

    Every write command blocks for an RSP_IMU_CONFIG_ACK before
    returning, so the caller always knows whether the firmware applied
    the configuration.

    Streaming uses non-blocking callbacks registered via
    start_stream(), on_accel(), on_gyro(), or on_temp().
    Callbacks are invoked from the reader thread — keep them short.
    """

    def __init__(self, transport, seq: _SeqGen,
                 pending: _PendingRegistry):
        self._t       = transport
        self._seq     = seq
        self._pending = pending

        self._cb_data:  Optional[Callable[[IMUData], None]]   = None
        self._cb_accel: Optional[Callable[[AccelData], None]] = None
        self._cb_gyro:  Optional[Callable[[GyroData], None]]  = None
        self._cb_temp:  Optional[Callable[[float], None]]     = None

        transport.register_handler(MsgType.RSP_IMU_DATA,            self._on_data)
        transport.register_handler(MsgType.RSP_IMU_ACCEL,           self._on_accel)
        transport.register_handler(MsgType.RSP_IMU_GYRO,            self._on_gyro)
        transport.register_handler(MsgType.RSP_IMU_TEMP,            self._on_temp)
        transport.register_handler(MsgType.RSP_IMU_CONFIG_ACK,      self._on_config_ack)
        transport.register_handler(MsgType.RSP_IMU_SELF_TEST_RESULT, self._on_self_test)
        transport.register_handler(MsgType.RSP_IMU_WHO_AM_I,        self._on_who_am_i)

    # -- Reads ------------------------------------------------------------------

    def read(self, timeout: float = 1.0) -> Optional[IMUData]:
        """Request one full sample (all six axes + temperature)."""
        req = _PendingRequest(MsgType.RSP_IMU_DATA, timeout)
        self._pending.register(MsgType.RSP_IMU_DATA, req)
        self._t.send(MsgType.CMD_IMU_READ, self._seq.next())
        return req.wait()

    def read_accel(self, timeout: float = 1.0) -> Optional[AccelData]:
        """Request accelerometer axes only (fewer registers, faster)."""
        req = _PendingRequest(MsgType.RSP_IMU_ACCEL, timeout)
        self._pending.register(MsgType.RSP_IMU_ACCEL, req)
        self._t.send(MsgType.CMD_IMU_READ_ACCEL, self._seq.next())
        return req.wait()

    def read_gyro(self, timeout: float = 1.0) -> Optional[GyroData]:
        """Request gyroscope axes only."""
        req = _PendingRequest(MsgType.RSP_IMU_GYRO, timeout)
        self._pending.register(MsgType.RSP_IMU_GYRO, req)
        self._t.send(MsgType.CMD_IMU_READ_GYRO, self._seq.next())
        return req.wait()

    def read_temp(self, timeout: float = 1.0) -> Optional[float]:
        """Request die temperature in °C only."""
        req = _PendingRequest(MsgType.RSP_IMU_TEMP, timeout)
        self._pending.register(MsgType.RSP_IMU_TEMP, req)
        self._t.send(MsgType.CMD_IMU_READ_TEMP, self._seq.next())
        return req.wait()

    def who_am_i(self, timeout: float = 1.0) -> Optional[int]:
        """Read WHO_AM_I register. Expected value: 0x68."""
        req = _PendingRequest(MsgType.RSP_IMU_WHO_AM_I, timeout)
        self._pending.register(MsgType.RSP_IMU_WHO_AM_I, req)
        self._t.send(MsgType.CMD_IMU_WHO_AM_I, self._seq.next())
        return req.wait()

    def self_test(self, timeout: float = 5.0) -> Optional[SelfTestResult]:
        """
        Run hardware self-test on all six axes.
        Blocks up to timeout seconds (test takes ~250 ms on device).
        Returns SelfTestResult with per-axis pass/fail flags.
        """
        req = _PendingRequest(MsgType.RSP_IMU_SELF_TEST_RESULT, timeout)
        self._pending.register(MsgType.RSP_IMU_SELF_TEST_RESULT, req)
        self._t.send(MsgType.CMD_IMU_SELF_TEST, self._seq.next())
        return req.wait()

    # -- Writes -----------------------------------------------------------------

    def _config_write(self, cmd: MsgType, timeout: float,
                      *fields) -> Optional[ConfigAck]:
        """Common path for all configuration writes."""
        req = _PendingRequest(MsgType.RSP_IMU_CONFIG_ACK, timeout)
        self._pending.register(MsgType.RSP_IMU_CONFIG_ACK, req)
        self._t.send(cmd, self._seq.next(), *fields)
        return req.wait()

    def set_gyro_fs(self, fs: GyroFS,
                    timeout: float = 1.0) -> Optional[ConfigAck]:
        """
        Set gyroscope full-scale range.
        FS_250 = ±250 °/s, FS_500 = ±500 °/s,
        FS_1000 = ±1000 °/s, FS_2000 = ±2000 °/s.
        Blocks for firmware ACK.
        """
        return self._config_write(
            MsgType.CMD_IMU_SET_GYRO_FS, timeout, int(fs))

    def set_accel_fs(self, fs: AccelFS,
                     timeout: float = 1.0) -> Optional[ConfigAck]:
        """
        Set accelerometer full-scale range.
        FS_2G = ±2g, FS_4G = ±4g, FS_8G = ±8g, FS_16G = ±16g.
        Blocks for firmware ACK.
        """
        return self._config_write(
            MsgType.CMD_IMU_SET_ACCEL_FS, timeout, int(fs))

    def set_dlpf(self, dlpf: DLPF,
                 timeout: float = 1.0) -> Optional[ConfigAck]:
        """
        Set digital low-pass filter bandwidth.
        Lower bandwidth reduces noise but increases latency.
        Blocks for firmware ACK.
        """
        return self._config_write(
            MsgType.CMD_IMU_SET_DLPF, timeout, int(dlpf))

    def set_sample_rate_div(self, div: int,
                            timeout: float = 1.0) -> Optional[ConfigAck]:
        """
        Set sample rate divider (0–255).
        Effective rate = 1000 Hz / (1 + div).
        Raises ValueError immediately if div is out of range.
        Blocks for firmware ACK.
        """
        if not 0 <= div <= 255:
            raise ValueError("div must be 0–255")
        return self._config_write(
            MsgType.CMD_IMU_SET_SAMPLE_DIV, timeout, div)

    def sleep(self, timeout: float = 1.0) -> Optional[ConfigAck]:
        """Put IMU into low-power sleep mode. Blocks for ACK."""
        return self._config_write(MsgType.CMD_IMU_SLEEP, timeout)

    def wake(self, timeout: float = 1.0) -> Optional[ConfigAck]:
        """Wake IMU from sleep mode. Blocks for ACK."""
        return self._config_write(MsgType.CMD_IMU_WAKE, timeout)

    # -- Streaming --------------------------------------------------------------

    def start_stream(self, rate_hz: int,
                     callback: Callable[[IMUData], None]) -> None:
        """
        Request continuous full IMU samples at rate_hz.
        callback(data) is called from the reader thread on every sample.
        Keep it non-blocking.
        """
        self._cb_data = callback
        self._t.send(MsgType.CMD_IMU_STREAM_START,
                     self._seq.next(), rate_hz)

    def stop_stream(self) -> None:
        """Stop streaming and clear the data callback."""
        self._cb_data = None
        self._t.send(MsgType.CMD_IMU_STREAM_STOP, self._seq.next())

    def on_accel(self, callback: Callable[[AccelData], None]) -> None:
        """Register callback for streamed accel-only frames."""
        self._cb_accel = callback

    def on_gyro(self, callback: Callable[[GyroData], None]) -> None:
        """Register callback for streamed gyro-only frames."""
        self._cb_gyro = callback

    def on_temp(self, callback: Callable[[float], None]) -> None:
        """Register callback for streamed temperature frames."""
        self._cb_temp = callback

    # -- Frame handlers (called from reader thread) ----------------------------

    def _on_data(self, frame: Frame) -> None:
        ax, ay, az, gx, gy, gz, tc = FrameCodec.unpack(frame)
        d = IMUData(ax, ay, az, gx, gy, gz, tc)
        self._pending.resolve(MsgType.RSP_IMU_DATA, d)
        if self._cb_data:
            self._cb_data(d)

    def _on_accel(self, frame: Frame) -> None:
        x, y, z = FrameCodec.unpack(frame)
        d = AccelData(x, y, z)
        self._pending.resolve(MsgType.RSP_IMU_ACCEL, d)
        if self._cb_accel:
            self._cb_accel(d)

    def _on_gyro(self, frame: Frame) -> None:
        x, y, z = FrameCodec.unpack(frame)
        d = GyroData(x, y, z)
        self._pending.resolve(MsgType.RSP_IMU_GYRO, d)
        if self._cb_gyro:
            self._cb_gyro(d)

    def _on_temp(self, frame: Frame) -> None:
        (tc,) = FrameCodec.unpack(frame)
        self._pending.resolve(MsgType.RSP_IMU_TEMP, tc)
        if self._cb_temp:
            self._cb_temp(tc)

    def _on_config_ack(self, frame: Frame) -> None:
        cmd_type, result = FrameCodec.unpack(frame)
        ack = ConfigAck(cmd_type, ResultCode(result))
        self._pending.resolve(MsgType.RSP_IMU_CONFIG_ACK, ack)

    def _on_self_test(self, frame: Frame) -> None:
        passed, ax, ay, az, gx, gy, gz = FrameCodec.unpack(frame)
        result = SelfTestResult(
            bool(passed),
            bool(ax), bool(ay), bool(az),
            bool(gx), bool(gy), bool(gz),
        )
        self._pending.resolve(MsgType.RSP_IMU_SELF_TEST_RESULT, result)

    def _on_who_am_i(self, frame: Frame) -> None:
        (device_id,) = FrameCodec.unpack(frame)
        self._pending.resolve(MsgType.RSP_IMU_WHO_AM_I, device_id)


# =============================================================================
# Light sensor proxy  (LM393)
# =============================================================================

class LightSensor:
    """
    Full bidirectional access to the LM393 DO pin via the STM32.

    The LM393 is a comparator with a single digital output:
      DO = LOW  → ambient light is ABOVE the threshold (bright)
      DO = HIGH → ambient light is BELOW the threshold (dark)
                  (open-collector output pulled HIGH when dark)

    read_state()         -- actively poll the DO GPIO
    enable_interrupt()   -- arm the STM32 EXTI line; blocks for ACK
    disable_interrupt()  -- disarm the EXTI line; blocks for ACK
    on_threshold()       -- register callback for unsolicited events
    wait_event()         -- block until next threshold crossing
    """

    def __init__(self, transport, seq: _SeqGen,
                 pending: _PendingRegistry):
        self._t            = transport
        self._seq          = seq
        self._pending      = pending
        self._threshold_cb: Optional[Callable[[LightState], None]] = None
        self._last_state:   Optional[LightState] = None
        self._event        = threading.Event()

        transport.register_handler(MsgType.RSP_LIGHT_STATE, self._on_state)
        transport.register_handler(MsgType.RSP_LIGHT_EVENT, self._on_event)
        transport.register_handler(MsgType.RSP_ACK,         self._on_ack)

    # -- Reads ------------------------------------------------------------------

    def read_state(self, timeout: float = 1.0) -> Optional[LightState]:
        """
        Poll the current DO pin state.
        Returns LightState.ABOVE_THRESHOLD or BELOW_THRESHOLD,
        or None on timeout.
        """
        req = _PendingRequest(MsgType.RSP_LIGHT_STATE, timeout)
        self._pending.register(MsgType.RSP_LIGHT_STATE, req)
        self._t.send(MsgType.CMD_LIGHT_READ_STATE, self._seq.next())
        return req.wait()

    def wait_event(self, timeout: float = 30.0) -> Optional[LightState]:
        """
        Block until the next threshold crossing event arrives.
        Returns the new LightState, or None on timeout.
        """
        self._event.clear()
        if self._event.wait(timeout=timeout):
            return self._last_state
        return None

    @property
    def last_state(self) -> Optional[LightState]:
        """Most recently observed LightState, or None if never received."""
        return self._last_state

    # -- Writes -----------------------------------------------------------------

    def enable_interrupt(self,
                         timeout: float = 1.0) -> Optional[ResultCode]:
        """
        Enable the STM32 EXTI interrupt on the DO pin.
        Blocks for firmware ACK. Returns ResultCode or None on timeout.
        """
        req = _PendingRequest(MsgType.RSP_ACK, timeout)
        self._pending.register(MsgType.RSP_ACK, req)
        self._t.send(MsgType.CMD_LIGHT_ENABLE_IRQ, self._seq.next())
        return req.wait()

    def disable_interrupt(self,
                          timeout: float = 1.0) -> Optional[ResultCode]:
        """
        Disable the STM32 EXTI interrupt on the DO pin.
        Blocks for firmware ACK. Returns ResultCode or None on timeout.
        """
        req = _PendingRequest(MsgType.RSP_ACK, timeout)
        self._pending.register(MsgType.RSP_ACK, req)
        self._t.send(MsgType.CMD_LIGHT_DISABLE_IRQ, self._seq.next())
        return req.wait()

    def on_threshold(self,
                     callback: Callable[[LightState], None]) -> None:
        """
        Register callback invoked on each unsolicited threshold event.
        Called from the reader thread — keep it non-blocking.
        """
        self._threshold_cb = callback

    # -- Frame handlers ---------------------------------------------------------

    def _on_state(self, frame: Frame) -> None:
        (raw,) = FrameCodec.unpack(frame)
        state = LightState(raw)
        self._last_state = state
        self._pending.resolve(MsgType.RSP_LIGHT_STATE, state)

    def _on_event(self, frame: Frame) -> None:
        (raw,) = FrameCodec.unpack(frame)
        state = LightState(raw)
        self._last_state = state
        self._event.set()
        if self._threshold_cb:
            try:
                self._threshold_cb(state)
            except Exception:
                log.exception("Light threshold callback error")

    def _on_ack(self, frame: Frame) -> None:
        seq, result = FrameCodec.unpack(frame)
        self._pending.resolve(MsgType.RSP_ACK, ResultCode(result))


# =============================================================================
# Motor proxy  (stepper via A4988 / DRV8825)
# =============================================================================

class Motor:
    """
    Full bidirectional access to one stepper motor axis.

    All write commands block for RSP_MOTOR_ACK/NACK before returning.
    Responses are keyed by (MsgType, motor_id) so that four simultaneous
    axes never cross-resolve each other's pending requests.

    Async events (done, fault, position stream) are delivered via
    callbacks and/or wait_done(). Callbacks are invoked from the reader
    thread — keep them non-blocking.
    """

    def __init__(self, motor_id: int, transport,
                 seq: _SeqGen, pending: _PendingRegistry):
        self.id       = motor_id
        self._t       = transport
        self._seq     = seq
        self._pending = pending

        self._done_event   = threading.Event()
        self._position     = 0
        self._done_cb:     Optional[Callable[['Motor'], None]]       = None
        self._fault_cb:    Optional[Callable[['Motor', int], None]]  = None
        self._position_cb: Optional[Callable[['Motor', int], None]]  = None

        transport.register_handler(MsgType.RSP_MOTOR_ACK,      self._on_ack)
        transport.register_handler(MsgType.RSP_MOTOR_NACK,     self._on_nack)
        transport.register_handler(MsgType.RSP_MOTOR_DONE,     self._on_done)
        transport.register_handler(MsgType.RSP_MOTOR_STATE,    self._on_state)
        transport.register_handler(MsgType.RSP_MOTOR_FAULT,    self._on_fault)
        transport.register_handler(MsgType.RSP_MOTOR_POSITION, self._on_position)

    # -- Reads ------------------------------------------------------------------

    def get_state(self, timeout: float = 1.0) -> Optional[MotorState]:
        """
        Request a full state snapshot from the firmware.
        Returns MotorState with position, speed, and state code,
        or None on timeout.
        """
        req = _PendingRequest(MsgType.RSP_MOTOR_STATE, timeout)
        self._pending.register((MsgType.RSP_MOTOR_STATE, self.id), req)
        self._t.send(MsgType.CMD_MOTOR_GET_STATE,
                     self._seq.next(), self.id)
        return req.wait()

    @property
    def position(self) -> int:
        """Last known absolute position in microsteps from home."""
        return self._position

    def wait_done(self, timeout: float = 60.0) -> bool:
        """
        Block until the current move completes.
        Returns True when RSP_MOTOR_DONE is received, False on timeout.
        """
        return self._done_event.wait(timeout=timeout)

    # -- Writes (all block for ACK) --------------------------------------------

    def _motor_cmd(self, cmd: MsgType, timeout: float,
                   *fields) -> Optional[ResultCode]:
        """Common path for all motor write commands."""
        req = _PendingRequest(MsgType.RSP_MOTOR_ACK, timeout)
        self._pending.register((MsgType.RSP_MOTOR_ACK, self.id), req)
        self._t.send(cmd, self._seq.next(), self.id, *fields)
        result = req.wait()
        return result.result_code if result else None

    def move(self, steps: int, direction: Direction,
             steps_per_sec: int,
             timeout: float = 2.0) -> Optional[ResultCode]:
        """
        Relative move by `steps` in `direction` at `steps_per_sec`.
        Clears the done event, then blocks until firmware acknowledges.
        Poll wait_done() to know when motion completes.
        """
        self._done_event.clear()
        return self._motor_cmd(
            MsgType.CMD_MOTOR_MOVE, timeout,
            steps, int(direction), steps_per_sec)

    def move_to(self, target_step: int, steps_per_sec: int,
                timeout: float = 2.0) -> Optional[ResultCode]:
        """
        Absolute move to `target_step` microsteps from home.
        Negative values are valid (CCW past home).
        Blocks until firmware acknowledges.
        """
        self._done_event.clear()
        return self._motor_cmd(
            MsgType.CMD_MOTOR_MOVE_TO, timeout,
            target_step, steps_per_sec)

    def run(self, direction: Direction, steps_per_sec: int,
            timeout: float = 2.0) -> Optional[ResultCode]:
        """
        Run continuously in `direction` at `steps_per_sec`.
        Call stop() to halt. Blocks until firmware acknowledges.
        """
        return self._motor_cmd(
            MsgType.CMD_MOTOR_RUN, timeout,
            int(direction), steps_per_sec)

    def stop(self, timeout: float = 2.0) -> Optional[ResultCode]:
        """Stop motion immediately. Blocks until firmware acknowledges."""
        return self._motor_cmd(MsgType.CMD_MOTOR_STOP, timeout)

    def enable(self, timeout: float = 2.0) -> Optional[ResultCode]:
        """Assert EN pin (energise coils). Blocks for ACK."""
        return self._motor_cmd(MsgType.CMD_MOTOR_ENABLE, timeout)

    def disable(self, timeout: float = 2.0) -> Optional[ResultCode]:
        """De-assert EN pin (free-wheel). Blocks for ACK."""
        return self._motor_cmd(MsgType.CMD_MOTOR_DISABLE, timeout)

    def set_home(self, timeout: float = 2.0) -> Optional[ResultCode]:
        """
        Mark the current position as home (step 0).
        On ResultCode.OK the local position counter is also reset to 0.
        Blocks for ACK.
        """
        result = self._motor_cmd(MsgType.CMD_MOTOR_SET_HOME, timeout)
        if result == ResultCode.OK:
            self._position = 0
        return result

    def set_speed(self, steps_per_sec: int,
                  timeout: float = 2.0) -> Optional[ResultCode]:
        """Update speed while running. Blocks for ACK."""
        return self._motor_cmd(
            MsgType.CMD_MOTOR_SET_SPEED, timeout, steps_per_sec)

    def clear_fault(self,
                    timeout: float = 2.0) -> Optional[ResultCode]:
        """Clear the driver fault flag. Blocks for ACK."""
        return self._motor_cmd(MsgType.CMD_MOTOR_CLEAR_FAULT, timeout)

    # -- Streaming --------------------------------------------------------------

    def start_position_stream(
            self, rate_hz: int,
            callback: Callable[['Motor', int], None]) -> None:
        """
        Request continuous position updates at rate_hz.
        callback(motor, position_microsteps) is called from the reader
        thread on every update — keep it non-blocking.
        """
        self._position_cb = callback
        self._t.send(MsgType.CMD_MOTOR_STREAM_POS_START,
                     self._seq.next(), self.id, rate_hz)

    def stop_position_stream(self) -> None:
        """Stop position streaming and clear the callback."""
        self._position_cb = None
        self._t.send(MsgType.CMD_MOTOR_STREAM_POS_STOP,
                     self._seq.next(), self.id)

    # -- Async event callbacks --------------------------------------------------

    def on_done(self, callback: Callable[['Motor'], None]) -> None:
        """Register callback invoked when a move completes."""
        self._done_cb = callback

    def on_fault(self,
                 callback: Callable[['Motor', int], None]) -> None:
        """Register callback invoked on an unsolicited driver fault."""
        self._fault_cb = callback

    # -- Frame handlers ---------------------------------------------------------

    def _on_ack(self, frame: Frame) -> None:
        motor_id, cmd_type, result = FrameCodec.unpack(frame)
        if motor_id != self.id:
            return
        self._pending.resolve(
            (MsgType.RSP_MOTOR_ACK, self.id),
            MotorAck(ResultCode(result)))

    def _on_nack(self, frame: Frame) -> None:
        motor_id, cmd_type, result, detail = FrameCodec.unpack(frame)
        if motor_id != self.id:
            return
        log.warning("Motor %d NACK: cmd=0x%02X result=%s detail=%d",
                    self.id, cmd_type, ResultCode(result).name, detail)
        self._pending.resolve(
            (MsgType.RSP_MOTOR_ACK, self.id),
            MotorAck(ResultCode(result)))

    def _on_done(self, frame: Frame) -> None:
        motor_id, final_pos = FrameCodec.unpack(frame)
        if motor_id != self.id:
            return
        self._position = final_pos
        self._done_event.set()
        if self._done_cb:
            try:
                self._done_cb(self)
            except Exception:
                log.exception("Motor done callback error")

    def _on_state(self, frame: Frame) -> None:
        motor_id, state, position, speed = FrameCodec.unpack(frame)
        if motor_id != self.id:
            return
        self._position = position
        ms = MotorState(motor_id, MotorStateCode(state), position, speed)
        self._pending.resolve((MsgType.RSP_MOTOR_STATE, self.id), ms)

    def _on_fault(self, frame: Frame) -> None:
        motor_id, fault_code = FrameCodec.unpack(frame)
        if motor_id != self.id:
            return
        log.error("Motor %d fault: code=%d", self.id, fault_code)
        if self._fault_cb:
            try:
                self._fault_cb(self, fault_code)
            except Exception:
                log.exception("Motor fault callback error")

    def _on_position(self, frame: Frame) -> None:
        motor_id, position = FrameCodec.unpack(frame)
        if motor_id != self.id:
            return
        self._position = position
        if self._position_cb:
            try:
                self._position_cb(self, position)
            except Exception:
                log.exception("Motor position callback error")


# =============================================================================
# Top-level API
# =============================================================================

class RoboticsAPI:
    """
    Entry point for the STM32F429 robotics controller.

    Do not call the constructor directly in production code.
    Use the named constructor RoboticsAPI.from_serial() instead:

        # Production
        with RoboticsAPI.from_serial("COM3") as api:
            api.imu.read()

        # Testing
        transport = MockTransport()
        api = RoboticsAPI(transport)

    The constructor always requires an explicit transport object.
    This keeps the seam for dependency injection clean, avoids
    optional-parameter ambiguity, and makes the class trivially
    testable without any monkey-patching.
    """

    def __init__(self, transport):
        """
        Construct from an already-built transport object.

        transport must implement:
          send(msg_type, seq_num, *payload_fields) -> None
          register_handler(msg_type, callable)     -> None
          start()                                  -> None
          stop()                                   -> None

        In production use RoboticsAPI.from_serial() which builds
        the SerialTransport for you. In tests pass a MockTransport.
        """
        self._transport = transport
        self._seq       = _SeqGen()
        self._pending   = _PendingRegistry()
        self._motors:   dict[int, Motor] = {}

        self.imu   = IMU(transport, self._seq, self._pending)
        self.light = LightSensor(transport, self._seq, self._pending)

        self._ping_event  = threading.Event()
        self._last_rtt_ms: Optional[float] = None

        transport.register_handler(MsgType.RSP_PONG,  self._on_pong)
        transport.register_handler(MsgType.RSP_ERROR, self._on_error)

    @classmethod
    def from_serial(cls, port: str,
                    baud: int = 115200) -> "RoboticsAPI":
        """
        Named constructor for production use.

        Builds a SerialTransport for the given port and baud rate,
        then returns a fully initialised RoboticsAPI.

        Example::

            with RoboticsAPI.from_serial("COM3") as api:
                print(api.ping())
        """
        # Import here so that tests never need pyserial installed
        from .transport import SerialTransport
        return cls(SerialTransport(port, baud))

    # -- Public API -------------------------------------------------------------

    def motor(self, motor_id: int) -> Motor:
        """
        Return the Motor proxy for the given axis (0-indexed).
        Proxies are created on first access and cached thereafter.
        """
        if motor_id not in self._motors:
            self._motors[motor_id] = Motor(
                motor_id, self._transport,
                self._seq, self._pending)
        return self._motors[motor_id]

    def ping(self, timeout: float = 1.0) -> Optional[float]:
        """
        Send a ping and return the round-trip time in milliseconds.
        Returns None on timeout.
        """
        self._ping_event.clear()
        ts = int(time.monotonic() * 1000) & 0xFFFFFFFF
        self._transport.send(MsgType.CMD_PING, self._seq.next(), ts)
        if self._ping_event.wait(timeout=timeout):
            return self._last_rtt_ms
        return None

    def start(self) -> None:
        """Start the transport reader thread. Called by __enter__."""
        self._transport.start()

    def stop(self) -> None:
        """Stop the transport reader thread. Called by __exit__."""
        self._transport.stop()

    def __enter__(self) -> "RoboticsAPI":
        self.start()
        return self

    def __exit__(self, *_) -> None:
        self.stop()

    # -- Frame handlers ---------------------------------------------------------

    def _on_pong(self, frame: Frame) -> None:
        echoed_ts, _ = FrameCodec.unpack(frame)
        now = int(time.monotonic() * 1000) & 0xFFFFFFFF
        self._last_rtt_ms = (now - echoed_ts) & 0xFFFFFFFF
        self._ping_event.set()

    def _on_error(self, frame: Frame) -> None:
        error_code, context = FrameCodec.unpack(frame)
        log.error("Firmware RSP_ERROR: code=0x%02X context=0x%02X",
                  error_code, context)
