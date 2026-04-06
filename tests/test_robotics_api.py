"""
test_robotics_api.py

Tests for the Python robotics API using mock peripherals.

Architecture
------------
MockTransport replaces SerialTransport entirely. It:
  - Captures every outgoing frame via send()
  - Lets tests inject synthetic response frames via inject()
  - Routes injected frames through the same handler-dispatch
    pipeline that SerialTransport uses, so all API logic
    (pending registry, callbacks, threading) runs for real.

Every test follows the same three-step pattern:
  1. Call the API method (which sends a frame and blocks)
  2. Inject the mock peripheral response from a background thread
  3. Assert the return value and/or the frame that was sent

Coverage
--------
  MPU-6050: read, read_accel, read_gyro, read_temp, who_am_i,
            self_test (pass + fail), set_gyro_fs, set_accel_fs,
            set_dlpf, set_sample_rate_div, sleep, wake,
            streaming (start + stop + callback), config errors

  LM393:    read_state (above + below), enable_interrupt,
            disable_interrupt, async threshold events,
            wait_event, on_threshold callback, IRQ enable error

  Stepper:  enable, disable, set_home, move (ok + busy),
            move_to, run, stop, set_speed, get_state,
            clear_fault, wait_done, on_done callback,
            async fault events, position streaming,
            multi-motor isolation (motor 0 vs motor 1 responses)

  System:   ping/pong round-trip, unsolicited RSP_ERROR,
            frame codec (CRC error, resync, empty payload),
            sequence number wrapping
"""

import struct
import threading
import time
import unittest
from dataclasses import dataclass
from typing import Callable, Optional
from unittest.mock import MagicMock, call, patch

import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from robotics.frame_codec import Frame, FrameCodec
from robotics.protocol import (
    FRAME_HEADER_SIZE, FRAME_START_BYTE_0, FRAME_START_BYTE_1,
    AccelFS, DLPF, Direction, GyroFS, LightState, MsgType,
    MotorStateCode, PAYLOAD_FMT, ResultCode, crc16,
)
from robotics.robotics_api import (
    AccelData, ConfigAck, GyroData, IMU, IMUData, LightSensor,
    Motor, MotorState, RoboticsAPI, SelfTestResult,
    _PendingRegistry, _SeqGen,
)


# ═══════════════════════════════════════════════════════════════
# MockTransport — replaces SerialTransport in every test
# ═══════════════════════════════════════════════════════════════

class MockTransport:
    """
    Captures outgoing frames and lets tests inject responses.

    The inject() method builds a valid binary frame, pushes it
    through FrameCodec, and dispatches it to registered handlers
    — exactly what the real reader thread does after receiving
    bytes from the serial port.
    """

    def __init__(self):
        self._handlers: dict[MsgType, list[Callable]] = {}
        self._codec    = FrameCodec()
        self.sent_frames: list[Frame] = []

    # ── Called by the API to send commands ──────────────────

    def send(self, msg_type: MsgType, seq_num: int,
             *payload_fields) -> None:
        """Capture the outgoing frame for later assertion."""
        raw   = FrameCodec.encode(msg_type, seq_num, *payload_fields)
        codec = FrameCodec()
        codec.push(raw)
        frame = codec.pop_frame()
        self.sent_frames.append(frame)

    def register_handler(self, msg_type: MsgType,
                          fn: Callable) -> None:
        self._handlers.setdefault(msg_type, []).append(fn)

    # ── Called by tests to inject peripheral responses ───────

    def inject(self, msg_type: MsgType, *payload_fields) -> None:
        """
        Build a valid response frame and dispatch it to all
        registered handlers for msg_type — simulating the
        STM32 sending a response back over the serial link.
        """
        raw = FrameCodec.encode(msg_type, 0, *payload_fields)
        self._codec.push(raw)
        while (frame := self._codec.pop_frame()):
            for handler in self._handlers.get(frame.msg_type, []):
                handler(frame)

    def inject_raw(self, data: bytes) -> None:
        """Inject raw bytes (for codec/framing error tests)."""
        self._codec.push(data)
        while (frame := self._codec.pop_frame()):
            for handler in self._handlers.get(frame.msg_type, []):
                handler(frame)

    def inject_after(self, delay: float, msg_type: MsgType,
                     *payload_fields) -> threading.Thread:
        """
        Inject a response from a background thread after `delay`
        seconds. Used to unblock API methods that call req.wait().
        Returns the thread so the test can join() if needed.
        """
        def _worker():
            time.sleep(delay)
            self.inject(msg_type, *payload_fields)
        t = threading.Thread(target=_worker, daemon=True)
        t.start()
        return t

    # ── Convenience: last sent frame ─────────────────────────

    @property
    def last_sent(self) -> Optional[Frame]:
        return self.sent_frames[-1] if self.sent_frames else None

    def last_payload(self) -> tuple:
        f = self.last_sent
        return FrameCodec.unpack(f) if f else ()

    def reset(self) -> None:
        self.sent_frames.clear()


# ═══════════════════════════════════════════════════════════════
# Helpers
# ═══════════════════════════════════════════════════════════════

INJECT_DELAY = 0.02   # 20 ms — fast enough for tests, safely async

def make_api() -> tuple[RoboticsAPI, MockTransport]:
    """Return a fresh (api, transport) pair."""
    transport = MockTransport()
    api       = RoboticsAPI(transport)
    return api, transport


# ═══════════════════════════════════════════════════════════════
# Frame codec unit tests
# ═══════════════════════════════════════════════════════════════

class TestFrameCodec(unittest.TestCase):

    def test_encode_decode_round_trip(self):
        """Encoded frame decodes back to identical fields."""
        raw   = FrameCodec.encode(MsgType.CMD_IMU_READ, seq_num=42)
        codec = FrameCodec()
        codec.push(raw)
        frame = codec.pop_frame()
        self.assertIsNotNone(frame)
        self.assertEqual(frame.msg_type, MsgType.CMD_IMU_READ)
        self.assertEqual(frame.seq_num, 42)
        self.assertEqual(frame.payload, b'')

    def test_encode_with_payload(self):
        """Payload fields survive encode/decode correctly."""
        raw   = FrameCodec.encode(MsgType.RSP_IMU_DATA, 0,
                                   1.0, 2.0, 3.0,   # accel
                                   4.0, 5.0, 6.0,   # gyro
                                   25.5)             # temp
        codec = FrameCodec()
        codec.push(raw)
        frame = codec.pop_frame()
        ax, ay, az, gx, gy, gz, tc = FrameCodec.unpack(frame)
        self.assertAlmostEqual(ax, 1.0, places=4)
        self.assertAlmostEqual(gz, 6.0, places=4)
        self.assertAlmostEqual(tc, 25.5, places=4)

    def test_crc_error_drops_frame_and_resyncs(self):
        """A frame with corrupted CRC is silently discarded."""
        raw        = bytearray(FrameCodec.encode(MsgType.CMD_PING, 0, 12345))
        raw[-1]   ^= 0xFF   # flip last CRC byte
        good_frame = FrameCodec.encode(MsgType.CMD_IMU_READ, 1)

        codec = FrameCodec()
        codec.push(bytes(raw) + good_frame)

        # Corrupted frame discarded; good frame parsed
        frame = codec.pop_frame()
        self.assertIsNotNone(frame)
        self.assertEqual(frame.msg_type, MsgType.CMD_IMU_READ)
        self.assertEqual(frame.seq_num, 1)

    def test_partial_bytes_buffered_until_complete(self):
        """Incomplete frame bytes are held until the rest arrive."""
        raw   = FrameCodec.encode(MsgType.CMD_IMU_READ, 7)
        codec = FrameCodec()

        codec.push(raw[:4])
        self.assertIsNone(codec.pop_frame())   # incomplete

        codec.push(raw[4:])
        frame = codec.pop_frame()
        self.assertIsNotNone(frame)
        self.assertEqual(frame.seq_num, 7)

    def test_garbage_bytes_before_start_sequence_skipped(self):
        """Junk bytes before the start sequence are discarded."""
        junk  = bytes([0x00, 0xFF, 0x12, 0x34])
        valid = FrameCodec.encode(MsgType.CMD_IMU_READ, 0)
        codec = FrameCodec()
        codec.push(junk + valid)
        frame = codec.pop_frame()
        self.assertIsNotNone(frame)
        self.assertEqual(frame.msg_type, MsgType.CMD_IMU_READ)

    def test_multiple_frames_parsed_in_sequence(self):
        """Three concatenated frames are all decoded."""
        frames_raw = b''.join([
            FrameCodec.encode(MsgType.CMD_IMU_READ, i)
            for i in range(3)
        ])
        codec = FrameCodec()
        codec.push(frames_raw)
        decoded = []
        while (f := codec.pop_frame()):
            decoded.append(f)
        self.assertEqual(len(decoded), 3)
        self.assertEqual([f.seq_num for f in decoded], [0, 1, 2])

    def test_seq_num_wraps_at_256(self):
        """Sequence generator wraps 255 → 0."""
        seq = _SeqGen()
        for _ in range(255):
            seq.next()
        self.assertEqual(seq.next(), 255)
        self.assertEqual(seq.next(), 0)


# ═══════════════════════════════════════════════════════════════
# IMU tests
# ═══════════════════════════════════════════════════════════════

class TestIMURead(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    # ── Full sample read ─────────────────────────────────────

    def test_read_full_returns_imu_data(self):
        """read() sends CMD_IMU_READ and returns correct IMUData."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_DATA,
                            1.1, 2.2, 3.3, 4.4, 5.5, 6.6, 25.0)
        result = self.api.imu.read(timeout=1.0)

        self.assertIsNotNone(result)
        self.assertIsInstance(result, IMUData)
        self.assertEqual(self.t.last_sent.msg_type, MsgType.CMD_IMU_READ)
        self.assertAlmostEqual(result.accel_x, 1.1, places=4)
        self.assertAlmostEqual(result.accel_y, 2.2, places=4)
        self.assertAlmostEqual(result.accel_z, 3.3, places=4)
        self.assertAlmostEqual(result.gyro_x,  4.4, places=4)
        self.assertAlmostEqual(result.gyro_y,  5.5, places=4)
        self.assertAlmostEqual(result.gyro_z,  6.6, places=4)
        self.assertAlmostEqual(result.temp_c,  25.0, places=4)

    def test_read_timeout_returns_none(self):
        """read() returns None when firmware sends no response."""
        result = self.api.imu.read(timeout=0.05)
        self.assertIsNone(result)

    def test_read_with_negative_accel_values(self):
        """Signed float accel values (downward motion) survive round-trip."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_DATA,
                            -9.81, 0.0, 0.0, 0.0, 0.0, 0.0, 22.5)
        result = self.api.imu.read(timeout=1.0)
        self.assertAlmostEqual(result.accel_x, -9.81, places=3)

    # ── Accel-only read ──────────────────────────────────────

    def test_read_accel_returns_accel_data(self):
        """read_accel() sends CMD_IMU_READ_ACCEL and returns AccelData."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_ACCEL,
                            0.1, 0.2, 9.81)
        result = self.api.imu.read_accel(timeout=1.0)

        self.assertIsNotNone(result)
        self.assertIsInstance(result, AccelData)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_READ_ACCEL)
        self.assertAlmostEqual(result.x, 0.1, places=4)
        self.assertAlmostEqual(result.z, 9.81, places=4)

    def test_read_accel_timeout_returns_none(self):
        result = self.api.imu.read_accel(timeout=0.05)
        self.assertIsNone(result)

    # ── Gyro-only read ───────────────────────────────────────

    def test_read_gyro_returns_gyro_data(self):
        """read_gyro() sends CMD_IMU_READ_GYRO and returns GyroData."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_GYRO,
                            90.0, -45.0, 180.0)
        result = self.api.imu.read_gyro(timeout=1.0)

        self.assertIsNotNone(result)
        self.assertIsInstance(result, GyroData)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_READ_GYRO)
        self.assertAlmostEqual(result.x, 90.0, places=3)
        self.assertAlmostEqual(result.y, -45.0, places=3)
        self.assertAlmostEqual(result.z, 180.0, places=3)

    # ── Temperature-only read ────────────────────────────────

    def test_read_temp_returns_float(self):
        """read_temp() sends CMD_IMU_READ_TEMP and returns °C as float."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_TEMP, 36.6)
        result = self.api.imu.read_temp(timeout=1.0)

        self.assertIsNotNone(result)
        self.assertIsInstance(result, float)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_READ_TEMP)
        self.assertAlmostEqual(result, 36.6, places=3)

    def test_read_temp_at_extremes(self):
        """Temperature at hardware limits (0°C and ~85°C operating range)."""
        for expected_temp in [0.0, 85.0, -40.0]:
            self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_TEMP,
                                expected_temp)
            result = self.api.imu.read_temp(timeout=1.0)
            self.assertAlmostEqual(result, expected_temp, places=3)

    # ── WHO_AM_I ─────────────────────────────────────────────

    def test_who_am_i_returns_0x68(self):
        """who_am_i() returns 0x68 — the MPU-6050 device ID."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_WHO_AM_I, 0x68)
        result = self.api.imu.who_am_i(timeout=1.0)

        self.assertEqual(result, 0x68)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_WHO_AM_I)

    def test_who_am_i_unexpected_id_still_returned(self):
        """An unexpected WHO_AM_I value is returned as-is, not silently masked."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_WHO_AM_I, 0x00)
        result = self.api.imu.who_am_i(timeout=1.0)
        self.assertEqual(result, 0x00)

    def test_who_am_i_timeout_returns_none(self):
        result = self.api.imu.who_am_i(timeout=0.05)
        self.assertIsNone(result)

    # ── Self-test ────────────────────────────────────────────

    def test_self_test_all_pass(self):
        """self_test() returns SelfTestResult with all axes passing."""
        # payload: passed=1, ax=1, ay=1, az=1, gx=1, gy=1, gz=1
        self.t.inject_after(INJECT_DELAY,
                            MsgType.RSP_IMU_SELF_TEST_RESULT,
                            1, 1, 1, 1, 1, 1, 1)
        result = self.api.imu.self_test(timeout=1.0)

        self.assertIsNotNone(result)
        self.assertIsInstance(result, SelfTestResult)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_SELF_TEST)
        self.assertTrue(result.passed)
        self.assertTrue(result.accel_x)
        self.assertTrue(result.accel_y)
        self.assertTrue(result.accel_z)
        self.assertTrue(result.gyro_x)
        self.assertTrue(result.gyro_y)
        self.assertTrue(result.gyro_z)

    def test_self_test_gyro_z_fails(self):
        """Self-test with gyro_z failing is reported accurately."""
        # passed=0, ax=1, ay=1, az=1, gx=1, gy=1, gz=0
        self.t.inject_after(INJECT_DELAY,
                            MsgType.RSP_IMU_SELF_TEST_RESULT,
                            0, 1, 1, 1, 1, 1, 0)
        result = self.api.imu.self_test(timeout=1.0)

        self.assertFalse(result.passed)
        self.assertTrue(result.gyro_y)
        self.assertFalse(result.gyro_z)

    def test_self_test_all_axes_fail(self):
        """All axes failing is reported correctly (e.g. disconnected device)."""
        self.t.inject_after(INJECT_DELAY,
                            MsgType.RSP_IMU_SELF_TEST_RESULT,
                            0, 0, 0, 0, 0, 0, 0)
        result = self.api.imu.self_test(timeout=1.0)
        self.assertFalse(result.passed)
        self.assertFalse(result.accel_x)
        self.assertFalse(result.gyro_z)

    def test_self_test_timeout_returns_none(self):
        result = self.api.imu.self_test(timeout=0.05)
        self.assertIsNone(result)


class TestIMUConfig(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    def _ack(self, cmd_type_int: int) -> None:
        """Inject a successful CONFIG_ACK for the given command byte."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_CONFIG_ACK,
                            cmd_type_int, int(ResultCode.OK))

    def _ack_err(self, cmd_type_int: int) -> None:
        """Inject a CONFIG_ACK indicating ERR_PARAM."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_CONFIG_ACK,
                            cmd_type_int, int(ResultCode.ERR_PARAM))

    # ── Gyro full-scale range ────────────────────────────────

    def test_set_gyro_fs_250_sends_correct_command(self):
        self._ack(int(MsgType.CMD_IMU_SET_GYRO_FS))
        ack = self.api.imu.set_gyro_fs(GyroFS.FS_250, timeout=1.0)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_SET_GYRO_FS)
        payload = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(payload[0], int(GyroFS.FS_250))
        self.assertIsNotNone(ack)
        self.assertEqual(ack.result_code, ResultCode.OK)

    def test_set_gyro_fs_2000(self):
        self._ack(int(MsgType.CMD_IMU_SET_GYRO_FS))
        ack = self.api.imu.set_gyro_fs(GyroFS.FS_2000, timeout=1.0)
        payload = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(payload[0], int(GyroFS.FS_2000))
        self.assertEqual(ack.result_code, ResultCode.OK)

    def test_set_gyro_fs_firmware_rejects(self):
        """Firmware can reject a config write — ERR_PARAM returned."""
        self._ack_err(int(MsgType.CMD_IMU_SET_GYRO_FS))
        ack = self.api.imu.set_gyro_fs(GyroFS.FS_500, timeout=1.0)
        self.assertEqual(ack.result_code, ResultCode.ERR_PARAM)

    def test_set_gyro_fs_timeout_returns_none(self):
        ack = self.api.imu.set_gyro_fs(GyroFS.FS_500, timeout=0.05)
        self.assertIsNone(ack)

    # ── Accel full-scale range ───────────────────────────────

    def test_set_accel_fs_all_ranges(self):
        """All four accel full-scale ranges send the correct byte."""
        for fs in AccelFS:
            self._ack(int(MsgType.CMD_IMU_SET_ACCEL_FS))
            ack = self.api.imu.set_accel_fs(fs, timeout=1.0)
            payload = FrameCodec.unpack(self.t.last_sent)
            self.assertEqual(payload[0], int(fs),
                             f"AFS_SEL byte wrong for {fs.name}")
            self.assertEqual(ack.result_code, ResultCode.OK)

    # ── DLPF ─────────────────────────────────────────────────

    def test_set_dlpf_all_modes(self):
        """All seven DLPF modes send the correct config byte."""
        for dlpf in DLPF:
            self._ack(int(MsgType.CMD_IMU_SET_DLPF))
            ack = self.api.imu.set_dlpf(dlpf, timeout=1.0)
            payload = FrameCodec.unpack(self.t.last_sent)
            self.assertEqual(payload[0], int(dlpf))
            self.assertEqual(ack.result_code, ResultCode.OK)

    # ── Sample rate divider ──────────────────────────────────

    def test_set_sample_rate_div_valid(self):
        """div=9 → 100 Hz sample rate. Correct byte transmitted."""
        self._ack(int(MsgType.CMD_IMU_SET_SAMPLE_DIV))
        ack = self.api.imu.set_sample_rate_div(9, timeout=1.0)
        payload = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(payload[0], 9)
        self.assertEqual(ack.result_code, ResultCode.OK)

    def test_set_sample_rate_div_zero(self):
        """div=0 → maximum 1 kHz sample rate."""
        self._ack(int(MsgType.CMD_IMU_SET_SAMPLE_DIV))
        ack = self.api.imu.set_sample_rate_div(0, timeout=1.0)
        payload = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(payload[0], 0)

    def test_set_sample_rate_div_max(self):
        """div=255 → minimum ~3.9 Hz sample rate."""
        self._ack(int(MsgType.CMD_IMU_SET_SAMPLE_DIV))
        ack = self.api.imu.set_sample_rate_div(255, timeout=1.0)
        payload = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(payload[0], 255)

    def test_set_sample_rate_div_out_of_range_raises(self):
        """Values outside 0–255 raise ValueError before any frame is sent."""
        with self.assertRaises(ValueError):
            self.api.imu.set_sample_rate_div(256)
        with self.assertRaises(ValueError):
            self.api.imu.set_sample_rate_div(-1)
        self.assertEqual(len(self.t.sent_frames), 0)

    # ── Sleep / Wake ─────────────────────────────────────────

    def test_sleep_sends_cmd_and_receives_ack(self):
        self._ack(int(MsgType.CMD_IMU_SLEEP))
        ack = self.api.imu.sleep(timeout=1.0)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_SLEEP)
        self.assertEqual(ack.result_code, ResultCode.OK)

    def test_wake_sends_cmd_and_receives_ack(self):
        self._ack(int(MsgType.CMD_IMU_WAKE))
        ack = self.api.imu.wake(timeout=1.0)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_WAKE)
        self.assertEqual(ack.result_code, ResultCode.OK)

    def test_sleep_then_wake_sequence(self):
        """Sleep then wake produces two correctly sequenced commands."""
        self._ack(int(MsgType.CMD_IMU_SLEEP))
        self.api.imu.sleep(timeout=1.0)

        self._ack(int(MsgType.CMD_IMU_WAKE))
        self.api.imu.wake(timeout=1.0)

        self.assertEqual(len(self.t.sent_frames), 2)
        self.assertEqual(self.t.sent_frames[0].msg_type,
                         MsgType.CMD_IMU_SLEEP)
        self.assertEqual(self.t.sent_frames[1].msg_type,
                         MsgType.CMD_IMU_WAKE)


class TestIMUStreaming(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    def test_start_stream_sends_rate_hz(self):
        """start_stream() sends CMD_IMU_STREAM_START with rate_hz."""
        cb = MagicMock()
        self.api.imu.start_stream(rate_hz=100, callback=cb)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_IMU_STREAM_START)
        payload = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(payload[0], 100)

    def test_stream_callback_invoked_on_each_sample(self):
        """Injecting three RSP_IMU_DATA frames invokes callback three times."""
        received = []
        self.api.imu.start_stream(rate_hz=50,
                                   callback=received.append)

        for i in range(3):
            self.t.inject(MsgType.RSP_IMU_DATA,
                          float(i), 0.0, 0.0, 0.0, 0.0, 0.0, 20.0)

        self.assertEqual(len(received), 3)
        self.assertAlmostEqual(received[0].accel_x, 0.0, places=4)
        self.assertAlmostEqual(received[1].accel_x, 1.0, places=4)
        self.assertAlmostEqual(received[2].accel_x, 2.0, places=4)

    def test_stop_stream_sends_stop_command(self):
        """stop_stream() sends CMD_IMU_STREAM_STOP and clears callback."""
        cb = MagicMock()
        self.api.imu.start_stream(rate_hz=100, callback=cb)
        self.api.imu.stop_stream()

        self.assertEqual(self.t.sent_frames[-1].msg_type,
                         MsgType.CMD_IMU_STREAM_STOP)

    def test_no_callback_after_stop_stream(self):
        """Injected data after stop_stream() does not invoke callback."""
        cb = MagicMock()
        self.api.imu.start_stream(rate_hz=100, callback=cb)
        self.api.imu.stop_stream()
        self.t.inject(MsgType.RSP_IMU_DATA,
                      1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 20.0)
        cb.assert_not_called()

    def test_on_accel_callback(self):
        """on_accel() callback fires when RSP_IMU_ACCEL is injected."""
        cb = MagicMock()
        self.api.imu.on_accel(cb)
        self.t.inject(MsgType.RSP_IMU_ACCEL, 1.0, 2.0, 3.0)
        cb.assert_called_once()
        args = cb.call_args[0][0]
        self.assertIsInstance(args, AccelData)
        self.assertAlmostEqual(args.z, 3.0, places=4)

    def test_on_gyro_callback(self):
        """on_gyro() callback fires when RSP_IMU_GYRO is injected."""
        cb = MagicMock()
        self.api.imu.on_gyro(cb)
        self.t.inject(MsgType.RSP_IMU_GYRO, 90.0, 0.0, -45.0)
        cb.assert_called_once()
        args = cb.call_args[0][0]
        self.assertAlmostEqual(args.x, 90.0, places=3)

    def test_on_temp_callback(self):
        """on_temp() callback fires when RSP_IMU_TEMP is injected."""
        cb = MagicMock()
        self.api.imu.on_temp(cb)
        self.t.inject(MsgType.RSP_IMU_TEMP, 42.5)
        cb.assert_called_once_with(unittest.mock.ANY)
        self.assertAlmostEqual(cb.call_args[0][0], 42.5, places=3)


# ═══════════════════════════════════════════════════════════════
# Light sensor tests
# ═══════════════════════════════════════════════════════════════

class TestLightSensorRead(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    def test_read_state_above_threshold(self):
        """read_state() returns ABOVE_THRESHOLD when DO=LOW (bright)."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_LIGHT_STATE,
                            int(LightState.ABOVE_THRESHOLD))
        result = self.api.light.read_state(timeout=1.0)

        self.assertEqual(result, LightState.ABOVE_THRESHOLD)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_LIGHT_READ_STATE)

    def test_read_state_below_threshold(self):
        """read_state() returns BELOW_THRESHOLD when DO=HIGH (dark)."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_LIGHT_STATE,
                            int(LightState.BELOW_THRESHOLD))
        result = self.api.light.read_state(timeout=1.0)

        self.assertEqual(result, LightState.BELOW_THRESHOLD)

    def test_read_state_timeout_returns_none(self):
        result = self.api.light.read_state(timeout=0.05)
        self.assertIsNone(result)

    def test_last_state_tracks_most_recent(self):
        """last_state property reflects the most recently injected state."""
        self.t.inject(MsgType.RSP_LIGHT_STATE,
                      int(LightState.ABOVE_THRESHOLD))
        self.assertEqual(self.api.light.last_state,
                         LightState.ABOVE_THRESHOLD)

        self.t.inject(MsgType.RSP_LIGHT_STATE,
                      int(LightState.BELOW_THRESHOLD))
        self.assertEqual(self.api.light.last_state,
                         LightState.BELOW_THRESHOLD)


class TestLightSensorInterrupt(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    def test_enable_interrupt_sends_command_and_receives_ack(self):
        """enable_interrupt() sends CMD and blocks for RSP_ACK."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_ACK,
                            0, int(ResultCode.OK))
        result = self.api.light.enable_interrupt(timeout=1.0)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_LIGHT_ENABLE_IRQ)
        self.assertEqual(result, ResultCode.OK)

    def test_disable_interrupt_sends_command_and_receives_ack(self):
        """disable_interrupt() sends CMD and blocks for RSP_ACK."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_ACK,
                            0, int(ResultCode.OK))
        result = self.api.light.disable_interrupt(timeout=1.0)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_LIGHT_DISABLE_IRQ)
        self.assertEqual(result, ResultCode.OK)

    def test_enable_interrupt_firmware_error(self):
        """Firmware returning ERR_IO is surfaced as that result code."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_ACK,
                            0, int(ResultCode.ERR_IO))
        result = self.api.light.enable_interrupt(timeout=1.0)
        self.assertEqual(result, ResultCode.ERR_IO)

    def test_enable_interrupt_timeout_returns_none(self):
        result = self.api.light.enable_interrupt(timeout=0.05)
        self.assertIsNone(result)

    def test_on_threshold_callback_fires_on_light_event(self):
        """Async RSP_LIGHT_EVENT invokes the on_threshold callback."""
        cb = MagicMock()
        self.api.light.on_threshold(cb)

        self.t.inject(MsgType.RSP_LIGHT_EVENT,
                      int(LightState.BELOW_THRESHOLD))

        cb.assert_called_once_with(LightState.BELOW_THRESHOLD)

    def test_on_threshold_callback_both_transitions(self):
        """Callback fires for both ABOVE and BELOW transitions."""
        states = []
        self.api.light.on_threshold(states.append)

        self.t.inject(MsgType.RSP_LIGHT_EVENT,
                      int(LightState.ABOVE_THRESHOLD))
        self.t.inject(MsgType.RSP_LIGHT_EVENT,
                      int(LightState.BELOW_THRESHOLD))

        self.assertEqual(states, [
            LightState.ABOVE_THRESHOLD,
            LightState.BELOW_THRESHOLD,
        ])

    def test_wait_event_unblocked_by_light_event(self):
        """wait_event() blocks until RSP_LIGHT_EVENT arrives."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_LIGHT_EVENT,
                            int(LightState.BELOW_THRESHOLD))
        result = self.api.light.wait_event(timeout=1.0)

        self.assertEqual(result, LightState.BELOW_THRESHOLD)

    def test_wait_event_timeout_returns_none(self):
        result = self.api.light.wait_event(timeout=0.05)
        self.assertIsNone(result)

    def test_last_state_updated_by_async_event(self):
        """last_state is updated when an async threshold event arrives."""
        self.t.inject(MsgType.RSP_LIGHT_EVENT,
                      int(LightState.ABOVE_THRESHOLD))
        self.assertEqual(self.api.light.last_state,
                         LightState.ABOVE_THRESHOLD)

    def test_callback_exception_does_not_crash_transport(self):
        """A crashing on_threshold callback doesn't break the reader."""
        def bad_cb(state):
            raise RuntimeError("callback error")

        self.api.light.on_threshold(bad_cb)
        # Should not raise
        self.t.inject(MsgType.RSP_LIGHT_EVENT,
                      int(LightState.BELOW_THRESHOLD))


# ═══════════════════════════════════════════════════════════════
# Stepper motor tests
# ═══════════════════════════════════════════════════════════════

class TestMotorEnable(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()
        self.m = self.api.motor(0)

    def _ack(self, result: ResultCode = ResultCode.OK) -> None:
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0,   # motor_id
                            int(MsgType.CMD_MOTOR_ENABLE),
                            int(result))

    def test_enable_sends_command(self):
        self._ack()
        result = self.m.enable(timeout=1.0)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_ENABLE)
        payload = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(payload[0], 0)    # motor_id = 0
        self.assertEqual(result, ResultCode.OK)

    def test_disable_sends_command(self):
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_DISABLE),
                            int(ResultCode.OK))
        result = self.m.disable(timeout=1.0)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_DISABLE)
        self.assertEqual(result, ResultCode.OK)

    def test_enable_timeout_returns_none(self):
        result = self.m.enable(timeout=0.05)
        self.assertIsNone(result)

    def test_set_home_zeroes_position_on_ok(self):
        """set_home() resets the tracked position to 0 when firmware ACKs."""
        # Give the motor a non-zero position first via a DONE response
        self.t.inject(MsgType.RSP_MOTOR_DONE, 0, 3200)
        self.assertEqual(self.m.position, 3200)

        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_SET_HOME),
                            int(ResultCode.OK))
        result = self.m.set_home(timeout=1.0)
        self.assertEqual(result, ResultCode.OK)
        self.assertEqual(self.m.position, 0)

    def test_set_home_does_not_zero_position_on_error(self):
        """set_home() does not reset position if firmware returns ERR_IO."""
        self.t.inject(MsgType.RSP_MOTOR_DONE, 0, 1600)
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_SET_HOME),
                            int(ResultCode.ERR_IO))
        result = self.m.set_home(timeout=1.0)
        self.assertEqual(result, ResultCode.ERR_IO)
        self.assertEqual(self.m.position, 1600)


class TestMotorMove(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()
        self.m = self.api.motor(0)

    def _ack(self, cmd=MsgType.CMD_MOTOR_MOVE,
              result=ResultCode.OK) -> None:
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(cmd), int(result))

    def test_move_cw_sends_correct_payload(self):
        """move() sends motor_id, steps, direction, steps_per_sec."""
        self._ack()
        result = self.m.move(steps=3200, direction=Direction.CW,
                             steps_per_sec=800, timeout=1.0)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_MOVE)
        motor_id, steps, direction, speed = FrameCodec.unpack(
            self.t.last_sent)
        self.assertEqual(motor_id, 0)
        self.assertEqual(steps, 3200)
        self.assertEqual(direction, int(Direction.CW))
        self.assertEqual(speed, 800)
        self.assertEqual(result, ResultCode.OK)

    def test_move_ccw(self):
        self._ack()
        self.m.move(steps=1600, direction=Direction.CCW,
                    steps_per_sec=400, timeout=1.0)
        _, _, direction, _ = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(direction, int(Direction.CCW))

    def test_move_rejected_when_motor_busy(self):
        """Firmware returning ERR_BUSY surfaces as that result code."""
        self._ack(result=ResultCode.ERR_BUSY)
        result = self.m.move(steps=3200, direction=Direction.CW,
                             steps_per_sec=800, timeout=1.0)
        self.assertEqual(result, ResultCode.ERR_BUSY)

    def test_move_timeout_returns_none(self):
        result = self.m.move(steps=100, direction=Direction.CW,
                             steps_per_sec=200, timeout=0.05)
        self.assertIsNone(result)

    def test_move_to_sends_absolute_target(self):
        """move_to() sends motor_id, target_step, steps_per_sec."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_MOVE_TO),
                            int(ResultCode.OK))
        result = self.m.move_to(target_step=6400,
                                steps_per_sec=500, timeout=1.0)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_MOVE_TO)
        motor_id, target, speed = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(motor_id, 0)
        self.assertEqual(target, 6400)
        self.assertEqual(speed, 500)

    def test_move_to_negative_position(self):
        """move_to() with a negative target (CCW from home) is encoded correctly."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_MOVE_TO),
                            int(ResultCode.OK))
        self.m.move_to(target_step=-800, steps_per_sec=200, timeout=1.0)
        _, target, _ = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(target, -800)

    def test_run_sends_direction_and_speed(self):
        """run() sends CMD_MOTOR_RUN with motor_id, direction, speed."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_RUN),
                            int(ResultCode.OK))
        result = self.m.run(direction=Direction.CW,
                            steps_per_sec=1000, timeout=1.0)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_RUN)
        motor_id, direction, speed = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(direction, int(Direction.CW))
        self.assertEqual(speed, 1000)
        self.assertEqual(result, ResultCode.OK)

    def test_stop_sends_cmd_and_receives_ack(self):
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_STOP),
                            int(ResultCode.OK))
        result = self.m.stop(timeout=1.0)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_STOP)
        self.assertEqual(result, ResultCode.OK)

    def test_set_speed_while_running(self):
        """set_speed() updates speed mid-move and receives ACK."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_SET_SPEED),
                            int(ResultCode.OK))
        result = self.m.set_speed(steps_per_sec=2000, timeout=1.0)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_SET_SPEED)
        motor_id, speed = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(speed, 2000)
        self.assertEqual(result, ResultCode.OK)


class TestMotorDoneAndState(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()
        self.m = self.api.motor(0)

    def test_wait_done_unblocked_by_motor_done_event(self):
        """wait_done() blocks until RSP_MOTOR_DONE arrives."""
        # Start a move (ACK it immediately)
        self.t.inject(MsgType.RSP_MOTOR_ACK,
                      0, int(MsgType.CMD_MOTOR_MOVE), int(ResultCode.OK))
        self.m.move(steps=3200, direction=Direction.CW,
                    steps_per_sec=800, timeout=0.1)

        # Inject completion after a short delay
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_DONE,
                            0, 3200)   # motor_id, final_position
        done = self.m.wait_done(timeout=1.0)

        self.assertTrue(done)
        self.assertEqual(self.m.position, 3200)

    def test_wait_done_timeout_returns_false(self):
        done = self.m.wait_done(timeout=0.05)
        self.assertFalse(done)

    def test_on_done_callback_invoked(self):
        """on_done() callback receives the Motor instance."""
        cb = MagicMock()
        self.m.on_done(cb)
        self.t.inject(MsgType.RSP_MOTOR_DONE, 0, 1600)
        cb.assert_called_once_with(self.m)

    def test_position_updated_on_done(self):
        """Final position is updated when RSP_MOTOR_DONE is received."""
        self.t.inject(MsgType.RSP_MOTOR_DONE, 0, 6400)
        self.assertEqual(self.m.position, 6400)

    def test_get_state_returns_motor_state(self):
        """get_state() sends CMD and returns a MotorState snapshot."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_STATE,
                            0,                         # motor_id
                            int(MotorStateCode.IDLE),  # state
                            1600,                      # position
                            800)                       # steps_per_sec
        state = self.m.get_state(timeout=1.0)

        self.assertIsNotNone(state)
        self.assertIsInstance(state, MotorState)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_GET_STATE)
        self.assertEqual(state.motor_id, 0)
        self.assertEqual(state.state, MotorStateCode.IDLE)
        self.assertEqual(state.position, 1600)
        self.assertEqual(state.steps_per_sec, 800)

    def test_get_state_running(self):
        """get_state() correctly reflects RUNNING state."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_STATE,
                            0, int(MotorStateCode.RUNNING), 800, 1200)
        state = self.m.get_state(timeout=1.0)
        self.assertEqual(state.state, MotorStateCode.RUNNING)

    def test_get_state_fault(self):
        """get_state() correctly reflects FAULT state."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_STATE,
                            0, int(MotorStateCode.FAULT), 0, 0)
        state = self.m.get_state(timeout=1.0)
        self.assertEqual(state.state, MotorStateCode.FAULT)

    def test_get_state_timeout_returns_none(self):
        state = self.m.get_state(timeout=0.05)
        self.assertIsNone(state)


class TestMotorFaultAndNack(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()
        self.m = self.api.motor(0)

    def test_async_fault_event_triggers_callback(self):
        """RSP_MOTOR_FAULT invokes the on_fault callback with motor and code."""
        fault_events = []
        self.m.on_fault(lambda motor, code: fault_events.append(
            (motor.id, code)))

        self.t.inject(MsgType.RSP_MOTOR_FAULT,
                      0,     # motor_id
                      0x05)  # fault_code (driver over-current)

        self.assertEqual(len(fault_events), 1)
        self.assertEqual(fault_events[0], (0, 0x05))

    def test_clear_fault_sends_command_and_receives_ack(self):
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_CLEAR_FAULT),
                            int(ResultCode.OK))
        result = self.m.clear_fault(timeout=1.0)
        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_CLEAR_FAULT)
        self.assertEqual(result, ResultCode.OK)

    def test_nack_response_surfaces_as_error_result_code(self):
        """RSP_MOTOR_NACK returns the error result code, not OK."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_NACK,
                            0,                         # motor_id
                            int(MsgType.CMD_MOTOR_RUN),
                            int(ResultCode.ERR_FAULT), # result
                            0x01)                      # detail
        result = self.m.run(direction=Direction.CW,
                            steps_per_sec=500, timeout=1.0)
        self.assertEqual(result, ResultCode.ERR_FAULT)

    def test_fault_callback_exception_does_not_crash(self):
        def bad_cb(motor, code):
            raise RuntimeError("fault handler crash")
        self.m.on_fault(bad_cb)
        # Should not propagate the exception
        self.t.inject(MsgType.RSP_MOTOR_FAULT, 0, 1)


class TestMotorPositionStream(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()
        self.m = self.api.motor(0)

    def test_start_position_stream_sends_motor_id_and_rate(self):
        """start_position_stream() sends CMD with motor_id and rate_hz."""
        cb = MagicMock()
        self.m.start_position_stream(rate_hz=50, callback=cb)

        self.assertEqual(self.t.last_sent.msg_type,
                         MsgType.CMD_MOTOR_STREAM_POS_START)
        motor_id, rate = FrameCodec.unpack(self.t.last_sent)
        self.assertEqual(motor_id, 0)
        self.assertEqual(rate, 50)

    def test_position_callback_invoked_on_each_update(self):
        """Each injected RSP_MOTOR_POSITION calls the callback."""
        positions = []
        self.m.start_position_stream(rate_hz=50,
            callback=lambda m, p: positions.append(p))

        for pos in [100, 200, 300]:
            self.t.inject(MsgType.RSP_MOTOR_POSITION, 0, pos)

        self.assertEqual(positions, [100, 200, 300])

    def test_stop_position_stream_sends_command(self):
        cb = MagicMock()
        self.m.start_position_stream(rate_hz=50, callback=cb)
        self.m.stop_position_stream()

        self.assertEqual(self.t.sent_frames[-1].msg_type,
                         MsgType.CMD_MOTOR_STREAM_POS_STOP)
        motor_id, = FrameCodec.unpack(self.t.sent_frames[-1])
        self.assertEqual(motor_id, 0)

    def test_no_callback_after_stop_position_stream(self):
        """Position updates after stop are silently ignored."""
        cb = MagicMock()
        self.m.start_position_stream(rate_hz=50, callback=cb)
        self.m.stop_position_stream()
        self.t.inject(MsgType.RSP_MOTOR_POSITION, 0, 999)
        cb.assert_not_called()

    def test_position_property_updated_by_stream(self):
        """The .position property tracks streamed updates."""
        cb = MagicMock()
        self.m.start_position_stream(rate_hz=50, callback=cb)
        self.t.inject(MsgType.RSP_MOTOR_POSITION, 0, 4800)
        self.assertEqual(self.m.position, 4800)


# ═══════════════════════════════════════════════════════════════
# Multi-motor isolation tests
# ═══════════════════════════════════════════════════════════════

class TestMultiMotorIsolation(unittest.TestCase):
    """
    Verify that responses addressed to motor N are not routed
    to motor M. This is critical when driving 4+ axes simultaneously.
    """

    def setUp(self):
        self.api, self.t = make_api()
        self.m0 = self.api.motor(0)
        self.m1 = self.api.motor(1)
        self.m2 = self.api.motor(2)
        self.m3 = self.api.motor(3)

    def test_done_event_for_motor_1_does_not_trigger_motor_0(self):
        """RSP_MOTOR_DONE for motor 1 does not set motor 0's done event."""
        self.t.inject(MsgType.RSP_MOTOR_DONE, 1, 3200)

        self.assertFalse(self.m0._done_event.is_set())
        self.assertTrue(self.m1._done_event.is_set())

    def test_ack_for_motor_2_does_not_resolve_motor_3_pending(self):
        """RSP_MOTOR_ACK for motor 2 is not delivered to motor 3's pending."""
        # Register pending for motor 3
        from robotics.robotics_api import _PendingRequest
        pending_m3 = _PendingRequest(MsgType.RSP_MOTOR_ACK, timeout=0.2)
        self.api._pending.register(
            (MsgType.RSP_MOTOR_ACK, 3), pending_m3)

        # Inject ACK for motor 2
        self.t.inject(MsgType.RSP_MOTOR_ACK,
                      2, int(MsgType.CMD_MOTOR_ENABLE),
                      int(ResultCode.OK))

        # Motor 3's pending should still be waiting
        result = pending_m3.wait()
        self.assertIsNone(result)   # timed out — not resolved

    def test_position_stream_for_motor_1_does_not_update_motor_0(self):
        """Streamed position for motor 1 is not credited to motor 0."""
        cb0 = MagicMock()
        cb1 = MagicMock()
        self.m0.start_position_stream(rate_hz=10, callback=cb0)
        self.m1.start_position_stream(rate_hz=10, callback=cb1)

        self.t.inject(MsgType.RSP_MOTOR_POSITION, 1, 9999)

        cb0.assert_not_called()
        cb1.assert_called_once_with(self.m1, 9999)
        self.assertEqual(self.m0.position, 0)
        self.assertEqual(self.m1.position, 9999)

    def test_fault_for_motor_3_only_fires_motor_3_callback(self):
        """Async fault for motor 3 is not delivered to motors 0, 1, 2."""
        faults = {i: [] for i in range(4)}
        for i, m in enumerate([self.m0, self.m1, self.m2, self.m3]):
            mid = i
            m.on_fault(lambda motor, code, mid=mid:
                        faults[mid].append(code))

        self.t.inject(MsgType.RSP_MOTOR_FAULT, 3, 0x02)

        self.assertEqual(faults[0], [])
        self.assertEqual(faults[1], [])
        self.assertEqual(faults[2], [])
        self.assertEqual(faults[3], [0x02])

    def test_simultaneous_moves_all_four_motors(self):
        """All four motors can have concurrent pending move ACKs."""
        results = {}

        def do_move(motor_id):
            m = self.api.motor(motor_id)
            self.t.inject_after(
                INJECT_DELAY * (motor_id + 1),
                MsgType.RSP_MOTOR_ACK,
                motor_id,
                int(MsgType.CMD_MOTOR_MOVE),
                int(ResultCode.OK)
            )
            results[motor_id] = m.move(
                steps=800, direction=Direction.CW,
                steps_per_sec=400, timeout=1.0)

        threads = [threading.Thread(target=do_move, args=(i,))
                   for i in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=2.0)

        for i in range(4):
            self.assertEqual(results[i], ResultCode.OK,
                             f"Motor {i} move failed")


# ═══════════════════════════════════════════════════════════════
# System-level tests
# ═══════════════════════════════════════════════════════════════

class TestPingPong(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    def test_ping_returns_rtt_milliseconds(self):
        """ping() sends CMD_PING and returns a non-negative RTT."""
        def _respond():
            time.sleep(INJECT_DELAY)
            # Extract the echoed timestamp from the sent frame
            sent = self.t.last_sent
            if sent:
                (ts,) = FrameCodec.unpack(sent)
                self.t.inject(MsgType.RSP_PONG, ts, 0)

        thread = threading.Thread(target=_respond, daemon=True)
        thread.start()

        rtt = self.api.ping(timeout=1.0)
        thread.join(timeout=1.0)

        self.assertIsNotNone(rtt)
        self.assertGreaterEqual(rtt, 0)

    def test_ping_sends_cmd_ping(self):
        """ping() transmits a CMD_PING frame."""
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_PONG, 0, 12345)
        self.api.ping(timeout=1.0)
        self.assertEqual(self.t.sent_frames[0].msg_type, MsgType.CMD_PING)

    def test_ping_timeout_returns_none(self):
        rtt = self.api.ping(timeout=0.05)
        self.assertIsNone(rtt)


class TestUnsolicitedError(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    def test_rsp_error_is_handled_without_crash(self):
        """An unsolicited RSP_ERROR from firmware is logged, not raised."""
        # Inject an error frame — should not raise
        self.t.inject(MsgType.RSP_ERROR, 0x01, 0x00)

    def test_rsp_error_does_not_corrupt_pending_requests(self):
        """An RSP_ERROR does not accidentally resolve a pending IMU request."""
        from robotics.robotics_api import _PendingRequest
        req = _PendingRequest(MsgType.RSP_IMU_DATA, timeout=0.1)
        self.api._pending.register(MsgType.RSP_IMU_DATA, req)

        self.t.inject(MsgType.RSP_ERROR, 0x02, 0x00)

        result = req.wait()
        self.assertIsNone(result)   # still unresolved


class TestSequenceNumberBehaviour(unittest.TestCase):

    def setUp(self):
        self.api, self.t = make_api()

    def test_sequence_numbers_increment_per_command(self):
        """Each send() call increments the seq_num by 1."""
        for _ in range(5):
            self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_WHO_AM_I,
                                0x68)
            self.api.imu.who_am_i(timeout=0.5)

        seq_nums = [f.seq_num for f in self.t.sent_frames]
        # Should be 0, 1, 2, 3, 4
        self.assertEqual(seq_nums, list(range(5)))

    def test_sequence_number_wraps_at_255(self):
        """seq_num wraps from 255 back to 0 without error."""
        seq = _SeqGen()
        for _ in range(256):
            seq.next()
        # After 256 calls (0-255), next call should wrap to 0
        self.assertEqual(seq.next(), 0)


# ═══════════════════════════════════════════════════════════════
# Integration scenarios
# ═══════════════════════════════════════════════════════════════

class TestIntegrationScenarios(unittest.TestCase):
    """
    End-to-end scenarios that exercise multiple peripherals
    interacting — closer to real application code.
    """

    def setUp(self):
        self.api, self.t = make_api()

    def test_configure_imu_then_read(self):
        """Full IMU setup sequence followed by a data read."""
        # Set gyro FS
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_CONFIG_ACK,
                            int(MsgType.CMD_IMU_SET_GYRO_FS),
                            int(ResultCode.OK))
        ack = self.api.imu.set_gyro_fs(GyroFS.FS_500, timeout=1.0)
        self.assertEqual(ack.result_code, ResultCode.OK)

        # Set DLPF
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_CONFIG_ACK,
                            int(MsgType.CMD_IMU_SET_DLPF),
                            int(ResultCode.OK))
        ack = self.api.imu.set_dlpf(DLPF.HZ_44, timeout=1.0)
        self.assertEqual(ack.result_code, ResultCode.OK)

        # Read data
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_IMU_DATA,
                            0.0, 0.0, 9.81, 0.0, 0.0, 0.0, 23.0)
        data = self.api.imu.read(timeout=1.0)
        self.assertAlmostEqual(data.accel_z, 9.81, places=3)
        self.assertEqual(len(self.t.sent_frames), 3)

    def test_light_gates_motor_stop(self):
        """
        Simulates: motor running → light goes dark → motor stops.
        """
        m0 = self.api.motor(0)

        # Start motor
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                            0, int(MsgType.CMD_MOTOR_RUN),
                            int(ResultCode.OK))
        result = m0.run(direction=Direction.CW,
                        steps_per_sec=800, timeout=1.0)
        self.assertEqual(result, ResultCode.OK)

        # Enable light interrupt
        self.t.inject_after(INJECT_DELAY, MsgType.RSP_ACK,
                            0, int(ResultCode.OK))
        self.api.light.enable_interrupt(timeout=1.0)

        # Light goes dark (threshold event arrives)
        stop_issued = threading.Event()

        def on_dark(state):
            if state == LightState.BELOW_THRESHOLD:
                self.t.inject_after(0, MsgType.RSP_MOTOR_ACK,
                                    0, int(MsgType.CMD_MOTOR_STOP),
                                    int(ResultCode.OK))
                stop_issued.set()

        self.api.light.on_threshold(on_dark)
        self.t.inject(MsgType.RSP_LIGHT_EVENT,
                      int(LightState.BELOW_THRESHOLD))

        self.assertTrue(stop_issued.wait(timeout=0.5))

    def test_imu_streaming_while_motor_runs(self):
        """
        IMU streaming and motor position streaming can run concurrently
        without frame cross-contamination.
        """
        m0 = self.api.motor(0)
        imu_samples = []
        pos_samples = []

        self.api.imu.start_stream(rate_hz=50,
                                   callback=imu_samples.append)
        m0.start_position_stream(rate_hz=50,
            callback=lambda m, p: pos_samples.append(p))

        # Interleave IMU and position responses
        for i in range(5):
            self.t.inject(MsgType.RSP_IMU_DATA,
                          float(i), 0.0, 9.81, 0.0, 0.0, 0.0, 25.0)
            self.t.inject(MsgType.RSP_MOTOR_POSITION, 0, i * 100)

        self.assertEqual(len(imu_samples), 5)
        self.assertEqual(len(pos_samples), 5)
        self.assertAlmostEqual(imu_samples[3].accel_x, 3.0, places=4)
        self.assertEqual(pos_samples[4], 400)

    def test_imu_self_test_before_enabling_motors(self):
        """
        Typical startup: verify IMU health, then enable all motors.
        """
        # Self-test passes
        self.t.inject_after(INJECT_DELAY,
                            MsgType.RSP_IMU_SELF_TEST_RESULT,
                            1, 1, 1, 1, 1, 1, 1)
        result = self.api.imu.self_test(timeout=1.0)
        self.assertTrue(result.passed)

        # Enable four motors
        for motor_id in range(4):
            self.t.inject_after(INJECT_DELAY, MsgType.RSP_MOTOR_ACK,
                                motor_id,
                                int(MsgType.CMD_MOTOR_ENABLE),
                                int(ResultCode.OK))
            rc = self.api.motor(motor_id).enable(timeout=1.0)
            self.assertEqual(rc, ResultCode.OK,
                             f"Motor {motor_id} enable failed")


if __name__ == '__main__':
    unittest.main(verbosity=2)
