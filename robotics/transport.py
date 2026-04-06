# transport.py
# Serial port management and background read thread.

import threading
import serial
import time
import logging
from typing import Optional, Callable
from .frame_codec import FrameCodec, Frame
from .protocol import MsgType

log = logging.getLogger(__name__)


class SerialTransport:
    """
    Opens a serial port, runs a background reader thread that
    feeds bytes into a FrameCodec, and dispatches completed
    frames to registered handlers.

    Usage:
        transport = SerialTransport('/dev/ttyACM0', baud=921600)
        transport.register_handler(MsgType.RSP_IMU_DATA, my_fn)
        transport.start()
        transport.send(MsgType.CMD_PING, seq, timestamp_ms)
        transport.stop()
    """

    READ_CHUNK = 256   # bytes per serial read call

    def __init__(self, port: str, baud: int = 921600,
                 read_timeout: float = 0.05):
        self._port   = port
        self._baud   = baud
        self._serial: Optional[serial.Serial] = None
        self._codec  = FrameCodec()
        self._handlers: dict[MsgType, list[Callable]] = {}
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._read_timeout = read_timeout
        self._write_lock = threading.Lock()

    # ── Lifecycle ────────────────────────────────────────────

    def start(self) -> None:
        self._serial = serial.Serial(
            self._port, self._baud,
            timeout=self._read_timeout
        )
        self._running = True
        self._thread  = threading.Thread(
            target=self._read_loop,
            name='serial-rx',
            daemon=True
        )
        self._thread.start()
        log.info("SerialTransport started on %s @ %d baud",
                 self._port, self._baud)

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._serial and self._serial.is_open:
            self._serial.close()
        log.info("SerialTransport stopped")

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *_):
        self.stop()

    # ── Sending ──────────────────────────────────────────────

    def send(self, msg_type: MsgType, seq_num: int,
             *payload_fields) -> None:
        """
        Encode and write one frame to the serial port.
        Thread-safe — may be called from any thread.
        """
        frame_bytes = FrameCodec.encode(msg_type, seq_num,
                                        *payload_fields)
        with self._write_lock:
            self._serial.write(frame_bytes)

    # ── Receiving ────────────────────────────────────────────

    def register_handler(self, msg_type: MsgType,
                         fn: Callable[[Frame], None]) -> None:
        """
        Register a callback for a specific message type.
        Multiple handlers per type are supported.
        Called from the reader thread — keep handlers short.
        """
        self._handlers.setdefault(msg_type, []).append(fn)

    def unregister_handler(self, msg_type: MsgType,
                            fn: Callable) -> None:
        if msg_type in self._handlers:
            self._handlers[msg_type].discard(fn)

    def _read_loop(self) -> None:
        while self._running:
            try:
                data = self._serial.read(self.READ_CHUNK)
                if data:
                    self._codec.push(data)
                    while (frame := self._codec.pop_frame()):
                        self._dispatch(frame)
            except serial.SerialException as exc:
                log.error("Serial read error: %s", exc)
                time.sleep(0.1)

    def _dispatch(self, frame: Frame) -> None:
        handlers = self._handlers.get(frame.msg_type, [])
        for handler in handlers:
            try:
                handler(frame)
            except Exception:
                log.exception("Handler error for %s", frame.msg_type)