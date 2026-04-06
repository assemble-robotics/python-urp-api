# frame_codec.py
# Encode Python values into binary frames and decode incoming bytes.

import struct
from dataclasses import dataclass
from typing import Optional
from .protocol import (
    FRAME_START_BYTE_0, FRAME_START_BYTE_1,
    FRAME_HEADER_SIZE, MAX_PAYLOAD_SIZE,
    MsgType, PAYLOAD_FMT, crc16
)

@dataclass
class Frame:
    msg_type:  MsgType
    seq_num:   int           # 0-255, wraps
    payload:   bytes

    def __repr__(self):
        return (f"Frame(type={self.msg_type.name}, "
                f"seq={self.seq_num}, "
                f"payload_len={len(self.payload)})")


class FrameCodec:
    """
    Stateful byte-stream decoder. Feed incoming bytes via push(),
    and call pop_frame() to retrieve completed frames.
    Encodes outgoing messages via encode().
    """

    def __init__(self):
        self._buf = bytearray()
        self._frames: list[Frame] = []

    # ── Encoding ─────────────────────────────────────────────

    @staticmethod
    def encode(msg_type: MsgType, seq_num: int,
               *payload_fields) -> bytes:
        """
        Pack payload_fields according to the protocol format string
        for msg_type, wrap in a framed packet, and return bytes
        ready to write to the serial port.

        Example:
            FrameCodec.encode(MsgType.CMD_MOTOR_STOP, seq, 2)
        """
        fmt = PAYLOAD_FMT.get(msg_type, '')
        payload = struct.pack(fmt, *payload_fields) if fmt else b''

        if len(payload) > MAX_PAYLOAD_SIZE:
            raise ValueError(
                f"Payload {len(payload)} bytes exceeds MAX_PAYLOAD_SIZE")

        header_no_crc = struct.pack('<BBBBH',
            FRAME_START_BYTE_0,
            FRAME_START_BYTE_1,
            int(msg_type),
            seq_num & 0xFF,
            len(payload)
        )
        body = header_no_crc + payload
        crc  = crc16(body)
        return body + struct.pack('<H', crc)

    # ── Decoding ─────────────────────────────────────────────

    def push(self, data: bytes) -> None:
        """
        Feed raw bytes from the serial port into the decoder.
        Completed frames become available via pop_frame().
        """
        self._buf.extend(data)
        self._parse()

    def pop_frame(self) -> Optional[Frame]:
        """Return the oldest complete frame, or None."""
        return self._frames.pop(0) if self._frames else None

    def _parse(self) -> None:
        while len(self._buf) >= FRAME_HEADER_SIZE:
            # Scan for start sequence
            if not (self._buf[0] == FRAME_START_BYTE_0 and
                    self._buf[1] == FRAME_START_BYTE_1):
                self._buf.pop(0)
                continue

            msg_type_byte = self._buf[2]
            seq_num       = self._buf[3]
            pay_len       = struct.unpack_from('<H', self._buf, 4)[0]
            total_len     = FRAME_HEADER_SIZE + pay_len

            if len(self._buf) < total_len:
                break  # Wait for more bytes

            frame_bytes = bytes(self._buf[:total_len])
            recv_crc    = struct.unpack_from('<H', frame_bytes,
                                             total_len - 2)[0]
            calc_crc    = crc16(frame_bytes[:-2])

            if recv_crc != calc_crc:
                # CRC mismatch — discard start byte and resync
                self._buf.pop(0)
                continue

            payload = frame_bytes[6:total_len - 2]

            try:
                msg_type = MsgType(msg_type_byte)
            except ValueError:
                msg_type = msg_type_byte  # Unknown type, pass through raw

            self._frames.append(Frame(msg_type, seq_num, payload))
            del self._buf[:total_len]

    @staticmethod
    def unpack(frame: Frame) -> tuple:
        """
        Unpack frame payload into Python values according to
        the protocol format string. Returns a tuple of values.
        """
        fmt = PAYLOAD_FMT.get(frame.msg_type)
        if not fmt or not frame.payload:
            return ()
        return struct.unpack(fmt, frame.payload)