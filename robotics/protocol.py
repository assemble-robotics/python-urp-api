# protocol.py  — full revised version

import struct
from enum import IntEnum

FRAME_START_BYTE_0 = 0xAA
FRAME_START_BYTE_1 = 0x55
FRAME_HEADER_SIZE  = 8
MAX_PAYLOAD_SIZE   = 255


class MsgType(IntEnum):
    # ── IMU commands (host → STM32) ──────────────────────────
    CMD_IMU_READ            = 0x10  # Request full sample (accel+gyro+temp)
    CMD_IMU_READ_ACCEL      = 0x11  # Request accel axes only
    CMD_IMU_READ_GYRO       = 0x12  # Request gyro axes only
    CMD_IMU_READ_TEMP       = 0x13  # Request temperature only
    CMD_IMU_STREAM_START    = 0x14  # Start streaming at rate_hz
    CMD_IMU_STREAM_STOP     = 0x15  # Stop streaming
    CMD_IMU_SLEEP           = 0x16  # Enter low-power sleep
    CMD_IMU_WAKE            = 0x17  # Wake from sleep
    CMD_IMU_SET_GYRO_FS     = 0x18  # Set gyro full-scale range
    CMD_IMU_SET_ACCEL_FS    = 0x19  # Set accel full-scale range
    CMD_IMU_SET_DLPF        = 0x1A  # Set digital low-pass filter
    CMD_IMU_SET_SAMPLE_DIV  = 0x1B  # Set sample rate divider
    CMD_IMU_SELF_TEST       = 0x1C  # Run hardware self-test
    CMD_IMU_WHO_AM_I        = 0x1D  # Read WHO_AM_I register

    # ── IMU responses (STM32 → host) ─────────────────────────
    RSP_IMU_DATA            = 0x90  # Full sample: accel+gyro+temp
    RSP_IMU_ACCEL           = 0x91  # Accel axes only
    RSP_IMU_GYRO            = 0x92  # Gyro axes only
    RSP_IMU_TEMP            = 0x93  # Temperature only
    RSP_IMU_CONFIG_ACK      = 0x94  # Config write confirmed
    RSP_IMU_SELF_TEST_RESULT= 0x95  # Pass/fail + axis detail
    RSP_IMU_WHO_AM_I        = 0x96  # Device identity byte

    # ── Light sensor commands (host → STM32) ─────────────────
    CMD_LIGHT_ENABLE_IRQ    = 0x20  # Enable EXTI threshold interrupt
    CMD_LIGHT_DISABLE_IRQ   = 0x21  # Disable EXTI threshold interrupt
    CMD_LIGHT_READ_STATE    = 0x22  # Poll current DO pin state

    # ── Light sensor responses (STM32 → host) ────────────────
    RSP_LIGHT_STATE         = 0xA0  # Response to CMD_LIGHT_READ_STATE
    RSP_LIGHT_EVENT         = 0xA1  # Async: threshold crossing occurred

    # ── Motor commands (host → STM32) ────────────────────────
    CMD_MOTOR_MOVE          = 0x30  # Relative move N microsteps
    CMD_MOTOR_MOVE_TO       = 0x31  # Absolute move to position
    CMD_MOTOR_RUN           = 0x32  # Run continuously
    CMD_MOTOR_STOP          = 0x33  # Stop immediately
    CMD_MOTOR_ENABLE        = 0x34  # Assert EN pin (energise coils)
    CMD_MOTOR_DISABLE       = 0x35  # Deassert EN pin (coils off)
    CMD_MOTOR_SET_HOME      = 0x36  # Zero position counter
    CMD_MOTOR_SET_SPEED     = 0x37  # Change speed while running
    CMD_MOTOR_GET_STATE     = 0x38  # Request state snapshot
    CMD_MOTOR_CLEAR_FAULT   = 0x39  # Clear fault flag
    CMD_MOTOR_STREAM_POS_START = 0x3A  # Start streaming position
    CMD_MOTOR_STREAM_POS_STOP  = 0x3B  # Stop streaming position

    # ── Motor responses (STM32 → host) ───────────────────────
    RSP_MOTOR_ACK           = 0xB0  # Command accepted
    RSP_MOTOR_NACK          = 0xB1  # Command rejected + error code
    RSP_MOTOR_DONE          = 0xB2  # Async: move completed
    RSP_MOTOR_STATE         = 0xB3  # State snapshot (pos, speed, state)
    RSP_MOTOR_FAULT         = 0xB4  # Async: fault condition detected
    RSP_MOTOR_POSITION      = 0xB5  # Streamed position update

    # ── System ───────────────────────────────────────────────
    CMD_PING                = 0x7E
    RSP_PONG                = 0xFE
    RSP_ACK                 = 0x80  # Generic command acknowledged
    RSP_NACK                = 0x81  # Generic command rejected
    RSP_ERROR               = 0xFF  # Unsolicited firmware fault


class GyroFS(IntEnum):
    FS_250  = 0   # ±250  °/s
    FS_500  = 1   # ±500  °/s
    FS_1000 = 2   # ±1000 °/s
    FS_2000 = 3   # ±2000 °/s


class AccelFS(IntEnum):
    FS_2G   = 0   # ±2g
    FS_4G   = 1   # ±4g
    FS_8G   = 2   # ±8g
    FS_16G  = 3   # ±16g


class DLPF(IntEnum):
    HZ_260 = 0
    HZ_184 = 1
    HZ_94  = 2
    HZ_44  = 3
    HZ_21  = 4
    HZ_10  = 5
    HZ_5   = 6


class Direction(IntEnum):
    CW  = 0
    CCW = 1


class LightState(IntEnum):
    ABOVE_THRESHOLD = 0   # DO = LOW  (strong light)
    BELOW_THRESHOLD = 1   # DO = HIGH (weak/dark)


class MotorStateCode(IntEnum):
    IDLE    = 0
    RUNNING = 1
    FAULT   = 2


class ResultCode(IntEnum):
    OK          = 0x00
    ERR_BUSY    = 0x01
    ERR_PARAM   = 0x02
    ERR_TIMEOUT = 0x03
    ERR_IO      = 0x04
    ERR_FAULT   = 0x05


# ── Payload format strings (little-endian) ───────────────────
PAYLOAD_FMT = {
    # IMU commands
    MsgType.CMD_IMU_READ:           '',
    MsgType.CMD_IMU_READ_ACCEL:     '',
    MsgType.CMD_IMU_READ_GYRO:      '',
    MsgType.CMD_IMU_READ_TEMP:      '',
    MsgType.CMD_IMU_STREAM_START:   '<H',      # rate_hz
    MsgType.CMD_IMU_STREAM_STOP:    '',
    MsgType.CMD_IMU_SLEEP:          '',
    MsgType.CMD_IMU_WAKE:           '',
    MsgType.CMD_IMU_SET_GYRO_FS:    '<B',      # GyroFS
    MsgType.CMD_IMU_SET_ACCEL_FS:   '<B',      # AccelFS
    MsgType.CMD_IMU_SET_DLPF:       '<B',      # DLPF
    MsgType.CMD_IMU_SET_SAMPLE_DIV: '<B',      # 0-255
    MsgType.CMD_IMU_SELF_TEST:      '',
    MsgType.CMD_IMU_WHO_AM_I:       '',

    # IMU responses
    MsgType.RSP_IMU_DATA:           '<fffffff',  # ax ay az gx gy gz temp_c
    MsgType.RSP_IMU_ACCEL:          '<fff',      # ax ay az
    MsgType.RSP_IMU_GYRO:           '<fff',      # gx gy gz
    MsgType.RSP_IMU_TEMP:           '<f',        # temp_c
    MsgType.RSP_IMU_CONFIG_ACK:     '<BB',       # cmd_type, result
    MsgType.RSP_IMU_SELF_TEST_RESULT:'<BBBBBBB', # pass, ax ay az gx gy gz (0/1 each)
    MsgType.RSP_IMU_WHO_AM_I:       '<B',        # device_id (expected 0x68)

    # Light commands
    MsgType.CMD_LIGHT_ENABLE_IRQ:   '',
    MsgType.CMD_LIGHT_DISABLE_IRQ:  '',
    MsgType.CMD_LIGHT_READ_STATE:   '',

    # Light responses
    MsgType.RSP_LIGHT_STATE:        '<B',        # LightState
    MsgType.RSP_LIGHT_EVENT:        '<B',        # LightState

    # Motor commands
    MsgType.CMD_MOTOR_MOVE:         '<BIBI',     # motor_id, steps, dir, steps_per_sec
    MsgType.CMD_MOTOR_MOVE_TO:      '<BiI',      # motor_id, target_step, steps_per_sec
    MsgType.CMD_MOTOR_RUN:          '<BBI',      # motor_id, dir, steps_per_sec
    MsgType.CMD_MOTOR_STOP:         '<B',        # motor_id
    MsgType.CMD_MOTOR_ENABLE:       '<B',        # motor_id
    MsgType.CMD_MOTOR_DISABLE:      '<B',        # motor_id
    MsgType.CMD_MOTOR_SET_HOME:     '<B',        # motor_id
    MsgType.CMD_MOTOR_SET_SPEED:    '<BI',       # motor_id, steps_per_sec
    MsgType.CMD_MOTOR_GET_STATE:    '<B',        # motor_id
    MsgType.CMD_MOTOR_CLEAR_FAULT:  '<B',        # motor_id
    MsgType.CMD_MOTOR_STREAM_POS_START: '<BH',   # motor_id, rate_hz
    MsgType.CMD_MOTOR_STREAM_POS_STOP:  '<B',    # motor_id

    # Motor responses
    MsgType.RSP_MOTOR_ACK:          '<BBB',      # motor_id, cmd_type, result
    MsgType.RSP_MOTOR_NACK:         '<BBBB',     # motor_id, cmd_type, result, detail
    MsgType.RSP_MOTOR_DONE:         '<Bi',       # motor_id, final_position
    MsgType.RSP_MOTOR_STATE:        '<BBiI',     # motor_id, state, position, steps_per_sec
    MsgType.RSP_MOTOR_FAULT:        '<BB',       # motor_id, fault_code
    MsgType.RSP_MOTOR_POSITION:     '<Bi',       # motor_id, current_position

    # System
    MsgType.CMD_PING:               '<I',        # timestamp_ms
    MsgType.RSP_PONG:               '<II',       # echoed_ts, stm32_uptime_ms
    MsgType.RSP_ACK:                '<BB',       # seq_num, result
    MsgType.RSP_NACK:               '<BBB',      # seq_num, result, detail
    MsgType.RSP_ERROR:              '<BB',       # error_code, context
}


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = (crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc