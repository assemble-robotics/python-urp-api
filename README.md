# python-urp-api

A Python host-side API for communicating with an STM32F429-based robotics
controller over a serial connection. The STM32 runs FreeRTOS and manages
three classes of peripheral: an MPU-6050 IMU (accelerometer + gyroscope),
an LM393 photoresistor light sensor, and one or more 17HS19-2004S1 bipolar
stepper motors driven through industry-standard STEP/DIR/EN driver ICs.

This library handles all binary framing, CRC verification, request/response
correlation, and thread safety. Application code works exclusively with
Python data classes and method calls — no binary protocol knowledge required.

---

## Table of contents

1. [Architecture overview](#1-architecture-overview)
2. [Package layout](#2-package-layout)
3. [Getting started](#3-getting-started)
4. [Peripheral background](#4-peripheral-background)
   - 4.1 [MPU-6050 IMU](#41-mpu-6050-imu)
   - 4.2 [LM393 light sensor](#42-lm393-light-sensor)
   - 4.3 [Stepper motors](#43-stepper-motors)
5. [RoboticsAPI](#5-roboticsapi)
6. [IMU](#6-imu)
7. [LightSensor](#7-lightsensor)
8. [Motor](#8-motor)
9. [Data classes](#9-data-classes)
10. [Error handling and timeouts](#10-error-handling-and-timeouts)
11. [Threading model](#11-threading-model)
12. [Wire protocol reference](#12-wire-protocol-reference)
13. [Running the tests](#13-running-the-tests)

---

## 1. Architecture overview

```
Your application code
        │
        ▼
  RoboticsAPI          ← single entry point, owns transport
  ├── IMU              ← MPU-6050 proxy
  ├── LightSensor      ← LM393 proxy
  └── Motor (×N)       ← one instance per stepper axis
        │
        ▼
  SerialTransport      ← opens serial port, background reader thread
        │
        ▼
  FrameCodec           ← binary framing, CRC-16 encode/decode
        │
  USB / UART cable
        │
        ▼
  STM32F429 (FreeRTOS)
  ├── serial_task      ← frame reassembly, command dispatch
  ├── sensor_task      ← IMU + light sensor reads
  └── motor_task       ← stepper step/dir/en control via TIM channels
        │
        ├── MPU-6050   (I²C @ up to 400 kHz)
        ├── LM393      (GPIO EXTI interrupt on DO pin)
        └── Stepper drivers × N  (STEP/DIR/EN GPIO + hardware timer)
```

Every write command blocks until the firmware sends back an acknowledgement.
Every read request blocks until the data arrives or a timeout expires.
Asynchronous events (move completion, light threshold crossing, motor faults,
streamed position updates) are delivered via registered callbacks.

---

## 2. Package layout

```
python-urp-api/
├── robotics/
│   ├── __init__.py
│   ├── protocol.py       — MsgType enum, payload format strings, CRC-16
│   ├── frame_codec.py    — FrameCodec: stateful encoder/decoder
│   ├── transport.py      — SerialTransport: serial port + reader thread
│   └── robotics_api.py   — RoboticsAPI, IMU, LightSensor, Motor
└── tests/
    ├── __init__.py
    └── test_robotics_api.py  — 103 unit tests, no hardware required
```

---

## 3. Getting started

### Prerequisites

```
Python 3.10+
pyserial        pip install pyserial
```

No other third-party dependencies. The test suite uses only the standard
library (`unittest`, `unittest.mock`, `threading`).

### Minimal usage example

```python
from robotics.transport import SerialTransport
from robotics.robotics_api import RoboticsAPI
from robotics.protocol import Direction, GyroFS, DLPF

transport = SerialTransport('/dev/ttyACM0', baud=921600)

with RoboticsAPI(transport) as robot:

    # Verify firmware is alive
    rtt = robot.ping()
    print(f"Round-trip time: {rtt:.1f} ms")

    # Configure and read the IMU
    robot.imu.set_gyro_fs(GyroFS.FS_500)
    robot.imu.set_dlpf(DLPF.HZ_44)
    data = robot.imu.read()
    print(f"Accel Z: {data.accel_z:.3f} m/s²")

    # Enable a motor and move it
    m = robot.motor(0)
    m.enable()
    m.move(steps=3200, direction=Direction.CW, steps_per_sec=800)
    m.wait_done(timeout=10.0)
    m.disable()

    # React to light level changes
    robot.light.enable_interrupt()
    robot.light.on_threshold(lambda state: print("Light state:", state.name))
```

### Port names by operating system

| OS      | Typical port name       |
|---------|-------------------------|
| Linux   | `/dev/ttyACM0` or `/dev/ttyUSB0` |
| macOS   | `/dev/cu.usbmodem*`     |
| Windows | `COM3`, `COM4`, etc.    |

The STM32 enumerates as a USB CDC (virtual COM port) device. No driver
installation is required on Linux or macOS. On Windows, ST's VCP driver
may be needed for older boards.

---

## 4. Peripheral background

This section gives you enough hardware context to use the API correctly
without needing to read the datasheets.

### 4.1 MPU-6050 IMU

The MPU-6050 is a combined 3-axis accelerometer and 3-axis gyroscope on a
single chip, communicating with the STM32 over I²C. It measures:

- **Acceleration** on three axes (X, Y, Z) in metres per second squared.
  When the sensor is stationary and flat, Z reads approximately +9.81 m/s²
  (gravity). X and Y read near zero.
- **Angular rate** (rotation speed) on three axes in degrees per second.
  When stationary, all three should read near zero.
- **Die temperature** in degrees Celsius. This reflects the chip's own heat,
  not ambient temperature; it is mainly useful for detecting relative changes
  and compensating gyro drift, not for measuring room temperature.

**Full-scale range** controls the maximum value each sensor can measure
before saturating. A smaller range gives finer resolution; a larger range
accommodates more aggressive motion. You configure these independently for
the accelerometer and gyroscope:

| Gyro range  | Max rotation rate | Best for                    |
|-------------|-------------------|-----------------------------|
| ±250 °/s    | Slow, precise     | Fine positioning            |
| ±500 °/s    | Medium            | General robotics            |
| ±1000 °/s   | Fast              | Agile platforms             |
| ±2000 °/s   | Very fast         | High-speed rotation         |

| Accel range | Max acceleration | Best for                     |
|-------------|-----------------|------------------------------|
| ±2g         | ~19.6 m/s²      | Near-static, precise         |
| ±4g         | ~39.2 m/s²      | General robotics             |
| ±8g         | ~78.5 m/s²      | Moderate impacts             |
| ±16g        | ~157 m/s²       | High-shock environments      |

**DLPF (Digital Low-Pass Filter)** smooths the sensor output by filtering out
high-frequency noise. A narrower bandwidth (lower Hz) produces smoother data
but adds latency; a wider bandwidth is more responsive but noisier. For most
robotics applications, 44 Hz or 94 Hz is a reasonable starting point.

| DLPF setting | Bandwidth | Latency  |
|--------------|-----------|----------|
| HZ_260       | 260 Hz    | ~1 ms    |
| HZ_184       | 184 Hz    | ~2 ms    |
| HZ_94        | 94 Hz     | ~3 ms    |
| HZ_44        | 44 Hz     | ~5 ms    |
| HZ_21        | 21 Hz     | ~8 ms    |
| HZ_10        | 10 Hz     | ~13 ms   |
| HZ_5         | 5 Hz      | ~19 ms   |

**Sample rate** is how frequently the sensor captures a new reading.
The base rate is 1000 Hz when the DLPF is active. A divider of `N` reduces
this: `rate = 1000 / (1 + N)`. So divider 9 gives 100 Hz, divider 99 gives
10 Hz. Higher rates consume more bandwidth on the serial link when streaming.

**Self-test** is a hardware diagnostic that momentarily applies a known
internal force to the sensor elements and verifies the output changes by
the expected amount. It confirms the sensor is mechanically and electrically
healthy. Run it once at startup as a sanity check.

**Sleep mode** powers down most of the chip to save energy. Data registers
stop updating while asleep. Call `wake()` before reading.

### 4.2 LM393 light sensor

The LM393 module pairs a photoresistor (a component whose resistance falls
as light increases) with a comparator IC. The comparator compares the
photoresistor voltage against a threshold set by a small potentiometer on
the module board.

This API uses only the **digital output (DO pin)**, which behaves as a
two-state switch:

- **ABOVE_THRESHOLD** — the ambient light level exceeds the set threshold.
  The DO pin is LOW. The module's status LED is on.
- **BELOW_THRESHOLD** — the ambient light level is below the threshold
  (darkness). The DO pin is HIGH. The module's status LED is off.

The physical threshold is set by turning the potentiometer on the module
board — there is no software control over the threshold level. Turning it
clockwise increases sensitivity (triggers at lower light levels); turning
it counterclockwise decreases sensitivity.

The DO pin is wired to an STM32 GPIO configured as an EXTI (external
interrupt) line. When the light level crosses the threshold, the firmware
fires an interrupt and queues an event. The API surfaces this as either a
blocking `wait_event()` call or an asynchronous `on_threshold()` callback.

You can also poll the current state at any time using `read_state()` without
needing the interrupt to have fired.

### 4.3 Stepper motors

The 17HS19-2004S1 is a NEMA 17 bipolar stepper motor with the following
key characteristics relevant to software:

- **Step angle**: 1.8° per full step, meaning 200 full steps per revolution.
- **Bipolar**: two independent coils (A and B), each driven by an H-bridge
  in the driver IC. The driver reverses current direction through each coil
  in sequence to produce rotation.
- **Rated current**: 2.0 A peak per phase. The driver IC must be current-
  limited to this value or below. Running at 2.0 A continuously generates
  significant heat; a practical running current is ~1.4 A RMS.

**Driver ICs** sit between the STM32 and the motor coils. The STM32 does
not drive the coils directly. Instead, it sends three signals to each driver:

- **STEP**: a pulse train. Each rising edge advances the motor by one
  microstep. The STM32 generates this using a hardware timer channel, so
  the pulse rate is maintained with no CPU involvement per step.
- **DIR**: a logic level that sets the direction of rotation. HIGH = CW,
  LOW = CCW (exact polarity depends on wiring).
- **EN (Enable)**: active-LOW on most driver ICs. When asserted, the driver
  energises the coils and holds the shaft in position (holding torque). When
  deasserted, the coils are unpowered and the shaft can spin freely. Always
  disable motors that are not moving to reduce heat.

**Microstepping** subdivides each full step into smaller increments, giving
smoother motion and finer positioning. Common modes are 1/8, 1/16, and 1/32.
The microstepping mode is set by hardware jumpers or pins on the driver board,
not by this API. If your driver is set to 1/16 microstepping, one revolution
requires 200 × 16 = 3200 microsteps. All step counts and positions in the API
are in microsteps.

**Position tracking** is maintained by the firmware, which counts steps
issued since the last `set_home()` call. The position is a signed integer:
positive values are CW from home, negative are CCW. There is no encoder;
if the motor misses steps (overloaded, commanded too fast), the tracked
position will drift from the actual shaft position. Keep speed and load
within safe limits.

**Torque vs speed**: stepper motors deliver their rated torque at low speeds
and lose torque as speed increases. Beyond a few hundred RPM the motor may
stall. As a practical guideline, start at low speeds and increase gradually.

---

## 5. RoboticsAPI

The top-level entry point. Instantiate once per connection and use as a
context manager to ensure the serial port is always closed cleanly.

```python
from robotics.transport import SerialTransport
from robotics.robotics_api import RoboticsAPI

transport = SerialTransport('/dev/ttyACM0', baud=921600)

with RoboticsAPI(transport) as robot:
    ...
```

### Constructor

```python
RoboticsAPI(transport)
```

`transport` must implement `send(msg_type, seq_num, *fields)` and
`register_handler(msg_type, fn)`. Pass a `SerialTransport` instance for
real hardware or a `MockTransport` (from the test suite) for testing.

### Methods

#### `robot.ping(timeout=1.0) → float | None`

Sends a timestamped ping to the firmware and measures the round-trip time.
Returns the RTT in milliseconds, or `None` if the firmware did not respond
within `timeout` seconds. Use this to verify the connection is alive and to
measure latency before time-critical operations.

```python
rtt = robot.ping()
if rtt is None:
    raise RuntimeError("Firmware not responding")
print(f"Latency: {rtt:.1f} ms")
```

#### `robot.motor(motor_id) → Motor`

Returns the `Motor` proxy for the given axis index. Motor instances are
created lazily and cached. `motor_id` is a zero-based integer corresponding
to the axis numbering configured in the firmware.

```python
m0 = robot.motor(0)   # first axis
m3 = robot.motor(3)   # fourth axis
```

#### `robot.imu` — `IMU` instance (attribute)

Access the IMU proxy directly as an attribute. See [Section 6](#6-imu).

#### `robot.light` — `LightSensor` instance (attribute)

Access the light sensor proxy directly as an attribute.
See [Section 7](#7-lightsensor).

#### `robot.start()` / `robot.stop()`

Open and close the serial port manually. Called automatically when using
the `with` statement. If not using a context manager, always call `stop()`
before the process exits, or the background reader thread will be abandoned.

---

## 6. IMU

Accessed as `robot.imu`. Proxies all communication with the MPU-6050.

### Reads

All read methods send a request to the firmware and block until the response
arrives or `timeout` expires, returning `None` on timeout.

#### `imu.read(timeout=1.0) → IMUData | None`

Request a full sample containing all six axes and temperature.

```python
data = robot.imu.read()
if data is None:
    print("IMU read timed out")
else:
    print(f"accel: {data.accel_x:.3f}, {data.accel_y:.3f}, {data.accel_z:.3f} m/s²")
    print(f"gyro:  {data.gyro_x:.3f}, {data.gyro_y:.3f}, {data.gyro_z:.3f} °/s")
    print(f"temp:  {data.temp_c:.1f} °C")
```

#### `imu.read_accel(timeout=1.0) → AccelData | None`

Request accelerometer axes only. Faster than a full read because fewer
registers are transferred. Returns an `AccelData` with fields `x`, `y`, `z`
in m/s².

#### `imu.read_gyro(timeout=1.0) → GyroData | None`

Request gyroscope axes only. Returns a `GyroData` with fields `x`, `y`, `z`
in degrees per second.

#### `imu.read_temp(timeout=1.0) → float | None`

Request die temperature only. Returns a float in degrees Celsius.

> **Note:** The temperature reflects the chip's own heat, not the environment.
> Use an external sensor for accurate ambient temperature readings.

#### `imu.who_am_i(timeout=1.0) → int | None`

Read the WHO_AM_I identification register. A healthy MPU-6050 always returns
`0x68`. Use this to confirm the device is present and responding correctly
on the I²C bus before sending configuration commands.

```python
device_id = robot.imu.who_am_i()
assert device_id == 0x68, f"Unexpected device ID: {device_id:#x}"
```

#### `imu.self_test(timeout=5.0) → SelfTestResult | None`

Run a hardware self-test on all six axes. The firmware actuates each sensor
element internally and verifies the response is within factory-calibrated
limits. Takes approximately 250 ms on the device.

Returns a `SelfTestResult` with a `passed` boolean and per-axis pass/fail
flags (`accel_x`, `accel_y`, `accel_z`, `gyro_x`, `gyro_y`, `gyro_z`).
Use `timeout=5.0` or longer to allow time for the test to complete.

```python
result = robot.imu.self_test(timeout=5.0)
if not result.passed:
    failing = [ax for ax in ['accel_x','accel_y','accel_z',
                              'gyro_x','gyro_y','gyro_z']
               if not getattr(result, ax)]
    raise RuntimeError(f"IMU self-test failed on: {failing}")
```

### Configuration writes

All configuration methods block for a `ConfigAck` response before returning.
Check `ack.result_code == ResultCode.OK` to confirm the firmware applied the
change. Returns `None` on timeout.

#### `imu.set_gyro_fs(fs: GyroFS, timeout=1.0) → ConfigAck | None`

Set the gyroscope full-scale range. Choose based on the maximum rotation
rate you expect; a smaller range gives finer resolution.

```python
from robotics.protocol import GyroFS
robot.imu.set_gyro_fs(GyroFS.FS_500)   # ±500 °/s
```

Available values: `GyroFS.FS_250`, `FS_500`, `FS_1000`, `FS_2000`.

#### `imu.set_accel_fs(fs: AccelFS, timeout=1.0) → ConfigAck | None`

Set the accelerometer full-scale range.

```python
from robotics.protocol import AccelFS
robot.imu.set_accel_fs(AccelFS.FS_4G)   # ±4g
```

Available values: `AccelFS.FS_2G`, `FS_4G`, `FS_8G`, `FS_16G`.

#### `imu.set_dlpf(dlpf: DLPF, timeout=1.0) → ConfigAck | None`

Set the digital low-pass filter bandwidth. Lower bandwidth = smoother data,
more latency. For most robot control loops, `HZ_44` or `HZ_94` is a good
starting point.

```python
from robotics.protocol import DLPF
robot.imu.set_dlpf(DLPF.HZ_44)
```

Available values: `DLPF.HZ_260`, `HZ_184`, `HZ_94`, `HZ_44`, `HZ_21`,
`HZ_10`, `HZ_5`.

#### `imu.set_sample_rate_div(div: int, timeout=1.0) → ConfigAck | None`

Set the sample rate divider (0–255). Effective rate = 1000 Hz / (1 + div).
Common values:

| `div` | Sample rate |
|-------|-------------|
| 0     | 1000 Hz     |
| 9     | 100 Hz      |
| 19    | 50 Hz       |
| 99    | 10 Hz       |

Raises `ValueError` if `div` is outside 0–255 before any frame is sent.

#### `imu.sleep(timeout=1.0) → ConfigAck | None`

Put the IMU into low-power sleep mode. Data registers stop updating.
Call `wake()` before the next read.

#### `imu.wake(timeout=1.0) → ConfigAck | None`

Wake the IMU from sleep. Allow a short delay (~50 ms) after waking before
reading, to let the sensor stabilise.

### Streaming

Streaming delivers sensor samples continuously at a configured rate without
the application needing to poll. Samples are delivered via callback in the
reader thread — keep callbacks short and non-blocking. Append to a
`collections.deque` or `queue.Queue` and process on a separate thread.

#### `imu.start_stream(rate_hz: int, callback: Callable[[IMUData], None])`

Start streaming full IMU samples at `rate_hz` Hz. The callback receives
an `IMUData` instance for each sample.

```python
import collections
buffer = collections.deque(maxlen=1000)
robot.imu.start_stream(rate_hz=100, callback=buffer.append)
```

#### `imu.stop_stream()`

Stop streaming and clear the callback. Samples arriving after this call
are silently discarded.

#### `imu.on_accel(callback)` / `imu.on_gyro(callback)` / `imu.on_temp(callback)`

Register callbacks for partial (accel-only, gyro-only, or temp-only)
streamed samples. These are independent of the full-sample stream.

---

## 7. LightSensor

Accessed as `robot.light`. Proxies the LM393 digital output.

> **Reminder:** The light threshold is set physically by the potentiometer
> on the LM393 module board. This API cannot change the threshold level.

### Reads

#### `light.read_state(timeout=1.0) → LightState | None`

Poll the current DO pin state. Does not require the interrupt to be enabled.
Returns `LightState.ABOVE_THRESHOLD` (bright) or `LightState.BELOW_THRESHOLD`
(dark).

```python
from robotics.protocol import LightState

state = robot.light.read_state()
if state == LightState.BELOW_THRESHOLD:
    print("It is dark")
```

#### `light.last_state → LightState | None`

The most recently observed light state, updated by either `read_state()` or
an incoming threshold event. `None` before any state has been observed.

#### `light.wait_event(timeout=30.0) → LightState | None`

Block the calling thread until the next threshold crossing event arrives
from the firmware, or until `timeout` seconds elapse. Returns the new
`LightState`, or `None` on timeout. The EXTI interrupt must be enabled for
events to arrive.

```python
robot.light.enable_interrupt()
state = robot.light.wait_event(timeout=60.0)
if state == LightState.BELOW_THRESHOLD:
    robot.motor(0).stop()
```

### Configuration writes

#### `light.enable_interrupt(timeout=1.0) → ResultCode | None`

Enable the EXTI interrupt on the DO pin. The firmware will send an
`RSP_LIGHT_EVENT` message whenever the threshold is crossed. Blocks until
the firmware acknowledges. Returns `ResultCode.OK` on success.

#### `light.disable_interrupt(timeout=1.0) → ResultCode | None`

Disable the EXTI interrupt. Threshold events will no longer be sent until
`enable_interrupt()` is called again. `read_state()` continues to work
regardless of interrupt state.

### Callbacks

#### `light.on_threshold(callback: Callable[[LightState], None])`

Register a function to be called asynchronously whenever the DO pin crosses
the threshold. The callback receives the new `LightState`. Only one callback
can be registered at a time; calling this again replaces the previous one.

```python
def handle_light_change(state):
    if state == LightState.BELOW_THRESHOLD:
        print("Gone dark — stopping motors")
        robot.motor(0).stop()

robot.light.enable_interrupt()
robot.light.on_threshold(handle_light_change)
```

> **Important:** The callback runs in the reader thread. Do not call any
> blocking API methods (like `motor.move()`) directly from the callback —
> post to a queue and handle on another thread.

---

## 8. Motor

Obtained via `robot.motor(id)`. Each axis is a separate `Motor` instance.
All write methods block for a firmware ACK before returning. Position is
tracked in microsteps from the most recent `set_home()` call.

### Enable / disable

#### `motor.enable(timeout=2.0) → ResultCode | None`

Assert the EN pin. The driver energises the coils and the shaft is held
in place by holding torque. Always enable before commanding motion.

#### `motor.disable(timeout=2.0) → ResultCode | None`

Deassert the EN pin. The coils are unpowered and the shaft can spin freely.
Disable motors that are not moving to reduce power consumption and heat.
Position tracking is preserved while disabled.

### Position reference

#### `motor.set_home(timeout=2.0) → ResultCode | None`

Zero the position counter at the current shaft location. All subsequent
absolute position values (`move_to`, `get_state`) are relative to this point.
The Python-side `.position` property is also reset to 0 when the firmware
acknowledges successfully.

### Motion commands

All motion commands return a `ResultCode` after the firmware acknowledges
the command (not after motion completes). Use `wait_done()` to block until
motion actually finishes, or register an `on_done()` callback.

#### `motor.move(steps, direction, steps_per_sec, timeout=2.0) → ResultCode | None`

Move a relative number of microsteps at the given speed.

- `steps`: positive integer, number of microsteps to travel.
- `direction`: `Direction.CW` or `Direction.CCW`.
- `steps_per_sec`: microstep rate. For a 1/16 microstepping driver,
  800 steps/sec ≈ 0.25 rev/sec ≈ 15 RPM.

```python
from robotics.protocol import Direction

m = robot.motor(0)
m.enable()
m.move(steps=3200, direction=Direction.CW, steps_per_sec=800)
m.wait_done(timeout=15.0)
m.disable()
```

Returns `ResultCode.ERR_BUSY` if the motor is already running.

#### `motor.move_to(target_step, steps_per_sec, timeout=2.0) → ResultCode | None`

Move to an absolute microstep position relative to the home position.
Direction is computed automatically by the firmware. Positive values are CW,
negative are CCW.

```python
m.move_to(target_step=6400, steps_per_sec=800)   # 2 revolutions CW from home
m.move_to(target_step=-3200, steps_per_sec=400)  # 1 revolution CCW from home
m.wait_done(timeout=30.0)
```

#### `motor.run(direction, steps_per_sec, timeout=2.0) → ResultCode | None`

Run the motor continuously at the given speed and direction until `stop()` is
called. Use for conveyor belts, spindles, or other continuous-motion
applications. `wait_done()` is not meaningful in continuous mode.

#### `motor.stop(timeout=2.0) → ResultCode | None`

Stop the motor immediately with no deceleration ramp. The motor remains
enabled (holding torque is maintained if EN is asserted). The current step
count is preserved.

#### `motor.set_speed(steps_per_sec, timeout=2.0) → ResultCode | None`

Update the step rate of a running motor without stopping it. Has no effect
if the motor is idle.

### State queries

#### `motor.get_state(timeout=1.0) → MotorState | None`

Request a snapshot of the motor's current state from the firmware. Returns
a `MotorState` with fields:

- `motor_id`: the axis index.
- `state`: `MotorStateCode.IDLE`, `RUNNING`, or `FAULT`.
- `position`: current absolute position in microsteps.
- `steps_per_sec`: current commanded speed.

```python
state = m.get_state()
print(f"Position: {state.position} microsteps, State: {state.state.name}")
```

#### `motor.position → int`

The last known position in microsteps, updated whenever a `MOTOR_DONE`
or streamed `MOTOR_POSITION` response is received. This is a cached value —
call `get_state()` to force a fresh read from the firmware.

### Completion and events

#### `motor.wait_done(timeout=60.0) → bool`

Block until the firmware signals that the current move is complete
(`RSP_MOTOR_DONE`), or until `timeout` seconds elapse. Returns `True` if
the move completed, `False` on timeout.

```python
m.move(steps=3200, direction=Direction.CW, steps_per_sec=800)
if not m.wait_done(timeout=10.0):
    print("Move timed out — motor may be stalled")
    m.stop()
```

#### `motor.on_done(callback: Callable[[Motor], None])`

Register a callback invoked when a move completes. The callback receives
the `Motor` instance. Runs in the reader thread — post to a queue if you
need to trigger further motion commands.

#### `motor.on_fault(callback: Callable[[Motor, int], None])`

Register a callback invoked when the firmware detects a driver fault
condition. The callback receives the `Motor` instance and an integer fault
code. Call `clear_fault()` after handling.

#### `motor.clear_fault(timeout=2.0) → ResultCode | None`

Clear the fault flag in the firmware and re-enable normal operation.

### Position streaming

#### `motor.start_position_stream(rate_hz, callback: Callable[[Motor, int], None])`

Request continuous position updates from the firmware at `rate_hz` Hz.
The callback receives the `Motor` instance and the current position in
microsteps. Useful for monitoring motion in real time or implementing
closed-loop control in software.

```python
positions = []
m.start_position_stream(rate_hz=50,
    callback=lambda motor, pos: positions.append(pos))
m.run(direction=Direction.CW, steps_per_sec=400)
```

#### `motor.stop_position_stream()`

Stop streaming position updates. The callback is cleared and subsequent
position updates are discarded.

---

## 9. Data classes

### `IMUData`

Returned by `imu.read()` and delivered to `start_stream()` callbacks.

| Field     | Type  | Unit  | Description                      |
|-----------|-------|-------|----------------------------------|
| `accel_x` | float | m/s²  | Acceleration along X axis        |
| `accel_y` | float | m/s²  | Acceleration along Y axis        |
| `accel_z` | float | m/s²  | Acceleration along Z axis        |
| `gyro_x`  | float | °/s   | Angular rate around X axis       |
| `gyro_y`  | float | °/s   | Angular rate around Y axis       |
| `gyro_z`  | float | °/s   | Angular rate around Z axis       |
| `temp_c`  | float | °C    | Die temperature (not ambient)    |

### `AccelData`

Returned by `imu.read_accel()`. Fields: `x`, `y`, `z` in m/s².

### `GyroData`

Returned by `imu.read_gyro()`. Fields: `x`, `y`, `z` in °/s.

### `SelfTestResult`

Returned by `imu.self_test()`.

| Field     | Type | Description                          |
|-----------|------|--------------------------------------|
| `passed`  | bool | True if all axes are within spec     |
| `accel_x` | bool | True if X accel axis passed          |
| `accel_y` | bool | True if Y accel axis passed          |
| `accel_z` | bool | True if Z accel axis passed          |
| `gyro_x`  | bool | True if X gyro axis passed           |
| `gyro_y`  | bool | True if Y gyro axis passed           |
| `gyro_z`  | bool | True if Z gyro axis passed           |

### `ConfigAck`

Returned by all IMU configuration writes.

| Field         | Type         | Description                         |
|---------------|--------------|-------------------------------------|
| `cmd_type`    | int          | The command byte that was ACK'd     |
| `result_code` | `ResultCode` | `OK` or an error code               |

### `MotorState`

Returned by `motor.get_state()`.

| Field           | Type              | Description                    |
|-----------------|-------------------|--------------------------------|
| `motor_id`      | int               | Axis index                     |
| `state`         | `MotorStateCode`  | IDLE, RUNNING, or FAULT        |
| `position`      | int               | Absolute position (microsteps) |
| `steps_per_sec` | int               | Current commanded speed        |

### `ResultCode` enum

Returned by most write methods and ACK responses.

| Value          | Meaning                                         |
|----------------|-------------------------------------------------|
| `OK`           | Command accepted and applied                    |
| `ERR_BUSY`     | Motor is already running (move commands)        |
| `ERR_PARAM`    | A parameter was out of range or invalid         |
| `ERR_TIMEOUT`  | Firmware operation timed out internally         |
| `ERR_IO`       | I²C bus error or peripheral communication fault |
| `ERR_FAULT`    | Driver fault condition (motor specific)         |

### `LightState` enum

| Value              | DO pin | Meaning                          |
|--------------------|--------|----------------------------------|
| `ABOVE_THRESHOLD`  | LOW    | Ambient light exceeds threshold  |
| `BELOW_THRESHOLD`  | HIGH   | Ambient light below threshold    |

### `MotorStateCode` enum

| Value     | Meaning                                         |
|-----------|-------------------------------------------------|
| `IDLE`    | Motor is stopped; holding torque if EN asserted |
| `RUNNING` | Timer active, steps being generated             |
| `FAULT`   | Driver fault detected                           |

### `Direction` enum

| Value | Meaning          |
|-------|------------------|
| `CW`  | Clockwise        |
| `CCW` | Counter-clockwise|

### `GyroFS` enum

`FS_250`, `FS_500`, `FS_1000`, `FS_2000` — gyroscope full-scale range.

### `AccelFS` enum

`FS_2G`, `FS_4G`, `FS_8G`, `FS_16G` — accelerometer full-scale range.

### `DLPF` enum

`HZ_260`, `HZ_184`, `HZ_94`, `HZ_44`, `HZ_21`, `HZ_10`, `HZ_5` — digital
low-pass filter bandwidth.

---

## 10. Error handling and timeouts

Every method that communicates with the firmware has a `timeout` parameter
in seconds. When the timeout elapses without a response:

- Methods that return a data object (`read()`, `get_state()`, etc.) return `None`.
- `wait_done()` returns `False`.
- `wait_event()` returns `None`.

Always check return values before accessing fields:

```python
data = robot.imu.read()
if data is None:
    # Handle timeout — firmware may be busy, disconnected, or crashed
    pass

done = m.wait_done(timeout=10.0)
if not done:
    m.stop()   # Safety: command the motor to stop even if we lost track
```

`ResultCode` values other than `OK` indicate the firmware actively rejected
or could not execute the command. `ERR_BUSY` on a motor move means the motor
is already running — call `stop()` first, or `wait_done()` on the previous
move. `ERR_IO` on an IMU operation indicates a fault on the I²C bus.

`ValueError` is raised by `set_sample_rate_div()` for values outside 0–255.
This is the only method that performs local validation before sending.

---

## 11. Threading model

`SerialTransport` runs one background daemon thread (`serial-rx`) that reads
bytes from the serial port and dispatches decoded frames to registered
handlers. All other threads (including the main thread and any application
threads) can call API methods concurrently.

**Thread safety:**

- `send()` is protected by a write lock — concurrent sends from multiple
  threads are safe and will not interleave bytes on the wire.
- `_PendingRegistry` is protected by a lock — concurrent pending requests
  from different threads are safe.
- Per-motor pending requests are keyed by `(response_type, motor_id)` — four
  motors can have simultaneous outstanding requests without collision.
- Callbacks (`on_done`, `on_fault`, `on_threshold`, stream callbacks) run in
  the reader thread. They must not block or call methods that block on a
  firmware response, as this would deadlock the reader thread. Use a
  `queue.Queue` to hand off work to a dedicated application thread.

**Recommended pattern for callback-driven motor sequencing:**

```python
import queue

cmd_queue = queue.Queue()

def on_move_done(motor):
    cmd_queue.put(('next_move', motor.id))

m.on_done(on_move_done)
m.move(steps=3200, direction=Direction.CW, steps_per_sec=800)

# Application thread processes the queue
while True:
    event, motor_id = cmd_queue.get()
    if event == 'next_move':
        robot.motor(motor_id).move_to(target_step=0, steps_per_sec=400)
```

---

## 12. Wire protocol reference

This section is for developers who need to debug raw communication or
implement the firmware counterpart. Application developers can skip it.

### Frame structure

Every message — command or response — is wrapped in a fixed binary frame:

```
┌────────────┬──────────┬─────────┬───────────┬──────────────┬────────┐
│  0xAA 0x55 │ msg_type │ seq_num │  pay_len  │   payload    │ CRC-16 │
│  (2 bytes) │ (1 byte) │ (1 byte)│  (2 bytes)│  (0–255 B)  │(2 bytes│
└────────────┴──────────┴─────────┴───────────┴──────────────┴────────┘
```

All multi-byte fields are little-endian. The CRC-16 (CCITT-FALSE, polynomial
0x1021, initial value 0xFFFF) covers all bytes except the CRC itself.

The decoder resynchronises automatically on CRC failure by discarding the
start byte and scanning forward.

### Message type quick reference

| Hex   | Name                     | Direction       | Payload fields                                |
|-------|--------------------------|-----------------|-----------------------------------------------|
| 0x10  | CMD_IMU_READ             | host → firmware | —                                             |
| 0x11  | CMD_IMU_READ_ACCEL       | host → firmware | —                                             |
| 0x12  | CMD_IMU_READ_GYRO        | host → firmware | —                                             |
| 0x13  | CMD_IMU_READ_TEMP        | host → firmware | —                                             |
| 0x14  | CMD_IMU_STREAM_START     | host → firmware | rate_hz (uint16)                              |
| 0x15  | CMD_IMU_STREAM_STOP      | host → firmware | —                                             |
| 0x16  | CMD_IMU_SLEEP            | host → firmware | —                                             |
| 0x17  | CMD_IMU_WAKE             | host → firmware | —                                             |
| 0x18  | CMD_IMU_SET_GYRO_FS      | host → firmware | fs (uint8, 0–3)                               |
| 0x19  | CMD_IMU_SET_ACCEL_FS     | host → firmware | fs (uint8, 0–3)                               |
| 0x1A  | CMD_IMU_SET_DLPF         | host → firmware | dlpf (uint8, 0–6)                             |
| 0x1B  | CMD_IMU_SET_SAMPLE_DIV   | host → firmware | div (uint8, 0–255)                            |
| 0x1C  | CMD_IMU_SELF_TEST        | host → firmware | —                                             |
| 0x1D  | CMD_IMU_WHO_AM_I         | host → firmware | —                                             |
| 0x20  | CMD_LIGHT_ENABLE_IRQ     | host → firmware | —                                             |
| 0x21  | CMD_LIGHT_DISABLE_IRQ    | host → firmware | —                                             |
| 0x22  | CMD_LIGHT_READ_STATE     | host → firmware | —                                             |
| 0x30  | CMD_MOTOR_MOVE           | host → firmware | motor_id, steps, dir, steps_per_sec           |
| 0x31  | CMD_MOTOR_MOVE_TO        | host → firmware | motor_id, target_step (signed), steps_per_sec |
| 0x32  | CMD_MOTOR_RUN            | host → firmware | motor_id, dir, steps_per_sec                  |
| 0x33  | CMD_MOTOR_STOP           | host → firmware | motor_id                                      |
| 0x34  | CMD_MOTOR_ENABLE         | host → firmware | motor_id                                      |
| 0x35  | CMD_MOTOR_DISABLE        | host → firmware | motor_id                                      |
| 0x36  | CMD_MOTOR_SET_HOME       | host → firmware | motor_id                                      |
| 0x37  | CMD_MOTOR_SET_SPEED      | host → firmware | motor_id, steps_per_sec                       |
| 0x38  | CMD_MOTOR_GET_STATE      | host → firmware | motor_id                                      |
| 0x39  | CMD_MOTOR_CLEAR_FAULT    | host → firmware | motor_id                                      |
| 0x3A  | CMD_MOTOR_STREAM_POS_START | host → firmware | motor_id, rate_hz                           |
| 0x3B  | CMD_MOTOR_STREAM_POS_STOP  | host → firmware | motor_id                                    |
| 0x7E  | CMD_PING                 | host → firmware | timestamp_ms (uint32)                         |
| 0x80  | RSP_ACK                  | firmware → host | seq_num, result_code                          |
| 0x81  | RSP_NACK                 | firmware → host | seq_num, result_code, detail                  |
| 0x90  | RSP_IMU_DATA             | firmware → host | ax, ay, az, gx, gy, gz, temp (7× float32)    |
| 0x91  | RSP_IMU_ACCEL            | firmware → host | ax, ay, az (3× float32)                       |
| 0x92  | RSP_IMU_GYRO             | firmware → host | gx, gy, gz (3× float32)                       |
| 0x93  | RSP_IMU_TEMP             | firmware → host | temp_c (float32)                              |
| 0x94  | RSP_IMU_CONFIG_ACK       | firmware → host | cmd_type (uint8), result_code (uint8)         |
| 0x95  | RSP_IMU_SELF_TEST_RESULT | firmware → host | passed, ax, ay, az, gx, gy, gz (7× uint8)    |
| 0x96  | RSP_IMU_WHO_AM_I         | firmware → host | device_id (uint8)                             |
| 0xA0  | RSP_LIGHT_STATE          | firmware → host | state (uint8: 0=above, 1=below)               |
| 0xA1  | RSP_LIGHT_EVENT          | firmware → host | state (uint8: 0=above, 1=below)               |
| 0xB0  | RSP_MOTOR_ACK            | firmware → host | motor_id, cmd_type, result_code               |
| 0xB1  | RSP_MOTOR_NACK           | firmware → host | motor_id, cmd_type, result_code, detail       |
| 0xB2  | RSP_MOTOR_DONE           | firmware → host | motor_id, final_position (int32)              |
| 0xB3  | RSP_MOTOR_STATE          | firmware → host | motor_id, state, position (int32), speed      |
| 0xB4  | RSP_MOTOR_FAULT          | firmware → host | motor_id, fault_code                          |
| 0xB5  | RSP_MOTOR_POSITION       | firmware → host | motor_id, position (int32)                    |
| 0xFE  | RSP_PONG                 | firmware → host | echoed_timestamp_ms, stm32_uptime_ms          |
| 0xFF  | RSP_ERROR                | firmware → host | error_code, context                           |

---

## 13. Running the tests

The test suite requires no hardware and no third-party packages beyond the
standard library.

```bash
cd python-urp-api
python3 -m unittest tests/test_robotics_api.py -v
```

Expected output: **103 tests, 0 failures** in approximately 3 seconds.

`MockTransport` (defined at the top of the test file) replaces
`SerialTransport` in every test. It captures outgoing frames via `send()` and
lets tests inject synthetic firmware responses via `inject()`. Because
`inject()` pushes bytes through the real `FrameCodec` decode path and fires
the real handler dispatch, all API logic (pending registry, threading,
callbacks, position tracking) runs for real — only the serial port is absent.

To run a specific test class:

```bash
python3 -m unittest tests.test_robotics_api.TestMotorMove -v
python3 -m unittest tests.test_robotics_api.TestIMUConfig -v
python3 -m unittest tests.test_robotics_api.TestMultiMotorIsolation -v
```
