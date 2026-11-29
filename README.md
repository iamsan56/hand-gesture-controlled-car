# Hand Gesture Controlled Car

A two-board wireless vehicle: a glove-mounted ESP32 reads hand orientation from an
MPU-series IMU and streams it over ESP-NOW to a second ESP32 on the car, which
drives four DC motors through two L298N dual H-bridge drivers.

## Repository contents

| Path | Description |
|---|---|
| `firmware/FinalWorking/transmitter.ino` | Glove firmware: IMU read, orientation estimation, ESP-NOW transmit |
| `firmware/FinalWorking/receiver.ino` | Car firmware: ESP-NOW receive, differential drive, signal-loss watchdog |
| `presentations/Review2_HandGestureCar.pptx` | Review 2 project presentation |

## How it works

**Transmitter (glove).** An MPU6500/MPU6050-compatible IMU is read over I2C at
400 kHz. Accelerometer and gyroscope samples are fused with a complementary
filter (`alpha = 0.98`) to estimate pitch, roll and yaw. Each angle is clamped to
±90°, mapped to the 0–254 range, and packed into a three-byte `PacketData`
structure that is sent to a fixed receiver MAC address every 50 ms.

**Receiver (car).** Incoming packets are centred on 127. Throttle is `Y − 127`,
steering is `X − 127`, and a dead zone of 20 counts ignores drift near centre.
Throttle commands forward or reverse on all four motors; steering beyond the dead
zone produces a pivot turn. A watchdog stops all motors if no packet arrives for
one second.

## Hardware

| Part | Notes |
|---|---|
| 2 × ESP32-S3 | One on the glove, one on the car. Exact board variant is `TODO(confirm in opencode)` |
| MPU6500 or MPU6050 | I2C address `0x68`, SDA = GPIO 8, SCL = GPIO 9 |
| 2 × L298N | Four DC motors, right side on driver 1, left side on driver 2 |
| 4 × DC gear motor | Differential drive chassis |

### Motor pin map

| Motor | IN1 | IN2 | EN |
|---|---|---|---|
| Back right | 8 | 18 | 17 |
| Back left | 9 | 10 | 11 |
| Front right | 7 | 15 | 16 |
| Front left | 6 | 5 | 4 |

PWM runs at 1 kHz with 8-bit resolution. The speed cap is `MAX_MOTOR_SPEED = 200`
out of 255.

## Wireless link

The two boards communicate over ESP-NOW in station mode. No router, access point,
SSID, or password is involved. The transmitter holds the receiver's MAC address in
`receiverMacAddress[]` and must be updated to match the car board before flashing.

ESP-NOW frames are sent **unencrypted** (`peerInfo.encrypt = false`). This is a
bench demonstration link, not a hardened radio protocol.

## Building and flashing

Arduino IDE or `arduino-cli` with the ESP32 board package.

| Item | Value |
|---|---|
| ESP32 Arduino core version | `TODO(confirm in opencode)` — the code uses `ledcAttach()` and `wifi_tx_info_t`, which are core 3.x APIs |
| Board selection | `TODO(confirm in opencode)` |
| Flash command | `TODO(confirm in opencode)` |
| Power supply | `TODO(confirm in opencode)` |

Flash the receiver first, note its MAC address, place that address in
`receiverMacAddress[]` in the transmitter sketch, then flash the transmitter.

## Known limitations

These are properties of this firmware revision, stated so the code is not
described as something it is not:

- **No obstacle detection.** There is no ultrasonic or range sensor in this
  revision, so the car has no automatic stop.
- **No curved steering while driving.** `processCarMovement()` accepts a
  `turnBias` argument but does not apply it; both sides always run at the same
  speed. Steering only takes effect as a pivot turn.
- **Fixed peer address.** The receiver MAC is compiled in. A different car board
  requires a rebuild.
- **Unencrypted radio link.** See above.
- **No authentication or pairing.** Any device transmitting a matching packet
  layout on the same channel is accepted.

## License

No license file is included. `TODO(confirm in opencode)` — add one before
redistributing or accepting contributions.
