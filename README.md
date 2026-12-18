# Old swerve code — robotics-control-libraries migration

This branch migrates both active applications to the new portable control libraries.
The original master branch remains unchanged. Vendor snapshot is pinned to
[robotics-control-libraries commit 66cb6ab](https://github.com/o-n-squared-life/robotics-control-libraries/commit/66cb6abc69c79b70fcb57e9a18bff1c050ffef92);
the seven used headers are copied verbatim into shared/vendor/tr. No private
repository credentials are required to build this checkout. To update, review
and replace the pinned headers together, then run the checks.

## What changed
- Teensy 4.1 uses three-module inverse kinematics with actual steering feedback,
  module-specific sequence checks, proportional desaturation, stateful flip
  hysteresis and an explicit neutral-stick rearm process.
- Blue Pill uses quadrature 4x, nonblocking reed homing with timeout/debounce,
  steering PID (P-only legacy gain), steering guard, output gate and UART watchdog.
- Both use COBS/CRC, versioned packets, per-peer sequence gates and a boot-scoped
  session. Custom bit 2 (0x04) requests homing; it is local to this firmware pair.
  The old XOR UART packet is incompatible: flash **all four boards together**.
- Drive is still open-loop; no drive encoder is wired in the active legacy code.
  Requested m/s is only a nominal conversion to PWM; feedback speed and drive
  ticks are zero placeholders, NOT measurements. Do not use FK/odometry from
  these values. No IMU is enabled. No invented wiring or automatic drive PID.
- Legacy private lib folders were removed from this branch; original history
  remains available in master.

## Build (no actuator output by default)
```sh
bash tests/run.sh
pio run -d teensy_ws
pio run -d bluepill_ws -e genericSTM32F103C8
pio run -d bluepill_ws -e module2
pio run -d bluepill_ws -e module3
```
Host tests compile with GCC, UBSan and Arduino/USBHost API stubs. They test actual
portable migration helpers and syntax of both sketches, but do not validate board
toolchains. GitHub Actions runs both checks and real PlatformIO builds.

## Commissioning prerequisites — do not connect motor power until verified
Default SWERVE_COMMISSIONED=0 on both targets denies actuator outputs.
On each Blue Pill, SWERVE_ESTOP_PIN defaults to -1 (no permission).
The hardware must independently interrupt motor power; a separate, electrically
appropriate normally-closed contact to GND with pull-up is sampled as a software
interlock (LOW healthy, open HIGH inhibits). Select an unused verified GPIO;
no physical E-stop pin has been assumed. Only after wiring and reviewing all
calibration values should a qualified operator set SWERVE_COMMISSIONED=1 on both
projects and the actual SWERVE_ESTOP_PIN on each module. Do not jumper/bypass it.

| ID | Position | Teensy UART | Blue Pill environment |
|---|---|---|---|
| 1 | rear | Serial5 | genericSTM32F103C8 |
| 2 | front-right | Serial3 | module2 |
| 3 | front-left | Serial4 | module3 |

Confirm the prior physical mapping, common ground, bidirectional UART TX/RX,
115200 baud, voltage compatibility and the Blue Pill RX PB7 / TX PB6 assignment.
The source assumes STM32duino HardwareSerial(rx, tx), not the alternate Arduino
core Uart API.

Geometry uses the old active radius 0.25 m (not the unused 0.40 m configuration),
REP-103 +X forward / +Y left / positive yaw CCW. The physical front is now
the side with two wheels (rotated 180 degrees from the original front).
ID1 is at (-0.25, 0), ID2 at (+0.125, -0.216506), ID3 at (+0.125, +0.216506) metres.
The owner confirmed hardware and reed/encoder zero are unchanged, so all three
geometry zero offsets are pi radians. Encoder readings and UART steering commands
remain in the original raw steering frame; the kinematics transforms them into
the new chassis frame. No separate encoder inversion or extra 180-degree shift
is applied on Blue Pill. A forward command from raw zero can use negative drive
speed with no steering rotation. Joystick yaw polarity is unchanged from the
migration because a 180-degree frame rotation does not invert yaw.
Verify that physical reed zero actually points toward the old front and all
motor/encoder signs match the assumptions before commissioning; per-module
offset calibration may still be required. Confirm translation/yaw and motor
directions with wheels off the ground.
Encoder calibration assumes legacy 320 A-rising counts/rev becomes 1280 at 4x;
verify a complete mechanical revolution and sign; STEERING_ENCODER_SIGN can
be set to -1 after checking. Invalid quadrature transitions latch a sensor fault.
Reed search direction retains old -50 PWM; homing timeout is 8 s; verify switch,
travel and mechanical clearances. No drive motion during homing.

A nominal wheel full speed is derived from the old config (8.4 rps * 0.85 *
pi * 0.0985 m); the command cap is 0.65 m/s and drive PWM is capped at 80.
These are commissioning limits, not measured speed or guaranteed safe values.
Drive only gets nonzero PWM while steering error is within 8 degrees. Steering
P gain is the old active 5 PWM/deg; it must be validated/tuned.

## Operator flow after commissioning
- Start with neutral sticks and all modules powered. Master sends disabled
  frames; each module binds only on disabled zero-speed command, then locks
  to that session until reset. Feedback must be fresh on all three links.
- Hold the configured arm button (mask 0x01, confirm HID mapping before use)
  with neutral sticks to request homing. Release only after all modules finish;
  loss of permission during homing aborts and latches a sensor fault.
- Release then press the arm button with neutral sticks to clear recoverable
  watchdog faults and rearm. B (legacy mask 0x04) cycles three speed levels.
- Joystick disconnect/stale reports, missing module feedback (120 ms),
  watchdog, sensor fault, and physical E-stop deny motion. Recovery needs
  explicit rearm; homing/sensor fault requires inspection and reset.
- Reset all boards together after a master or module reboot; sessions and
  sequence counters are not persistent, and no automatic rebind is allowed.
  Session identifier is best-effort boot identifier, not cryptographic
  authentication; CRC is not authentication. Connect only trusted wired peers.

## Validation limitations
No physical validation, drive encoder, IMU, velocity calibration, actual E-stop
wiring or target firmware flashing has been performed. External hardware safety
is still necessary. A stale host test or even a successful target build is not
proof of safe operation.
