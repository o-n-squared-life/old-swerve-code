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
- Blue Pill uses legacy A-rising 1x steering encoder counts, nonblocking reed homing with timeout/debounce,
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

From the repository root, use the general `platformio.ini`:

```sh
bash tests/run.sh
pio run -e teensy41
pio run -e genericSTM32F103C8
pio run -e module2
pio run -e module3
# Build all four without uploading:
pio run -e teensy41 -e genericSTM32F103C8 -e module2 -e module3
```

A plain `pio run` builds the Teensy only. For upload, select exactly one target
with motor power disconnected, e.g. `pio run -e module2 -t upload`. When
uploading a Blue Pill, connect only the intended module to ST-Link and select
its matching environment. The root configuration uses the default ST-Link
adapter speed, without the legacy custom OpenOCD upload flags.

The original `teensy_ws/platformio.ini` and `bluepill_ws/platformio.ini` remain
available for independent workspace builds; changes to those files do not
automatically affect the root configuration. Each environment compiles only the
matching firmware source tree, and the root uses one common BENCH build flag.
Host tests compile with GCC, UBSan and Arduino/USBHost API stubs. They test actual
portable migration helpers and syntax of both sketches, but do not validate board
toolchains. GitHub Actions runs both checks and real PlatformIO builds.

## Bench diagnostics (default build, motor supply disconnected)

The default `SWERVE_COMMISSIONED=0` is the **BENCH** mode on both targets.
It sends disabled UART frames and reports status; homing, steering and drive
outputs remain inhibited. This mode does not substitute for a physical E-stop,
and must be used with actuator power disconnected. A normal power switch is
not assumed to satisfy the commissioning interlock. Do not change the
commissioning flags or bypass the E-stop to run this diagnostic.

After building and flashing the matching environments on all four boards,
connect each board's **USB data port** to your PC (ST-Link SWD alone is not a
serial monitor). Use a serial monitor at 115200; for example:

```sh
pio device list
pio device monitor --port /dev/ttyACM0 --baud 115200
```

Use the actual port for each device, not necessarily ttyACM0. The Blue Pill
uses the existing USB CDC build flags; PB7/PB6 remains exclusively the
bidirectional binary UART to Teensy. Telemetry is only enabled in BENCH mode,
does not wait for a USB connection, and queues bounded chunks when USB TX
space is available. Output nominally updates twice per second.

Example snapshots (illustrative, not actual measurements):

```text
[MASTER] mode=BENCH motion=BLOCKED commissioned=NO joystick=FRESH session=42 vx_permille=0 vy_permille=0 yaw_permille=0 M1=FRESH/UNHOMED/320/10/10 M2=FRESH/UNHOMED/320/10/10 M3=FRESH/UNHOMED/320/10/10
[SLAVE 1] mode=BENCH motion=BLOCKED commissioned=NO uart=FRESH rx_bytes=320 decoded=10 accepted=10 session=42 fault=UNHOMED homed=NO reed=OPEN angle_mdeg=0 ticks=0 invalid=0
```

- Master creates a session only after a valid joystick report; before that,
  session=0 and waiting module links are expected.
- Master M1/M2/M3 fields are link/fault/received bytes/decoded frames/accepted
  frames. FRESH means a valid matching packet was accepted within 120 ms;
  WAIT means none accepted yet, STALE means an earlier accepted packet timed out.
- Slave rx_bytes/decoded/accepted distinguish no incoming traffic, framing
  problems, and valid frames rejected by command/session/ID/sequence checks.
  Counters are cumulative since boot and can wrap.
- With motor power off, manually check the reed contact and steering encoder.
  angle_mdeg is the incremental steering angle since reset (not a calibrated
  absolute angle until homed); ticks is the signed A-rising count and invalid is the
  invalid quadrature transition count (both channels monitored). A full mechanical revolution and direction still
  need calibration. UNHOMED is expected on a default bench build. The steering
  angle is in the module's raw frame.
- If one module stays WAIT, confirm its firmware ID, physical UART mapping,
  baud rate, and TX/RX wiring; verify all four boards use the new protocol.
  Reset all four together if session binding is stale.

**OPERATIONAL** mode remains the existing commissioned configuration. The
commissioning prerequisites below still apply on both targets; telemetry does
not change arming, watchdog, protocol, motor outputs or homing permissions.

## Master UART rejection diagnostics (BENCH)

The master also prints one `[JOY]` line and three `[UART]` lines per
diagnostic snapshot. For example (illustrative):

```text
[JOY] valid=1 invalid=0 raw_x=128 raw_y=128 raw_yaw=128 last_valid_age_ms=501
[UART] module=1 port=Serial5 rejected=2999 decode_fail=0 last_reject=SESSION_MISMATCH rx_id=1 rx_session=42 rx_type=2 rx_seq=2999 last_accept_seq=0 reject_age_ms=10
```

The expected module ID is the `module` field, expected session is in
`[MASTER] session`, and expected message type is 2 (module feedback).
`last_reject` is the first failing check on the most recent decoded rejected
packet, not necessarily the only mismatch. The rx fields capture that packet,
not the most recent accepted feedback. `last_reject=NONE` and
`reject_age_ms=-1` mean no decoded rejection has been observed. The
last accepted sequence starts at zero. `decode_fail` counts delimited frames
that fail decoding (including empty frames); it does not guess CRC versus
COBS versus protocol errors. Counts are cumulative since boot.
Reasons include SESSION_MISMATCH, ID_MISMATCH, TYPE_MISMATCH, ANGLE_RANGE,
SEQ_DUPLICATE and SEQ_OLD. Use these diagnostics instead of weakening validation.
The JOY line shows raw HID axis values before normalization, counts of valid
and invalid reports, and elapsed milliseconds since the last valid report
(-1 if none). A stale joystick still blocks real arming as before.
The diagnostics are observation only; UART acceptance, watchdog, motor
permission and the protocol itself are unchanged.

## Virtual Core Swerve preview (BENCH only)

With **motor supply disconnected**, the Teensy now emits a separate `[SIM]`
line alongside its existing `[MASTER]` hardware diagnostics. The simulated
chassis lives entirely in memory on the Teensy; it does not require slave
feedback and cannot issue commands to actuators. Real UART frames remain
disabled in BENCH. Real homing, commissioning, E-stop and arming gates are
unchanged; `[SIM] virtual=ARMED physical=BLOCKED` is NOT real permission.

1. Connect the joystick and keep all sticks neutral. Release the arm button.
2. Hold the configured arm button (mask 0x01) for one second: the virtual
   homing phase completes and reports RELEASE_ARM. Release the button.
3. Press again while neutral to arm the simulation (ARMED). Move the joystick
   and change speed levels with the existing speed button (mask 0x04).
4. Press arm again to virtually disarm. Losing joystick freshness resets the
   simulation to WAIT_HOME and zeros all virtual outputs.

Each M1/M2/M3 field in the SIM line is target angle (millidegrees), simulated
angle (millidegrees), target speed (mm/s), hypothetical steering PWM and
hypothetical drive PWM, separated by slashes. Negative wheel speed is valid.
The model uses independent instances of the current kinematics and P-only
steering PID. It assumes 180 deg/s at full steering PWM and a 20 ms simulation
step; virtual homing is a timed synthetic event, not a reed reading. This
is a software preview, not a calibrated model of the actual motors,
mechanics, odometry, physical sensor state or safe operating limits.

The MASTER and SLAVE status lines still report real communication and sensor
data. A virtual ARMED state does not imply those links are healthy or sensors
are calibrated. SIM is disabled in the commissioned build.

## Commissioning prerequisites — do not connect motor power until verified
Default SWERVE_COMMISSIONED=0 on both targets denies actuator outputs.
The hardware must independently interrupt motor power; the Blue Pill no longer
samples a software E-stop GPIO. Only after reviewing all calibration values
should a qualified operator set SWERVE_COMMISSIONED=1 on both projects.

| ID | Position | Teensy UART | Blue Pill environment |
|---|---|---|---|
| 1 | rear | Serial5 | genericSTM32F103C8 |
| 2 | front-right | Serial3 | module2 |
| 3 | front-left | Serial4 | module3 |

Confirm the prior physical mapping, common ground, bidirectional UART TX/RX,
115200 baud, voltage compatibility and the Blue Pill RX PB7 / TX PB6 assignment.
The Blue Pill uses STM32duino's `Uart(rx, tx)` API.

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
Encoder calibration uses the legacy 320 A-rising counts per mechanical revolution
(1.125 degrees per tick). Both encoder channels are monitored for invalid transitions;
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
