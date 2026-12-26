# Eris Serial Commands Reference

Eris flavors expose ASCII commands over the USB CDC serial port. Send each command on its own line (newline-terminated). Responses come back either as plain `Serial.print` text or as COBS-framed packets when streaming is active (see the [protocol section in the main README](../README.md#serial-protocol)).

Adding a sensor of your own? See [ADDING_A_SENSOR.md](ADDING_A_SENSOR.md).

This document is the union of commands across all active flavors. Not every flavor implements every command — see the per-flavor `README.md` for what each one accepts.

## Core commands (present in every flavor)

| Command | Purpose | Example |
|---------|---------|---------|
| `INFO` | Print firmware info string. | `INFO` |
| `S_F <feat1> <feat2> ...` | Set streaming features (must match names registered in flavor's `streaming.cpp`). | `S_F SINE FSR` |
| `S_ON` | Start the streaming thread. | `S_ON` |
| `S_OFF` | Stop streaming. | `S_OFF` |
| `S_MODE ASCII [TIME]` | Stream plain text (`label:value` pairs) instead of binary. The Arduino Serial Plotter graphs it directly. Add `TIME` to include timestamps (off by default: a rising trace wrecks the Plotter's autoscale). | `S_MODE ASCII` |
| `S_MODE BIN` | Stream the COBS binary protocol. What the Python driver uses; the default unless a flavor calls `SerialCom::bootDefaults(..., true)`. | `S_MODE BIN` |
| `S_MODE` | Report the current mode. | `S_MODE` |
| `DESC` | Firmware describes its own wire format for the features `S_F` selected. One TEXT packet per feature, then `DESC END`. | `DESC` |
| `WIFI` | ESP32 builds using the WiFi transport: one TEXT packet with mode, address, RSSI, connected clients, dropped bytes, and whether a token / OTA / setup mode is active. Raises a command error elsewhere. | `WIFI` |
| `WIFI FORGET` | Erase the network saved by the setup page (`useWiFiSetup`); takes effect at the next boot. | `WIFI FORGET` |
| `S_TIME` | Reset `t0` so subsequent timestamps are zero-based. `TIME0` is the same command (legacy name used by the ROS nodes). | `S_TIME` |
| `ON` / `OFF` | LED on/off. | `ON` |
| `START` / `KILL` | Start / stop sensor threads. *Experimental, not implemented in all flavors.* | `START` |
| `HELLO [text]` | Liveness check: replies `HELLO [text]` as a TEXT packet. Every flavor (a flavor's own `HELLO`, as in ErisServoHand, takes precedence). | `HELLO world` |
| `VER` | What the firmware speaks: `VER proto=2 crc=1 stats=1 params=<n> tsync=1 wifi=<0/1> fw=<firmware>`. No reply = protocol 1 (older firmware). | `VER` |
| `HELP` | Every registered command, then (flavors using `ERIS_FEATURE_TABLE`) the `S_F` feature names, then `HELP END`. | `HELP` |
| `S_CRC ON\|OFF` | Append a CRC-16 to every packet, so a corrupted byte is detected instead of decoding as a wrong sample. Off at boot. The reply (`S_CRC ON`/`S_CRC OFF`) already uses the new setting. | `S_CRC ON` |
| `STATS [RESET]` | Health report: per sensor rate, jitter, late ticks, dropped samples, free stack; heap and packet overflows. `RESET` starts a new rate window. See below. | `STATS` |
| `PDESC` | List the runtime parameters the firmware registered. See below. | `PDESC` |
| `SET <name> <value>` | Set a parameter (range-checked on the board). Replies `SET <name> <value now in effect>`. | `SET sine.freq 2.5` |
| `GET <name>` | Read a parameter. Replies `GET <name> <value>`. | `GET sine.amp` |
| `TSYNC <id>` | Clock-sync probe: replies `TSYNC <id> <ms since t0>` (µs resolution). The Python driver's `sync_clock()` uses it to map board time onto a host clock. | `TSYNC 7` |

## Streaming features

## Self-describing wire format (`DESC`)

`DESC` reports the binary layout of the currently selected features:

```
DESC IMU_0 timestamp:f32:t,ax:f32,ay:f32,az:f32,wx:f32,wy:f32,wz:f32
DESC END
```

Each field is `name:type[:role]` — types `f32 u8 i8 u16 i16 u32 i32 pad`, roles
`:t` time, `:m` meta, `:p` padding (absent = plain signal). The list covers every
byte of the struct, so a host can build a decoder from it directly:

```python
e = Eris(['IMU_0','IMU_1'], port='COM3')   # layout fetched via DESC
```

The schema is emitted through the same `StreamSamples()` calls, in the same
order, as the data itself — so it cannot drift from the bytes on the wire.

A feature whose sample type has no `ERIS_DESCRIBE` block reports
`UNDESCRIBED`; the host then needs an explicit `format=`. See
`eriscommon/src/eris_descriptor.h`.

## Protocol 2: versions, CRC, health, parameters, clock sync

Firmware built with eriscommon from 2026-12 answers `VER` with `proto=2`. A
host should send `VER` first and treat no reply as protocol 1; the Python
driver does exactly that, so it works with old and new boards.

**CRC** (`S_CRC ON`). Each packet's decoded bytes (type byte + body) get a
CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`, check value `0x29B1` for
`"123456789"`) appended little-endian, *before* COBS framing. COBS finds packet
boundaries but cannot detect a changed byte inside a packet; on a noisy USB or
BLE link that is a silently wrong sample. The driver turns it on by default
(`Eris(..., crc=True)`) and counts and drops packets that fail
(`e.crc_errors`). The web page turns it off: TCP already checksums.

**Health** (`STATS`):

```
STATS sys up=12.3s heap=201344 minheap=190112 pkt_overflow=0 crc=1
STATS ADC rate=100.0 jitter=0.12ms late=0 dropped=0 stack=1844
STATS SINE stack=2010
STATS CMD stack=2210
STATS STREAM stack=1990
STATS END
```

`rate` is samples/s since boot or `STATS RESET`; `jitter` the worst deviation
from the period; `late` ticks that started over a period late; `dropped`
samples the buffer threw away because nobody fetched them (lifetime count);
`stack` the least free stack ever seen for that thread, in bytes (`-1` where
the RTOS can't tell); `heap` is ESP32-only (`-1` elsewhere). Every
`ERIS_SENSOR` registers itself; hand-written threads opt in with
`ErisStats::addThread()` (see `eris_stats.h`).

**Parameters** (`PDESC` / `SET` / `GET`):

```
PDESC sine.freq:f32:0.01:50:Hz:1
PDESC sine.amp:f32:0:10::3.3
PDESC led:bool:0:1::0
PDESC END
```

`name:type:min:max:units:value`, types `f32 i32 bool`. A flavor registers a
variable once (`ErisParams::addFloat/addInt/addBool`, see `eris_params.h`) and
gets range checking, the web page's sliders and the driver's
`e.set()`/`e.get()` for free. The reference sine registers `sine.freq` and
`sine.amp` in every flavor that uses it.

**Clock sync** (`TSYNC`): see `Eris.sync_clock()` in the Python driver.

## ASCII mode

`S_MODE ASCII` renders samples as text lines:

```
IMU_0.ax:0.123,IMU_0.ay:-0.045,IMU_0.az:9.791,IMU_1.ax:0.020
```

**It is a monitor, not a log**: only the newest sample per feature is printed,
at 20 Hz, so Serial Monitor stays readable and the Plotter keeps up. Use binary
mode for a complete record.

The `S_F` command activates one or more features whose names are matched against the `strncmp(...)` ladder in each flavor's `streaming.cpp`. Common features:

| Feature | Sample type | Description |
|---------|-------------|-------------|
| `SINE` | `floatSample_t` | Built-in 1 Hz reference sine; available in nearly every flavor |
| `FSR` | `FSRSample_t` | Force-sensitive resistors (analog channels) |
| `EMG` | `EMGSample_t` | EMG samples (ADS1299, ADS131, or analog depending on flavor) |
| `IMU` | `IMUSample_t` | 6-DOF accelerometer + gyroscope (MPU9250 or similar) |
| `SYNC` | `uint8_tSample_t` | Digital sync-input edge timestamps |
| `BIOM` / `FEAT` / `CLASS` / `REG` | flavor-specific | Biomechanics, feature, classifier, regression outputs |

## SD-card recording (where available)

Flavors that include `eris_sd.h` and a `sdcard.cpp` add:

| Command | Purpose |
|---------|---------|
| `SD_REC <name>` | Start recording with trial name `<name>`. Files are written under `<name>/` per buffer (e.g. `<name>/fsr.bin`). |
| `SD_NREC` | Stop recording. |

Each new file starts with one text line, the same schema `DESC` reports:
`#ERIS DESC <feature> timestamp:f32:t,...`, then fixed-size records (the raw
struct followed by `\r\n`). `eris.recorder.read_sd_file(path)` in the Python
driver decodes it with no struct definition on the host.

## Servo commands (`ErisServo`, `ErisServoHand`, `ErisServoINA`)

| Command | Purpose | Example |
|---------|---------|---------|
| `X <ch> <angle>` | Immediate move of one servo. | `X 0 90` |
| `X <a0> ... <aN>` | Immediate move of all servos. | `X 0 30 60 90 120 150` |
| `Y <ch> <angle>` | Smooth (rate-limited) move of one servo. | `Y 0 45` |
| `Y <a0> ... <aN>` | Smooth move of all servos. | `Y 0 30 60 90 120 150` |
| `OPEN` / `CLOSE` / `SHAKA` | (ServoHand) preset poses. | `OPEN` |
| `INA` | (ServoINA) print INA219 current readings. | `INA` |

## ADS1299 / EMG commands (`ErisADS1299`, `ErisADS131`, `ErisAnalog`)

| Command | Purpose |
|---------|---------|
| `EMG` | Print latest EMG buffer contents. |
| `A` | Print latest analog samples (ErisAnalog). |
| `EMG2` | Alternate channel set (selected flavors). |

## Motor / actuator commands (`ErisDCMotor`, `ErisLeg`)

| Command | Purpose |
|---------|---------|
| `MOT_F` / `MOT_B` | Run motor forward / backward. |
| `MOT_STOP` / `MOT_OFF` | Stop / disable the motor. |
| `POT` | Print current potentiometer value. |
| `LC` | Print latest load-cell sample (`ErisLeg`). |
| `JOINT` | Print joint angles (`ErisLeg`). |
| `IPK` / `IPA` / `IP?` / `IP` | PID-tuning helpers (gains, query). |

## Stepper / G-code commands (`ErisStepper`)

A TMC2209 axis: STEP/DIR for motion, UART for configuration. Coordinates are
absolute millimetres; `F` is millimetres per **minute**, the G-code convention,
and persists until changed. Words are space-separated (`G0 X10 F600`) because
Eris tokenizes on whitespace — `G0X10` will not parse. `G1` is deliberately not
implemented; see the flavor README.

| Command | Purpose |
|---------|---------|
| `G0 X<mm>` | Move to an absolute position at the current feedrate. |
| `G0 X<mm> F<mm/min>` | Set the feedrate, then move at it. |
| `G0 F<mm/min>` | Set the feedrate only; nothing moves. |
| `G0` | Report position, target, feedrate, velocity and moving/idle. |
| `STEP` | Print the buffered axis telemetry as text. |
| `TMC` | Driver status: UART link, chip version, decoded `DRV_STATUS`. |
| `TMC I <mA>` | Set motor RMS current over UART, live. |
| `TMC U <n>` | Set microsteps (power of two, 1..256) over UART, live. |
| `TMC S <0\|1>` | SpreadCycle / StealthChop over UART, live. |
| `SG` | Report the live StallGuard4 load reading, its threshold, and whether the hard-stop detector is armed / tripped. |
| `SG <0..255>` | Set the stall threshold (`SGTHRS`) live. Higher trips earlier; must be tuned per machine. |
| `SG CLR` | Clear the latched stall flag (a new `G0`, `ZERO` or `EN 1` also clears it). |
| `EN <0\|1>` | Release / energize the motor (releasing also cancels the move). |
| `ZERO` | Define the current position as 0 mm. |
| `STOP` | Decelerate to a halt and cancel the move. |

Hard-stop detection is StallGuard4-based, not current-based: a chopper driver
holds coil current constant, so hitting a stop does not raise it. See the flavor
README for how to tune `SGTHRS`.

## NextFlex commands

| Command | Purpose |
|---------|---------|
| `ETI` | Toggle/query ETI driver mode. |
| `TPAC` | TPAC sensor read (`ErisTapok`). |
| `GAIT` | Stream gait-phase output (`ErisTapok2`). |

## Feature-stream control (where present)

| Command | Purpose |
|---------|---------|
| `F_ON` / `F_OFF` | Enable / disable on-device feature extraction. |
| `F_INFO` | Report current feature config. |
| `F_R <n>` / `F_WIN <ms>` | Set feature decimation / window. |
| `F_MASK <bits>` | Mask which features are streamed. |
| `F_IDX` / `F_CLASS` | Report classifier index / class label. |
| `FAIL` | Inject a fail packet (testing). |

## How to discover what a flavor supports

Ask the board: `HELP` lists every registered command (and, for flavors using
`ERIS_FEATURE_TABLE`, the `S_F` feature names); `PDESC` lists its parameters.
From the source:

```bash
grep '"' Firmware/Flavors/<Flavor>/serialcommand.cpp | grep addCommand
grep '"' Firmware/Flavors/<Flavor>/streaming.cpp     | grep -E 'strncmp|ERIS_FEATURE'
```

That dump is authoritative; this document is a curated overview.
