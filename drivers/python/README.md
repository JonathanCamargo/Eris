# Eris Python driver

Host-side driver for the Eris firmware. Connects to an Arduino/Teensy/SAMD21 running an Eris flavor, configures streaming features, and decodes the COBS-framed serial packets into typed Python records.

## Install

```bash
pip install -e .                 # editable install (recommended during development)
# or
pip install .                    # regular install
# optional extras for SD-card binary parsing & dataframes:
pip install -e ".[analysis]"
```

## Quick start

```python
from eris.eris import Eris

# Open the serial port and select the streaming features.
# 'SineWave' is the canonical built-in feature exposed by every flavor.
e = Eris(features=['SineWave'], format=['float'], port='COM3')
e.start()  # sends S_TIME + S_ON

while True:
    out = e.read()        # returns dict with keys 'D', 'T', 'E'
    for pkt in out['D']:
        print(pkt['SineWave'])

e.stop()                   # sends S_OFF
```

The `features` list must match feature names registered in the flavor's `streaming.cpp` (the `AddFunction` strncmp checks). The `format` list is a parallel list of Construct/struct format strings for decoding each feature.

## Examples

| File | What it does |
|------|--------------|
| `Examples/SineWave.py` | Stream the built-in sine wave; takes `--port` / `--duration` flags |
| `Examples/SineWaveWiFi.py` | Same over WiFi (ESP32): `--host 192.168.1.50 --features SINE ADC` |
| `Examples/BandwidthTest.py` | Measure max throughput against an `ErisBandwidthTest` build |
| `Examples/SineWaveROS.py` | Bridge SineWave samples to a ROS1 topic |
| `Examples/BandwidthTest.ipynb` | Interactive bandwidth notebook |
| `Examples/RecordSession.py` | Record to CSV (or HDF5) with `session.json`: firmware, schema, clock fit |
| `Examples/StreamToLSL.py` | Publish features as Lab Streaming Layer streams (`pip install pylsl`) |
| `Examples/Params.py` | List / set the board's runtime parameters (`--set sine.freq 2.5`) |
| `Examples/Health.py` | Show the board's health report (`STATS`), optionally every N seconds |
| `../../tools/smoke_test.py` | End-to-end check of a flashed board; exit status 0 = pass |

Set `ERIS_PORT` in your environment to skip the `--port` flag in the examples.

## Protocol 2: parameters, health, CRC, clock sync

On connect the driver asks `VER`. Firmware that answers (protocol 2) gets:

```python
e = Eris(['SINE', 'ADC'], port='COM3')     # crc=True by default
e.params()               # {'sine.freq': {'type': 'f32', 'min': 0.01, 'max': 50, 'units': 'Hz', 'value': 1}, ...}
e.set('sine.freq', 2.5)  # range-checked on the board; returns the value in effect
e.get('sine.amp')
e.stats()                # {'ADC': {'rate': 100.0, 'jitter_ms': 0.1, 'late': 0, 'dropped': 0, 'stack': 1844}, 'sys': {...}}
e.help()                 # {'commands': [...], 'features': [...]}
e.sync_clock()           # board clock vs host clock (TSYNC); call again later to track drift
e.board_to_host(t_ms)    # a sample's timestamp on the host clock
e.crc_errors, e.decode_errors
```

Older firmware (no `VER` reply) still works exactly as before; the methods
above raise a clear error there. All requests are safe while streaming:
data that arrives while waiting for a reply is kept for the next `read()`.

## Recording and LSL

```python
from eris.recorder import Recorder, read_sd_file
with Recorder(e, 'trial01') as rec:      # or fmt='h5'
    e.start()
    while recording:
        rec.write(e.read())
```

writes `trial01/<FEATURE>.csv` (fields in DESC order plus `host_time`, the
sample's own board time mapped onto the host clock), `session.json` (firmware,
`VER`, DESC schemas, clock fit, sample counts, CRC errors, your `meta=`) and
`log.txt`. `read_sd_file()` decodes the board's own SD recordings, whose
first line is the DESC schema.

```python
from eris.lsl import LSLBridge           # pip install pylsl
LSLBridge(e).run()                       # one LSL stream per feature, Eris_<FEATURE>
```

timestamps every sample with its board time on the LSL clock, so Eris lines
up with motion capture, force plates or EEG in LabRecorder.

## Tests

`python -m pytest drivers/python/tests` runs the driver, recorder, LSL bridge
and smoke-test checks against `tools/webui_mock.py`'s device, in-process with
a simulated clock (no hardware, no sockets, under a second). CI runs them.

## WiFi (ESP32)

ESP32 flavors that call `SerialCom::useWiFi(...)` (e.g. `ErisESP32Web`) carry the
same byte stream on raw TCP port 5000:

```python
e = Eris(['SINE', 'ADC'], port='192.168.1.50', transport='wifi')   # or 'eris.local', 'host:port'
e = Eris(['SINE'], port='eris.local', transport='wifi', token='...')   # board uses setWiFiToken()
```

`eris/tcpport.py` provides the pyserial-style port. (pyserial's own `socket://`
handler is not used: its `in_waiting` is 0/1, not a byte count.) The board also
serves a live web page at `http://<board>/`. To work on the driver or the page
without hardware, run `python tools/webui_mock.py` from the repo root and connect
to `localhost`.

## Baud rate

The driver opens the port at 12 Mbps (matches the firmware-side high-speed USB endpoint). The 115200 console baud is only used by the bootloader / `Serial.print` debug output.

## ROS integration

ROS1 (catkin) workspace lives in `ros_ws/`; the message handlers are in `roshandlers/`. See `Examples/SineWaveROS.py` and the top-level repo README for setup.

## Layout

```
drivers/python/
  eris/                 -- package: driver class, custom types
  Examples/             -- runnable scripts and notebooks
  flavors/              -- per-flavor convenience wrappers
  featureextraction/    -- post-processing helpers (optional)
  ros_ws/               -- ROS1 catkin workspace
  roshandlers/          -- ROS1 message bridges
  pyproject.toml        -- packaging
  requirements.txt      -- legacy; use pyproject.toml instead
```
