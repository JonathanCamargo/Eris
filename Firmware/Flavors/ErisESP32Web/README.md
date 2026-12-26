# ErisESP32Web

Eris over **WiFi** on the ESP32. The board serves a live web page that plots
every sample, records to CSV and has a command console. The same board also
accepts the Python driver over the network. USB keeps working as before.

Streams two features:

| Feature | Type | What |
|---|---|---|
| `SINE` | `floatSample_t` | the built-in reference sine, 1 Hz (parameters `sine.freq`, `sine.amp`) |
| `ADC` | `AnalogSample<4>` | 4 analog inputs at 100 Hz, in volts, on `ERIS_ADC(0..3)` (ADC1, WiFi-safe) |

Plus a parameter `led` (the board LED), to show how a flavor adds its own.

> **Status:** compile-verified for ESP32 and ESP32-S3 (arduino-esp32 3.3.11),
> also with every option on (setup mode, token, OTA). The transport passes
> host-side tests (`eriscommon/extras/host_tests/wifi_transport`) and the page
> was exercised against `tools/webui_mock.py`. It has **not yet been flashed to
> hardware**: run `tools/smoke_test.py` on the first board.

## Quick start

1. **Pick how it connects.**
   - *Your network:* copy `wifi_secrets.example.h` to `wifi_secrets.h` and fill
     in the SSID and password. `wifi_secrets.h` is git-ignored.
   - *No setup:* leave it out. The board creates a network called
     **`Eris-Web`** (password `erisdemo`, set in `configuration.h`).
   - *Pick it from a phone:* `#define ERIS_WIFI_SETUP` (in `wifi_secrets.h`).
     With no network saved, the board opens `Eris-Web`; join it and open
     **http://192.168.4.1/setup**, choose a network, save. The board restarts
     and joins it; if it ever can't, the setup network comes back. `WIFI FORGET`
     clears the saved network.
   - Optional in `wifi_secrets.h`: `ERIS_WIFI_TOKEN` (every client must
     present it; the page asks once, or open `http://<board>/#token=...`),
     `ERIS_OTA_PASS` (firmware updates over WiFi: the board appears under
     Tools > Port in the Arduino IDE).
2. Flash it and open Serial Monitor (921600 baud). Once connected it prints:
   ```
   WiFi up. Web page:  http://192.168.1.50/
                  or:  http://eris.local/
   Python: Eris([...], port='192.168.1.50', transport='wifi')
   ```
   In access-point mode, join `Eris-Web` and open **http://192.168.4.1/**.
3. Open the page. It connects by itself, reads the record layout from the
   firmware (`DESC`) and starts plotting.

### The page

- **Features** box + **Apply**: any names `S_F` accepts, space separated.
  The box is pre-filled with what is streaming now.
- **Streaming**, **Zero time** (`S_TIME`), window length, **Pause**.
- **Record** keeps every sample in the browser. **Save CSV** downloads one file
  per feature.
- Hover a plot to read exact values. Click a legend entry to hide a signal.
- **Controls**: a slider or checkbox per parameter the firmware registered
  (`PDESC`); moving it sends `SET`. Here: `sine.freq`, `sine.amp`, `led`.
- **Health**: the `STATS` report (rate, jitter, dropped samples, free stack per
  thread, heap); **Refresh** or every 2 s. Red rows need attention.
- The console sends any command and shows text and error packets.

### Python

```python
from eris.eris import Eris
e = Eris(['SINE', 'ADC'], port='192.168.1.50', transport='wifi')  # or 'eris.local'
e.start()
out = e.read()
```

No `format=` is needed: the driver reads the layout with `DESC`. See
`drivers/python/Examples/SineWaveWiFi.py`.

## Adding WiFi to any ESP32 flavor

Nothing in this flavor is special. The transport lives in eriscommon
(`modules/wifi_transport.{h,cpp}`, page in `modules/wifi_webui.h`). Two steps:

```cpp
#include <WiFi.h>      // literal include: puts the library on the include path
#include <ESPmDNS.h>   // optional: http://<hostname>.local/

void setup() {
  ...
  SerialCom::useWiFi("ssid", "password", "myboard");   // join a network, or
  SerialCom::useWiFiAP("MyBoard", "password8+");       // create one, or
  SerialCom::useWiFiSetup("MyBoard", "password8+");    // pick one from a phone
  SerialCom::setWiFiToken("...");                      // optional
  SerialCom::useOTA("...");                            // optional; + #include <ArduinoOTA.h>
  ERIS_RUN(start);
}
```

Every feature whose sample type has an `ERIS_DESCRIBE` block plots on the page
with no extra code. Undescribed types show a warning instead.

You can also serve your own page: call `WiFiTransport::setPage(myHtml)` before
`ERIS_RUN`. Use the built-in page as a template; it is a complete WebSocket
client for the protocol.

## How it works

| Port | What |
|---|---|
| 80 `/` | the page (about 14 KB, self-contained: no CDN, so it works in AP mode with no internet) |
| 80 `/ws` | WebSocket: binary frames carry the exact COBS byte stream; text frames from the browser are commands |
| 5000 | raw TCP: the same byte stream, for the Python driver |
| USB | unchanged while no network client is connected |

- **Output routing.** Network clients take the output over at the next frame
  boundary (`0x00` after a COBS packet, `\n` after an ASCII line). They hand it
  back to USB when the last one disconnects. A frame is never split between
  the two.
- **Commands** are accepted from USB, TCP and the page all at once. Only one
  controller should drive the board at a time. The page and the Python driver
  both send `S_OFF`/`S_F`/`DESC` when they connect, so opening the page while
  a script is recording reconfigures the script's stream.
- **Newest client wins.** A second page, or a reconnecting script, replaces
  the previous connection of its kind. Dead sockets from a phone that went to
  sleep cannot lock you out. A replaced page shows "taken over by another
  page" and a **Reconnect** button instead of reconnecting on its own (two
  open tabs would otherwise keep evicting each other).
- **Clean frames.** Every connect or disconnect restarts the outbound queue on
  a packet boundary, so a client never receives half a packet. A client that
  stays connected while another comes or goes can lose the one packet it was
  in the middle of; decoders discard it.
- **Commands from USB and the network don't mix.** Once a command line starts
  arriving from one side, the other waits for its newline (or for 0.5 s of
  silence).
- **Mode.** The page and the driver switch the board to binary (`S_MODE BIN`).
  When they leave, USB carries binary until you send `S_MODE ASCII` again.
- **Threads.** All socket work runs on one `WiFiTransport` thread pinned to
  the Eris core. The rest of Eris only touches two ring buffers. A full
  outbound ring back-pressures the writer instead of dropping bytes. After
  2 s with no progress the link counts as stalled: writers then drop at once
  (counted in `WIFI`'s `dropped=`) until the queue drains to half, instead of
  each waiting 2 s again.
- `WIFI` command: reports mode, IP, RSSI, connected clients and dropped bytes.

## Limits and gotchas

- **ADC2 is off-limits with WiFi on.** Use `ERIS_ADC(n)`; the
  `ERIS_PIN_ASSERT_ADC1` lines in `configuration.h` reject ADC2 pins at build
  time.
- **Plain HTTP / WS.** Without a token, anyone on the same network can open
  the page and send commands. `ERIS_WIFI_TOKEN` (`setWiFiToken`) keeps casual
  users out, but it travels in plain text: it is not encryption, so still use
  the access point with a password or a network you trust. The setup page
  exists only while the setup access point is up, and OTA refuses to start
  without a password. Other *websites* cannot reach the board: the WebSocket upgrade is refused
  (403) unless the browser's `Origin` matches `Host` and `Host` is the board's
  IP or `<hostname>[.local]`, which also blocks DNS-rebinding tricks. Clients
  that send no `Origin` (scripts, tools) are allowed.
- **Station-mode latency.** Modem sleep is disabled (`WiFi.setSleep(false)`)
  for latency, which costs roughly 100 mA of extra current.
- **Throughput.** Streaming ticks every 20 ms over WiFi
  (`ERIS_WIFI_STREAM_PERIOD_MS`). A few kHz of float samples is comfortable;
  the link itself is far faster than any Eris sensor.
- `.local` names need mDNS on the client (built into macOS, iOS, Windows 10+
  and most Linux desktops). Android browsers often do not resolve them, so
  use the IP address there.
