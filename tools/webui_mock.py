"""Fake Eris-over-WiFi device, for developing the web page and testing the
Python driver without flashing a board.

Serves exactly what WiFiTransport serves on an ESP32:

  http://localhost:8080/      the built-in page, read straight from
                              eriscommon/src/modules/wifi_webui.h
  http://localhost:8080/info.json, /setup (with --setup)
  ws://localhost:8080/ws      the WebSocket the page talks to
  tcp localhost:5000          raw byte stream, for
                              Eris(['SINE','ADC'], port='localhost', transport='wifi')

and speaks the same protocol (ERIS_PROTOCOL_VERSION 2): COBS packets with the
optional CRC-16, INFO / VER / HELP / HELLO / WIFI / S_F / S_ON / S_OFF / S_MODE /
S_TIME / S_CRC / DESC / STATS / PDESC / SET / GET / TSYNC. Two features: SINE
(timestamp, value; parameters sine.freq / sine.amp) and ADC (timestamp,
ch0..ch3), 100 Hz each, plus a boolean parameter `led`. Standard library only.

    python tools/webui_mock.py [--header PATH] [--http 8080] [--tcp 5000]
                               [--token T] [--setup] [--skew-ppm 50] [--offset-ms 1234]

--skew-ppm / --offset-ms make the device clock run fast/offset relative to the
host, for exercising Eris.sync_clock().

The Device class is also imported by the Python driver's tests
(drivers/python/tests), which drive it in-process through a fake port.
Edit wifi_webui.h, reload the browser tab: no restart needed.
"""
import argparse
import asyncio
import base64
import hashlib
import math
import os
import re
import struct
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_HEADER = os.path.normpath(os.path.join(
    HERE, '..', '..', 'ArduinoLibraries', 'eriscommon', 'src', 'modules', 'wifi_webui.h'))

PROTOCOL_VERSION = 2

ADC_DESC = 'timestamp:f32:t,ch0:f32,ch1:f32,ch2:f32,ch3:f32'


def crc16(data):
    """CRC-16/CCITT-FALSE, as Packet::crc16 in eriscommon."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    out = bytearray()
    block = bytearray()
    for b in data:
        if b == 0:
            out.append(len(block) + 1)
            out += block
            block = bytearray()
        else:
            block.append(b)
            if len(block) == 254:
                out.append(255)
                out += block
                block = bytearray()
    out.append(len(block) + 1)
    out += block
    return bytes(out) + b'\x00'


def read_page(header_path, name='ERIS_WEB_UI'):
    """A page constant from wifi_webui.h: all of its raw-string pieces joined
    (the page is split in two because MSVC caps one literal at ~16 KB)."""
    src = open(header_path, encoding='utf-8').read()
    start = src.index(name + '[]')
    end = src.index(';', src.index('ERISHTML";', start))
    return ''.join(re.findall(r'R"ERISHTML\((.*?)\)ERISHTML"', src[start:end + 1], re.S))


class Param:
    def __init__(self, name, ptype, lo, hi, units, value):
        self.name, self.type, self.lo, self.hi, self.units, self.value = name, ptype, lo, hi, units, value

    def fmt(self, v=None):
        v = self.value if v is None else v
        if self.type == 'f32':
            return ('%.6f' % v).rstrip('0').rstrip('.')
        return '%d' % int(v)


class Device:
    def __init__(self, skew_ppm=0.0, offset_ms=0.0):
        self.selected = ['SINE', 'ADC']    # as if the firmware called bootDefaults
        self.streaming = True
        self.binary = False                # boots in ASCII, like bootDefaults(..., true)
        self.crc = False
        self.skew = 1.0 + skew_ppm * 1e-6
        self.offset_ms = offset_ms
        self.t0 = time.monotonic()
        self.next_sample = {}
        self.sinks = set()                 # callables taking bytes
        self.line = {}
        self.dropped = 0
        self.params = {p.name: p for p in (
            Param('sine.freq', 'f32', 0.01, 50.0, 'Hz', 1.0),
            Param('sine.amp', 'f32', 0.0, 10.0, '', 3.3),
            Param('led', 'bool', 0, 1, '', 0),
        )}
        self.features = {
            # name: (DESC body, rate Hz, generator(t_ms) -> tuple of floats)
            'SINE': ('timestamp:f32:t,value:f32', 100,
                     lambda t: (self.params['sine.amp'].value *
                                math.sin(2 * math.pi * self.params['sine.freq'].value * t / 1000.0),)),
            'ADC': (ADC_DESC, 100,
                    lambda t: (1.65 + 1.2 * math.sin(t / 300.0),
                               1.65 + 0.8 * math.cos(t / 170.0),
                               0.5 + 0.1 * math.sin(t / 50.0),
                               3.0 * ((t // 500) % 2))),
        }

    def now_ms(self):
        return (time.monotonic() - self.t0) * 1000.0 * self.skew + self.offset_ms

    def emit(self, data):
        for sink in list(self.sinks):
            sink(data)

    def packet(self, ptype, payload=b''):
        body = ptype.encode() + payload
        if self.crc:
            body += struct.pack('<H', crc16(body))
        self.emit(cobs_encode(body))

    def text(self, s):
        self.packet('T', s.encode())

    def error(self, s='Command error'):
        self.packet('E', s.encode())

    def feed(self, key, data):
        buf = self.line.get(key, b'') + data
        *lines, rest = buf.split(b'\n')
        self.line[key] = rest
        for ln in lines:
            self.command(ln.decode(errors='replace').strip())

    COMMANDS = ['INFO', 'ON', 'OFF', 'SINE', 'S_TIME', 'TIME0', 'S_F', 'S_ON', 'S_OFF', 'S_MODE',
                'DESC', 'WIFI', 'KILL', 'START', 'VER', 'HELP', 'S_CRC', 'STATS', 'PDESC', 'SET',
                'GET', 'TSYNC', 'HELLO']

    def command(self, cmd):
        if not cmd:
            return
        print('cmd:', cmd)
        word, _, arg = cmd.partition(' ')
        args = arg.split()
        word = word.upper()
        if word == 'INFO':
            self.text('Firmware: "v3.0"ErisESP32Web (mock)')
        elif word == 'VER':
            self.text('VER proto=%d crc=1 stats=1 params=%d tsync=1 wifi=1 fw="v3.0"ErisESP32Web (mock)'
                      % (PROTOCOL_VERSION, len(self.params)))
        elif word == 'HELP':
            self.text('HELP ' + ' '.join(self.COMMANDS))
            self.text('HELP S_F ' + ' '.join(self.features))
            self.text('HELP END')
        elif word == 'HELLO':
            self.text(('HELLO ' + arg).strip())
        elif word == 'WIFI':
            self.text('WIFI MOCK ssid=localhost ip=127.0.0.1 rssi=0 tcp=0 ws=0 dropped=0 token=0 ota=0 setup=0')
        elif word == 'S_ON':
            self.streaming = True
        elif word == 'S_OFF':
            self.streaming = False
        elif word in ('S_TIME', 'TIME0'):
            self.t0 = time.monotonic()
            self.offset_ms = 0.0
            self.next_sample = {}
        elif word == 'S_MODE':
            self.binary = not arg.upper().startswith('ASCII')
        elif word == 'S_CRC':
            if args and args[0].upper() in ('ON', 'OFF'):
                self.crc = args[0].upper() == 'ON'
            elif args:
                return self.error('S_CRC expects ON or OFF')
            self.text('S_CRC ON' if self.crc else 'S_CRC OFF')
        elif word == 'S_F':
            bad = [n for n in args if n not in self.features]
            if bad:
                self.selected = []
                self.error('Command error: unknown feature %s' % bad[0])
            else:
                self.selected = args
                self.next_sample = {}
        elif word == 'DESC':
            for n in self.selected:
                self.text('DESC %s %s' % (n, self.features[n][0]))
            self.text('DESC END')
        elif word == 'STATS':
            if args and args[0].upper() == 'RESET':
                return self.text('STATS RESET')
            self.text('STATS sys up=%.1fs heap=201344 minheap=190112 pkt_overflow=0 crc=%d'
                      % (time.monotonic() - self.t0, int(self.crc)))
            self.text('STATS ADC rate=100.0 jitter=0.08ms late=0 dropped=%d stack=1844' % self.dropped)
            self.text('STATS SINE stack=2010')
            self.text('STATS CMD stack=2210')
            self.text('STATS STREAM stack=1990')
            self.text('STATS END')
        elif word == 'PDESC':
            for p in self.params.values():
                self.text('PDESC %s:%s:%s:%s:%s:%s' % (p.name, p.type, p.fmt(p.lo), p.fmt(p.hi),
                                                       p.units, p.fmt()))
            self.text('PDESC END')
        elif word in ('SET', 'GET'):
            p = self.params.get(args[0]) if args else None
            if p is None:
                return self.error('%s: unknown parameter' % word)
            if word == 'SET':
                if len(args) < 2:
                    return self.error('SET: missing value')
                v = args[1]
                try:
                    if p.type == 'bool' and v.lower() in ('on', 'true', 'off', 'false'):
                        val = 1 if v.lower() in ('on', 'true') else 0
                    else:
                        val = float(v) if p.type == 'f32' else int(v, 10)
                except ValueError:
                    return self.error('SET: value out of range')
                if not (p.lo <= val <= p.hi):
                    return self.error('SET: value out of range')
                p.value = val
            self.text('%s %s %s' % (word, p.name, p.fmt()))
        elif word == 'TSYNC':
            self.text('TSYNC %s %.3f' % (args[0] if args else '0', self.now_ms()))
        elif word in ('ON', 'OFF', 'KILL', 'START', 'SINE'):
            pass
        else:
            self.error('Command error')

    def tick(self):
        if not self.streaming or not self.selected:
            return
        now = self.now_ms()
        payload = bytearray()
        ascii_parts = []
        for n in self.selected:
            _, hz, gen = self.features[n]
            period = 1000.0 / hz
            t = self.next_sample.get(n, now)
            samples = []
            while t <= now and len(samples) < 16:
                samples.append((t,) + gen(t))
                t += period
            self.next_sample[n] = max(t, now - 1000)   # don't build an unbounded backlog
            payload.append(len(samples))
            for s in samples:
                payload += struct.pack('<%df' % len(s), *s)
            if samples:
                names = self.features[n][0].split(',')[1:]
                ascii_parts += ['%s.%s:%.3f' % (n, nm.split(':')[0], v)
                                for nm, v in zip(names, samples[-1][1:])]
        if self.binary:
            self.packet('D', bytes(payload))
        elif ascii_parts:
            self.emit((','.join(ascii_parts) + '\r\n').encode())


# ---------------------------------------------------------------------------
# Network side (only when run as a script)
# ---------------------------------------------------------------------------
dev = None
opts = None


async def streamer():
    while True:
        dev.tick()
        await asyncio.sleep(0.02)


async def tcp_client(reader, writer):
    print('TCP client connected')
    if opts.token:
        try:
            line = await asyncio.wait_for(reader.readline(), 3)
        except asyncio.TimeoutError:
            line = b''
        if line.strip() != ('AUTH ' + opts.token).encode():
            print('TCP client refused (bad token)')
            writer.close()
            return
    sink = writer.write
    dev.sinks.add(sink)
    try:
        while True:
            data = await reader.read(256)
            if not data:
                break
            dev.feed(id(writer), data)
    finally:
        dev.sinks.discard(sink)
        writer.close()
        print('TCP client gone')


def ws_frame(opcode, data):
    n = len(data)
    if n < 126:
        hdr = bytes([0x80 | opcode, n])
    else:
        hdr = bytes([0x80 | opcode, 126]) + struct.pack('>H', n)
    return hdr + data


current_ws = None   # newest page wins, as on the board


def upgrade_allowed(hdrs):
    """Same rule as the firmware: no Origin, or Origin == Host and Host is an
    IPv4 literal or this machine's name (the board uses <hostname>[.local])."""
    origin, host = hdrs.get('origin', ''), hdrs.get('host', '')
    if not origin:
        return True
    if '://' not in origin or origin.split('://', 1)[1].lower() != host.lower():
        return False
    name = host.split(':')[0].lower()
    return bool(re.fullmatch(r'[0-9.]+', name)) or name in ('localhost', 'eris', 'eris.local')


def respond(writer, status, ctype, body):
    if isinstance(body, str):
        body = body.encode()
    writer.write(('HTTP/1.1 %s\r\nContent-Type: %s\r\nCache-Control: no-store\r\n'
                  'Connection: close\r\nContent-Length: %d\r\n\r\n' % (status, ctype, len(body))).encode() + body)


async def http_client(reader, writer):
    global current_ws
    try:
        head = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), 5)
    except Exception:
        writer.close()
        return
    lines = head.decode(errors='replace').split('\r\n')
    target = lines[0].split(' ')[1] if ' ' in lines[0] else '/'
    path, _, query = target.partition('?')
    hdrs = {l.split(':', 1)[0].strip().lower(): l.split(':', 1)[1].strip()
            for l in lines[1:] if ':' in l}
    q = dict(kv.partition('=')[::2] for kv in query.split('&') if kv)

    if path == '/ws' and 'websocket' in hdrs.get('upgrade', '').lower():
        if not upgrade_allowed(hdrs):
            respond(writer, '403 Forbidden', 'text/plain', 'cross-origin refused\r\n')
            print('refused WebSocket from', hdrs.get('origin'))
            writer.close()
            return
        if opts.token and q.get('token') != opts.token:
            respond(writer, '403 Forbidden', 'text/plain', 'token required\r\n')
            print('refused WebSocket (bad token)')
            writer.close()
            return
        key = hdrs.get('sec-websocket-key', '')
        acc = base64.b64encode(hashlib.sha1(
            (key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').encode()).digest()).decode()
        writer.write(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n'
                      'Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n' % acc).encode())
        print('web client connected')
        if current_ws is not None:
            current_ws.write(ws_frame(0x8, struct.pack('>H', 4000)))   # replaced
            current_ws.close()
        current_ws = writer
        sink = lambda b: writer.write(ws_frame(0x2, b))
        dev.sinks.add(sink)
        try:
            while True:
                h = await reader.readexactly(2)
                op, ln = h[0] & 0x0F, h[1] & 0x7F
                if ln == 126:
                    ln = struct.unpack('>H', await reader.readexactly(2))[0]
                mask = await reader.readexactly(4) if h[1] & 0x80 else b'\0\0\0\0'
                data = bytes(b ^ mask[i % 4] for i, b in enumerate(await reader.readexactly(ln)))
                if op == 0x8:
                    writer.write(ws_frame(0x8, struct.pack('>H', 1000)))
                    break
                if op == 0x9:
                    writer.write(ws_frame(0xA, data))
                elif op in (0x0, 0x1, 0x2):
                    dev.feed(id(writer), data)
        except (asyncio.IncompleteReadError, ConnectionError):
            pass
        finally:
            dev.sinks.discard(sink)
            if current_ws is writer:
                current_ws = None
            writer.close()
            print('web client gone')
        return

    if path == '/info.json':
        respond(writer, '200 OK', 'application/json',
                '{"proto":%d,"token":%s,"setup":%s}' % (PROTOCOL_VERSION, 'true' if opts.token else 'false',
                                                        'true' if opts.setup else 'false'))
    elif path == '/setup' and opts.setup:
        if lines[0].startswith('POST'):
            respond(writer, '200 OK', 'text/html; charset=utf-8', read_page(opts.header, 'ERIS_SETUP_SAVED_PAGE'))
        else:
            respond(writer, '200 OK', 'text/html; charset=utf-8', read_page(opts.header, 'ERIS_SETUP_PAGE'))
    elif path in ('/', '/index.html'):
        respond(writer, '200 OK', 'text/html; charset=utf-8', read_page(opts.header))
    else:
        respond(writer, '404 Not Found', 'text/plain', '')
    await writer.drain()
    writer.close()


async def main():
    global dev, opts
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--header', default=DEFAULT_HEADER)
    ap.add_argument('--http', type=int, default=8080)
    ap.add_argument('--tcp', type=int, default=5000)
    ap.add_argument('--token', default=None, help='require this access token, like setWiFiToken()')
    ap.add_argument('--setup', action='store_true', help='serve /setup, like setup mode in AP')
    ap.add_argument('--skew-ppm', type=float, default=0.0, help='device clock runs fast by this much')
    ap.add_argument('--offset-ms', type=float, default=0.0, help='device clock starts at this value')
    opts = ap.parse_args()
    dev = Device(opts.skew_ppm, opts.offset_ms)
    h = await asyncio.start_server(http_client, '127.0.0.1', opts.http)
    t = await asyncio.start_server(tcp_client, '127.0.0.1', opts.tcp)
    print('page:   http://localhost:%d/   (from %s)' % (opts.http, opts.header))
    print('python: Eris([...], port="localhost:%d", transport="wifi"%s)'
          % (opts.tcp, ', token="%s"' % opts.token if opts.token else ''))
    async with h, t:
        await streamer()


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
