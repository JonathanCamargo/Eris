"""Test fixtures: the driver against tools/webui_mock.Device, in-process.

FakePort is a pyserial-style port whose far end is the mock device: writes are
fed to Device.command, and the device's packets come back through
in_waiting/read. A fake clock drives both the device and the driver, so clock
sync and streaming are deterministic and need no sleeping.
"""
import os
import sys
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..')))                      # eris package
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', '..', '..', 'tools')))  # webui_mock

import webui_mock  # noqa: E402


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakePort:
    """The device end of the link. Each read advances the clock a little and
    lets the device stream, as a real board would between polls."""

    def __init__(self, device, clock, step=0.002):
        self.dev = device
        self.clock = clock
        self.step = step
        self.rx = bytearray()
        self.is_open = True
        self.corrupt_next = 0          # flip a byte in the next N data packets
        device.sinks.add(self._sink)

    def _sink(self, data):
        if self.corrupt_next and len(data) > 6 and data[1:2] == b'D' or (
                self.corrupt_next and len(data) > 6 and self.dev.binary):
            data = bytearray(data)
            data[4] ^= 0x01            # inside the packet, never the 0x00 delimiter
            self.corrupt_next -= 1
            data = bytes(data)
        self.rx += data

    def write(self, data):
        self.dev.feed('host', bytes(data))
        return len(data)

    def flush(self):
        pass

    @property
    def in_waiting(self):
        self.clock.sleep(self.step)
        self.dev.tick()
        return len(self.rx)

    def read(self, n=1):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def close(self):
        self.is_open = False


@pytest.fixture
def clock(monkeypatch):
    c = FakeClock()
    monkeypatch.setattr(webui_mock.time, 'monotonic', c)
    import eris.eris as erismod
    # The driver's own waits: time() for deadlines, sleep() between polls.
    monkeypatch.setattr(erismod, 'time', c)
    monkeypatch.setattr(erismod, 'sleep', c.sleep)
    monkeypatch.setattr(erismod, 'monotonic', c)
    import eris.recorder as recmod
    monkeypatch.setattr(recmod.time, 'monotonic', c)
    return c


@pytest.fixture
def device(clock):
    return webui_mock.Device()        # boots streaming ASCII, like bootDefaults(..., true)


@pytest.fixture
def port(device, clock):
    return FakePort(device, clock)


@pytest.fixture
def connect(port):
    from eris.eris import Eris

    def _connect(features=('SINE', 'ADC'), **kw):
        return Eris(list(features), port=port, transport='port', **kw)
    return _connect


@pytest.fixture
def fake_pylsl(monkeypatch):
    """A stand-in pylsl that records what would have been published."""
    mod = types.ModuleType('pylsl')
    mod.outlets = []

    class Node:
        def __init__(self):
            self.kids = []
            self.values = {}

        def append_child(self, name):
            n = Node()
            self.kids.append((name, n))
            return n

        def append_child_value(self, k, v):
            self.values[k] = v

    class StreamInfo:
        def __init__(self, name, type_, n, rate, fmt, source_id):
            self.name, self.type, self.n, self.rate, self.fmt, self.source_id = name, type_, n, rate, fmt, source_id
            self._desc = Node()

        def desc(self):
            return self._desc

    class StreamOutlet:
        def __init__(self, info):
            self.info = info
            self.samples = []
            mod.outlets.append(self)

        def push_sample(self, values, ts):
            self.samples.append((values, ts))

    mod.StreamInfo = StreamInfo
    mod.StreamOutlet = StreamOutlet
    mod.local_clock = lambda: webui_mock.time.monotonic()
    monkeypatch.setitem(sys.modules, 'pylsl', mod)
    return mod
