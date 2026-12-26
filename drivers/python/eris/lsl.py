"""Publish Eris features as Lab Streaming Layer (LSL) streams.

LSL is how labs line up instruments: motion capture, force plates, EEG and
now Eris appear on one clock, and LabRecorder saves them together.

    from eris.eris import Eris
    from eris.lsl import LSLBridge

    e = Eris(['SINE', 'ADC'], port='COM3')
    bridge = LSLBridge(e)            # one LSL outlet per feature
    e.start()
    bridge.run()                     # until Ctrl+C (or run(duration=60))

Each feature becomes a stream named "<prefix>_<feature>" (type "Eris"),
with one float32 channel per value field (the timestamp field is not a
channel; it becomes the LSL timestamp). Channel labels come from DESC.

Timestamps: with protocol-2 firmware the bridge syncs the board clock to
pylsl.local_clock() (TSYNC, re-synced every resync_s seconds) and stamps each
sample with its board time mapped onto the LSL clock -- the sample instant, not
the moment USB or WiFi delivered it. Older firmware: arrival time.

Needs pylsl (pip install pylsl), imported only when a bridge is created.
"""
import time

from .protocol import value_fields, time_field


def _pylsl():
    try:
        import pylsl
    except ImportError as ex:
        raise ImportError('eris.lsl needs pylsl: pip install pylsl') from ex
    return pylsl


class LSLBridge:
    def __init__(self, eris, prefix='Eris', srate=None, source_id=None, sync=True, resync_s=10.0):
        '''srate: nominal rate per feature (dict or number); default irregular (0).
        source_id: stable id so LSL recorders reconnect to the same stream
        after a restart; defaults to "<prefix>_<feature>".'''
        self.lsl = _pylsl()
        self.e = eris
        if not eris.schemas:
            raise RuntimeError('LSLBridge needs DESC schemas (create Eris without format=)')
        self.sync = sync and eris.version >= 2
        self.resync_s = resync_s
        self._last = 0.0
        self.outlets = {}
        self.channels = {}
        self.timefield = {}
        self.pushed = {f: 0 for f in eris.features}
        for f in eris.features:
            sch = eris.schemas[f]
            tf = time_field(sch)
            chans = [n for n in value_fields(sch) if n != tf]
            rate = srate.get(f, 0) if isinstance(srate, dict) else (srate or 0)
            info = self.lsl.StreamInfo('%s_%s' % (prefix, f), 'Eris', len(chans), rate,
                                       'float32', source_id or '%s_%s' % (prefix, f))
            ch = info.desc().append_child('channels')
            for n in chans:
                c = ch.append_child('channel')
                c.append_child_value('label', n)
            info.desc().append_child_value('firmware', str(eris.firmware))
            self.outlets[f] = self.lsl.StreamOutlet(info)
            self.channels[f] = chans
            self.timefield[f] = tf
        if self.sync:
            self._resync()

    def _resync(self):
        try:
            self.e.sync_clock(clock=self.lsl.local_clock)
        except RuntimeError:
            self.sync = False
        self._last = time.monotonic()

    def push(self, out):
        '''Push the D packets of one Eris.read() result.'''
        if self.sync and time.monotonic() - self._last > self.resync_s:
            self._resync()
        now = self.lsl.local_clock()
        for packet in out.get('D', []):
            for f, samples in packet.items():
                if f not in self.outlets:
                    continue
                tf, chans, outlet = self.timefield[f], self.channels[f], self.outlets[f]
                for s in samples:
                    ts = self.e.board_to_host(float(s[tf])) if (self.sync and tf) else now
                    outlet.push_sample([float(s[c]) for c in chans], ts)
                    self.pushed[f] += 1

    def run(self, duration=None, poll_s=0.002):
        '''Read and push until duration elapses (or forever / Ctrl+C).'''
        end = None if duration is None else time.monotonic() + duration
        try:
            while end is None or time.monotonic() < end:
                self.push(self.e.read())
                time.sleep(poll_s)
        except KeyboardInterrupt:
            pass
        return self.pushed
