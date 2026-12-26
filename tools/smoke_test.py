"""Hardware smoke test: connect to a flashed board and check it end to end.

    python tools/smoke_test.py --port COM3 --features SINE ADC
    python tools/smoke_test.py --port 192.168.1.50 --transport wifi --features SINE ADC
    python tools/smoke_test.py --port Eris-Bare --transport ble --features SINE

Run it on every board before a release, and after any change to the RTOS
layer, Packet, or a transport -- the changes that compile fine and then fail
on the bench. Exit status 0 = every check passed.

Checks:
  link        the driver connects; VER answers (protocol 2) or not (protocol 1)
  describe    DESC describes every requested feature
  help        HELP lists the requested features (protocol 2, table flavors)
  params      PDESC parses; GET/SET of the first parameter round-trips
  tsync       TSYNC answers; reports the round-trip time
  stream      for --duration seconds: each feature delivers samples at the
              expected rate (STATS rate, or --rate), timestamps strictly
              increase, no gap longer than --max-gap periods
  integrity   no CRC errors, no COBS decode errors
  health      STATS: no dropped samples, every thread has >= --min-stack bytes
              of stack left, no packet overflow

The checks are also importable (run_checks) so CI runs them against
tools/webui_mock.py.
"""
import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', 'drivers', 'python')))


class Report:
    def __init__(self, out=print):
        self.results = []
        self.out = out

    def check(self, name, ok, detail=''):
        self.results.append((name, bool(ok), detail))
        self.out('%-10s %s  %s' % (name, 'PASS' if ok else 'FAIL', detail))
        return ok

    def skip(self, name, why):
        self.out('%-10s skip  %s' % (name, why))

    @property
    def passed(self):
        return all(ok for _, ok, _ in self.results)


def run_checks(e, features, duration=5.0, rate=None, max_gap=3.0, min_stack=256,
               clock=time.monotonic, sleep=time.sleep, out=print):
    r = Report(out)
    r.check('link', True, 'protocol %d, firmware %s' % (e.version, e.firmware))
    if e.schemas is not None:
        r.check('describe', all(f in e.schemas for f in features),
                ', '.join('%s(%d fields)' % (f, len(e.schemas[f]['fields'])) for f in features if f in e.schemas))
    v2 = e.version >= 2
    if v2:
        h = e.help()
        if h['features']:
            r.check('help', all(f in h['features'] for f in features), 'features: ' + ' '.join(h['features']))
        else:
            r.skip('help', 'flavor does not use ERIS_FEATURE_TABLE')
        p = e.params()
        if p:
            name = sorted(p)[0]
            v = e.get(name)
            back = e.set(name, v)
            r.check('params', back == v, '%d parameters; %s=%s round-trips' % (len(p), name, v))
        else:
            r.skip('params', 'no parameters registered')
        s = e.sync_clock(n=10)
        r.check('tsync', s['rtt_ms'] < 200, 'round trip %.1f ms' % s['rtt_ms'])
        e.stats(reset=True)
    else:
        r.skip('protocol2', 'firmware predates VER: help/params/tsync/health not checked')

    counts = {f: 0 for f in features}
    last = {f: None for f in features}
    worst_gap = {f: 0.0 for f in features}
    backwards = {f: 0 for f in features}
    e.start()
    t_end = clock() + duration
    while clock() < t_end:
        for packet in e.read()['D']:
            for f in features:
                for smp in packet.get(f, []):
                    t = float(smp['timestamp']) if 'timestamp' in smp else None
                    counts[f] += 1
                    if t is not None and last[f] is not None:
                        if t <= last[f]:
                            backwards[f] += 1
                        worst_gap[f] = max(worst_gap[f], t - last[f])
                    if t is not None:
                        last[f] = t
        sleep(0.002)

    stats = e.stats() if v2 else {}
    e.sendCommand('S_OFF')
    for f in features:
        expect = rate if rate else stats.get(f, {}).get('rate')
        got = counts[f] / duration
        if expect:
            ok = abs(got - expect) <= max(0.1 * expect, 2)
            period_ms = 1000.0 / expect
            ok = ok and backwards[f] == 0 and worst_gap[f] <= max_gap * period_ms
            r.check('stream', ok, '%s: %.1f/s (expected %.1f), worst gap %.1f ms, %d out of order'
                    % (f, got, expect, worst_gap[f], backwards[f]))
        else:
            r.check('stream', counts[f] > 0 and backwards[f] == 0,
                    '%s: %.1f/s (no expected rate: pass --rate), %d out of order' % (f, got, backwards[f]))
    r.check('integrity', e.crc_errors == 0 and e.decode_errors == 0,
            'CRC errors %d, decode errors %d, CRC %s' % (e.crc_errors, e.decode_errors,
                                                         'on' if e._crc is True else 'off'))
    if v2:
        dropped = {k: v.get('dropped') for k, v in stats.items() if v.get('dropped')}
        low = {k: v['stack'] for k, v in stats.items()
               if isinstance(v.get('stack'), int) and 0 <= v['stack'] < min_stack}
        overflow = stats.get('sys', {}).get('pkt_overflow', 0)
        r.check('health', not dropped and not low and not overflow,
                'dropped %s; low stack %s; packet overflow %s; heap %s' % (
                    dropped or 'none', low or 'none', overflow, stats.get('sys', {}).get('heap')))
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', required=True)
    ap.add_argument('--transport', default='serial', choices=['serial', 'wifi', 'ble'])
    ap.add_argument('--features', nargs='+', required=True)
    ap.add_argument('--duration', type=float, default=5.0)
    ap.add_argument('--rate', type=float, default=None, help='expected samples/s per feature (default: STATS rate)')
    ap.add_argument('--max-gap', type=float, default=3.0, help='largest allowed gap, in sample periods')
    ap.add_argument('--min-stack', type=int, default=256, help='least free stack per thread, bytes')
    ap.add_argument('--token', default=None)
    ap.add_argument('--no-crc', action='store_true')
    a = ap.parse_args()
    from eris.eris import Eris
    e = Eris(a.features, port=a.port, transport=a.transport, crc=not a.no_crc, token=a.token)
    try:
        r = run_checks(e, a.features, a.duration, a.rate, a.max_gap, a.min_stack)
    finally:
        try:
            e.stop()
        except Exception:
            pass
    print('\n%s' % ('ALL PASSED' if r.passed else 'FAILED'))
    sys.exit(0 if r.passed else 1)


if __name__ == '__main__':
    main()
