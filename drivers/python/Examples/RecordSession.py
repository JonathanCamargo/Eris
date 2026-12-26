"""Record a session to self-describing files (eris.recorder).

    python RecordSession.py --port COM3 --features SINE ADC --duration 30 --out trial01
    python RecordSession.py --port 192.168.1.50 --transport wifi --features SINE ADC --format h5

CSV: trial01/<FEATURE>.csv + session.json (firmware, DESC schema, clock fit) +
log.txt. HDF5: trial01.h5. host_time is the board's own sample clock mapped
onto the host clock (TSYNC), not USB/WiFi arrival time.
"""
import time

from _connect import parser, connect
from eris.recorder import Recorder


def main():
    p = parser(__doc__.split('\n')[0], features=('SINE', 'ADC'))
    p.add_argument('--duration', type=float, default=10.0)
    p.add_argument('--out', default='session')
    p.add_argument('--format', default='csv', choices=['csv', 'h5'])
    a = p.parse_args()
    e = connect(a)
    with Recorder(e, a.out, fmt=a.format, meta={'script': 'RecordSession.py'}) as rec:
        e.start()
        end = time.monotonic() + a.duration
        while time.monotonic() < end:
            rec.write(e.read())
            time.sleep(0.005)
        e.sendCommand('S_OFF')
    print('saved', rec.counts, 'to', a.out)
    e.stop()


if __name__ == '__main__':
    main()
