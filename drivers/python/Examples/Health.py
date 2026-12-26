"""Show the board's health report (STATS): per-sensor rate, jitter, dropped
samples, free stack per thread, heap.

    python Health.py --port COM3 --features SINE ADC --watch 2
"""
import time

from _connect import parser, connect


def show(st):
    sys_ = st.pop('sys', {})
    print('up %ss  heap %s (min %s)  packet overflow %s  crc %s' % (
        sys_.get('up_s'), sys_.get('heap'), sys_.get('minheap'), sys_.get('pkt_overflow'), sys_.get('crc')))
    print('%-10s %8s %9s %6s %8s %7s' % ('thread', 'rate/s', 'jitter', 'late', 'dropped', 'stack'))
    for name, r in st.items():
        print('%-10s %8s %9s %6s %8s %7s' % (name, r.get('rate', ''), r.get('jitter_ms', ''),
                                            r.get('late', ''), r.get('dropped', ''), r.get('stack', '')))


def main():
    p = parser(__doc__.split('\n')[0])
    p.add_argument('--watch', type=float, default=0, help='repeat every N seconds while streaming')
    a = p.parse_args()
    e = connect(a)
    e.start()
    try:
        while True:
            time.sleep(a.watch or 1.0)
            e.read()                       # keep the stream drained
            show(e.stats())
            if not a.watch:
                break
            print()
    except KeyboardInterrupt:
        pass
    e.stop()


if __name__ == '__main__':
    main()
