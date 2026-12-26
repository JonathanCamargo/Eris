"""List and change the board's runtime parameters (PDESC / SET / GET).

    python Params.py --port COM3                       # list
    python Params.py --port COM3 --set sine.freq 2.5   # change one
    python Params.py --port 192.168.4.1 --transport wifi --set led 1

Parameters are registered by the firmware (ErisParams::addFloat/addInt/addBool);
the reference sine registers sine.freq and sine.amp in every flavor.
"""
from _connect import parser, connect


def main():
    p = parser(__doc__.split('\n')[0])
    p.add_argument('--set', nargs=2, metavar=('NAME', 'VALUE'), action='append', default=[])
    a = p.parse_args()
    e = connect(a)
    for name, value in a.set:
        print('%s -> %s' % (name, e.set(name, value)))
    for name, info in e.params().items():
        print('%-14s %-5s %10s  [%s .. %s] %s' % (name, info['type'], info['value'],
                                                  info['min'], info['max'], info['units']))
    e.stop()


if __name__ == '__main__':
    main()
