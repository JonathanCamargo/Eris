"""Publish Eris features as Lab Streaming Layer streams (eris.lsl).

    pip install pylsl
    python StreamToLSL.py --port COM3 --features SINE ADC
    python StreamToLSL.py --port 192.168.1.50 --transport wifi --features ADC --srate 100

Then open LabRecorder (or any LSL client): streams appear as Eris_<FEATURE>,
timestamped on the LSL clock from the board's own sample clock. Ctrl+C stops.
"""
from _connect import parser, connect
from eris.lsl import LSLBridge


def main():
    p = parser(__doc__.split('\n')[0])
    p.add_argument('--srate', type=float, default=0, help='nominal rate for every feature (0 = irregular)')
    p.add_argument('--duration', type=float, default=None, help='seconds (default: until Ctrl+C)')
    a = p.parse_args()
    e = connect(a)
    bridge = LSLBridge(e, srate=a.srate)
    e.start()
    print('streaming to LSL: ' + ', '.join('Eris_' + f for f in a.features) + ' (Ctrl+C to stop)')
    print('pushed', bridge.run(duration=a.duration))
    e.stop()


if __name__ == '__main__':
    main()
