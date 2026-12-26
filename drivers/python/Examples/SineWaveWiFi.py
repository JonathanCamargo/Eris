"""Read samples streamed from an Eris ESP32 board over WiFi.

The WiFi twin of SineWave.py / SineWaveBLE.py. The board runs a flavor that
calls SerialCom::useWiFi(...) or useWiFiAP(...) (e.g. ErisESP32Web) and prints
its address on USB Serial at boot. Only the transport changes; the packet
protocol is identical, and the record layout comes from the firmware (DESC).

Usage:
    python SineWaveWiFi.py --host 192.168.1.50 [--features SINE ADC] [--duration 10]
    python SineWaveWiFi.py --host eris.local
    python SineWaveWiFi.py --host 192.168.4.1          # board in access-point mode
    python SineWaveWiFi.py --host localhost            # tools/webui_mock.py
"""
import argparse
from time import sleep

from eris.eris import Eris


def main():
    parser = argparse.ArgumentParser(description="Stream Eris features over WiFi.")
    parser.add_argument("--host", required=True,
                        help="board address, host:port also accepted (default port 5000)")
    parser.add_argument("--features", nargs="+", default=["SINE"],
                        help="S_F feature names (default: SINE)")
    parser.add_argument("--duration", type=float, default=10.0,
                        help="Total run time in seconds (default: 10)")
    parser.add_argument("--rate", type=float, default=10.0,
                        help="Read polling rate in Hz (default: 10)")
    args = parser.parse_args()

    # No format=: the driver asks the firmware to DESCribe its own records.
    e = Eris(args.features, port=args.host, transport="wifi")
    e.start()
    counts = {f: 0 for f in args.features}
    for _ in range(int(args.duration * args.rate)):
        out = e.read()
        for packet in out["D"]:
            for f in args.features:
                samples = packet[f]
                counts[f] += len(samples)
                if samples:
                    print(f, {k: v for k, v in samples[-1].items() if not k.startswith("_")})
        for text in out["T"]:
            print("T:", text)
        for err in out["E"]:
            print("E:", err)
        sleep(1.0 / args.rate)
    e.stop()
    for f, n in counts.items():
        print("%s: %d samples in %.0f s (%.0f/s)" % (f, n, args.duration, n / args.duration))


if __name__ == "__main__":
    main()
