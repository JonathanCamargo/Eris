"""Shared command-line connection options for the examples."""
import argparse

from eris.eris import Eris


def parser(description, features=('SINE',)):
    p = argparse.ArgumentParser(description=description)
    p.add_argument('--port', required=True,
                   help="serial port (COM3, /dev/ttyACM0), board address for wifi, or BLE name")
    p.add_argument('--transport', default='serial', choices=['serial', 'wifi', 'ble'])
    p.add_argument('--features', nargs='+', default=list(features))
    p.add_argument('--token', default=None, help='WiFi access token, if the board requires one')
    return p


def connect(args):
    return Eris(args.features, port=args.port, transport=args.transport, token=args.token)
