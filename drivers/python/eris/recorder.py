"""Record an Eris session to files that explain themselves.

    from eris.eris import Eris
    from eris.recorder import Recorder

    e = Eris(['SINE', 'ADC'], port='COM3')
    with Recorder(e, 'trial01') as rec:          # CSV + session.json in ./trial01/
        e.start()
        t_end = time.time() + 10
        while time.time() < t_end:
            rec.write(e.read())                  # D packets go to disk, T/E to the log
    e.stop()

Output, format='csv' (default, no extra dependencies):

    trial01/session.json   firmware (INFO, VER), DESC schema per feature, start
                           time, clock-sync fit, host, driver settings
    trial01/SINE.csv       one row per sample: the feature's fields in DESC order,
    trial01/ADC.csv        plus host_time (seconds on the host clock: from the
                           clock-sync fit when sync=True, else arrival time)
    trial01/log.txt        every TEXT / ERROR packet, timestamped

format='h5' writes one trial01.h5 instead (needs h5py): a dataset per feature
(float64, columns in attrs['columns']) and the session JSON in attrs['session'].

read_sd_file() decodes a file written by the firmware's RecordSamples() (SD
card): its first line is the same DESC schema, so no struct definition is
needed on the host.
"""
import csv
import datetime
import json
import os
import platform
import struct
import time

from .protocol import parse_desc_body, value_fields, time_field


class Recorder:
    def __init__(self, eris, path, fmt='csv', sync=True, resync_s=10.0, meta=None):
        '''eris: a connected Eris. path: directory (csv) or file stem (h5).
        sync: estimate the board clock (TSYNC) at start and every resync_s
        seconds, so host_time follows the board's sample clock instead of USB
        or WiFi arrival jitter. meta: extra dict saved into session.json.'''
        if fmt not in ('csv', 'h5'):
            raise ValueError("fmt must be 'csv' or 'h5'")
        self.e = eris
        self.fmt = fmt
        self.path = path
        self.sync = sync and eris.version >= 2
        self.resync_s = resync_s
        self._lastSync = 0.0
        self.counts = {f: 0 for f in eris.features}
        self._columns = {}
        for f in eris.features:
            if eris.schemas and f in eris.schemas:
                self._columns[f] = value_fields(eris.schemas[f])
            else:
                self._columns[f] = None      # explicit format=: learn keys from the first sample
        if self.sync:
            self._resync()
        self.session = {
            'started': datetime.datetime.now().astimezone().isoformat(),
            'host': platform.node(),
            'firmware': eris.firmware,
            'version': eris.caps,
            'features': eris.features,
            'schemas': {f: {'fields': s['fields'], 'summary': s['summary']}
                        for f, s in (eris.schemas or {}).items()},
            'crc': eris._crc is True,
            'host_time': 'board clock mapped through TSYNC fit' if self.sync else 'arrival time',
            'meta': meta or {},
        }
        if fmt == 'csv':
            os.makedirs(path, exist_ok=True)
            self._files = {}
            self._writers = {}
            self._log = open(os.path.join(path, 'log.txt'), 'w', encoding='utf-8')
        else:
            import h5py   # optional dependency: pip install h5py
            self._h5 = h5py.File(path if path.endswith('.h5') else path + '.h5', 'w')
            self._ds = {}
            self._logLines = []

    # ------------------------------------------------------------------
    def _resync(self):
        try:
            self.clock = self.e.sync_clock()
        except RuntimeError:
            self.sync = False
        self._lastSync = time.monotonic()

    def _hostTime(self, sample, tfield, arrival):
        if self.sync and tfield is not None:
            return self.e.board_to_host(float(sample[tfield]))
        return arrival

    def _row(self, f, sample):
        cols = self._columns[f]
        if cols is None:
            cols = self._columns[f] = [k for k in sample.keys() if not k.startswith('_')]
        return cols, [sample[c] for c in cols]

    def write(self, out):
        '''Write the result of Eris.read(): {'D': [...], 'T': [...], 'E': [...]}.'''
        arrival = time.monotonic()
        if self.sync and arrival - self._lastSync > self.resync_s:
            self._resync()
        for packet in out.get('D', []):
            for f, samples in packet.items():
                if f not in self.counts or not samples:
                    continue
                tfield = time_field(self.e.schemas[f]) if self.e.schemas and f in self.e.schemas else (
                    'timestamp' if 'timestamp' in samples[0] else None)
                rows = []
                for s in samples:
                    cols, vals = self._row(f, s)
                    rows.append(vals + [self._hostTime(s, tfield, arrival)])
                self._emit(f, cols + ['host_time'], rows)
                self.counts[f] += len(rows)
        for kind in ('T', 'E'):
            for text in out.get(kind, []):
                line = '%.6f %s %s' % (arrival, kind, text)
                if self.fmt == 'csv':
                    self._log.write(line + '\n')
                else:
                    self._logLines.append(line)

    def _emit(self, f, header, rows):
        if self.fmt == 'csv':
            if f not in self._writers:
                fh = open(os.path.join(self.path, f + '.csv'), 'w', newline='', encoding='utf-8')
                self._files[f] = fh
                self._writers[f] = csv.writer(fh)
                self._writers[f].writerow(header)
            self._writers[f].writerows(rows)
        else:
            import numpy as np
            arr = np.asarray(rows, dtype='float64')
            if f not in self._ds:
                ds = self._h5.create_dataset(f, shape=(0, arr.shape[1]), maxshape=(None, arr.shape[1]),
                                             dtype='float64', chunks=(1024, arr.shape[1]))
                ds.attrs['columns'] = json.dumps(header)
                self._ds[f] = ds
            ds = self._ds[f]
            n = ds.shape[0]
            ds.resize(n + arr.shape[0], axis=0)
            ds[n:] = arr

    def close(self):
        self.session['stopped'] = datetime.datetime.now().astimezone().isoformat()
        self.session['samples'] = self.counts
        self.session['crc_errors'] = self.e.crc_errors
        self.session['decode_errors'] = self.e.decode_errors
        if self.sync and getattr(self.e, '_syncfit', None):
            a, b = self.e._syncfit
            self.session['clock_fit'] = {'host_s = a + b * board_s': {'a': a, 'b': b}}
        if self.fmt == 'csv':
            for fh in self._files.values():
                fh.close()
            self._log.close()
            with open(os.path.join(self.path, 'session.json'), 'w', encoding='utf-8') as fh:
                json.dump(self.session, fh, indent=2, default=str)
        else:
            self._h5.attrs['session'] = json.dumps(self.session, default=str)
            self._h5.attrs['log'] = '\n'.join(self._logLines)
            self._h5.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


def read_sd_file(path):
    '''Decode a file written by the firmware's RecordSamples() (eris_sd.h).

    Returns (feature, columns, rows): rows is a list of lists in DESC field
    order (padding dropped). Raises ValueError for a file without the
    "#ERIS DESC" header (recorded by older firmware: decode it with a
    hand-written struct instead).'''
    with open(path, 'rb') as fh:
        data = fh.read()
    nl = data.find(b'\n')
    if not data.startswith(b'#ERIS DESC ') or nl < 0:
        raise ValueError('%s has no "#ERIS DESC" header (older firmware?)' % path)
    header = data[:nl].decode('ascii').strip()
    _, _, feature, body = header.split(' ', 3)
    schema = parse_desc_body(feature, body)
    cols = value_fields(schema)
    stride = schema['size'] + 2          # every record is followed by "\r\n"
    rows = []
    pos = nl + 1
    while pos + schema['size'] <= len(data):
        rec = schema['construct'].parse(data[pos:pos + schema['size']])
        rows.append([rec[c] for c in cols])
        pos += stride
    return feature, cols, rows
