"""Driver behaviour against the mock device (see conftest.py)."""
import json
import os
import struct

import pytest

import webui_mock
from eris.protocol import crc16, parse_desc_body


def stream(e, clock, seconds):
    """Read for `seconds` of simulated time; return all D packets."""
    out = []
    end = clock() + seconds
    while clock() < end:
        out += e.read()['D']
    return out


def test_crc_matches_firmware_algorithm():
    assert crc16(b'123456789') == 0x29B1          # CRC-16/CCITT-FALSE check value
    assert webui_mock.crc16(b'123456789') == 0x29B1


def test_connect_negotiates_protocol_and_crc(connect, device):
    e = connect()
    assert e.version == 2
    assert e.caps['crc'] == '1' and e.caps['fw'].endswith('(mock)')
    assert e._crc is True and device.crc is True
    assert e.schemas['ADC']['summary'].startswith('timestamp:f32')


def test_stream_decodes_with_crc(connect, clock):
    e = connect()
    e.start()
    packets = stream(e, clock, 0.5)
    sine = [s for p in packets for s in p['SINE']]
    adc = [s for p in packets for s in p['ADC']]
    assert 40 <= len(sine) <= 60 and 40 <= len(adc) <= 60    # 100 Hz for 0.5 s
    ts = [s.timestamp for s in sine]
    assert ts == sorted(ts)
    assert e.crc_errors == 0 and e.decode_errors == 0


def test_corrupted_packet_is_dropped_and_counted(connect, port, clock):
    e = connect()
    e.start()
    stream(e, clock, 0.1)
    port.corrupt_next = 3
    stream(e, clock, 0.2)
    assert e.crc_errors == 3


def test_stale_crc_from_previous_session_is_turned_off(connect, device):
    device.crc = True                  # a crashed script left S_CRC ON
    e = connect(crc=False)
    assert device.crc is False and e._crc is False
    assert set(e.schemas) == {'SINE', 'ADC'}


def test_protocol1_firmware_falls_back(connect, device, monkeypatch):
    real = device.command

    def old_firmware(cmd):
        if cmd.split(' ')[0].upper() in ('VER', 'S_CRC', 'PDESC', 'SET', 'GET', 'STATS', 'TSYNC', 'HELP'):
            return device.error('Command error')
        return real(cmd)
    monkeypatch.setattr(device, 'command', old_firmware)
    e = connect()
    assert e.version == 1 and e._crc is False
    with pytest.raises(RuntimeError, match='protocol-2'):
        e.params()


def test_params_set_get(connect, device, clock):
    e = connect(['SINE'])
    p = e.params()
    assert p['sine.freq'] == {'type': 'f32', 'min': 0.01, 'max': 50, 'units': 'Hz', 'value': 1}
    assert p['led']['type'] == 'bool'
    assert e.set('sine.amp', 1.5) == 1.5
    assert e.get('sine.amp') == 1.5
    assert e.set('led', True) == 1
    with pytest.raises(RuntimeError, match='out of range'):
        e.set('sine.freq', 99)
    with pytest.raises(RuntimeError, match='unknown parameter'):
        e.get('nope')
    # The new amplitude shows up in the data.
    e.start()
    vals = [abs(s.value) for p in stream(e, clock, 1.2) for s in p['SINE']]
    assert max(vals) <= 1.5 + 1e-3 and max(vals) > 1.3


def test_requests_do_not_lose_streaming_data(connect, clock):
    e = connect(['SINE'])
    e.start()
    stream(e, clock, 0.05)
    before = clock()
    e.params()                         # data arrives while waiting for PDESC END
    e.stats()
    got = [s for p in e.read()['D'] for s in p['SINE']]
    assert got, 'packets read during the requests were kept for read()'
    assert got[0].timestamp <= (clock() - before) * 1000 + 1e6


def test_stats_and_help(connect):
    e = connect()
    st = e.stats()
    assert st['ADC']['rate'] == 100.0 and st['ADC']['jitter_ms'] == 0.08
    assert st['sys']['heap'] == 201344 and 'up_s' in st['sys']
    h = e.help()
    assert 'TSYNC' in h['commands'] and h['features'] == ['SINE', 'ADC']


def test_clock_sync_offset_and_drift(clock, port, device):
    from eris.eris import Eris
    device.skew = 1 + 80e-6            # board clock runs 80 ppm fast
    device.offset_ms = 5000.0
    e = Eris(['SINE'], port=port, transport='port')
    r = e.sync_clock(clock=clock)
    # host = a + b*board: right now board ~ host*skew... check the mapping
    board_now = device.now_ms()
    assert abs(e.board_to_host(board_now) - clock()) < 0.003
    for _ in range(4):                 # spread samples over simulated minutes
        clock.sleep(30.0)
        r = e.sync_clock(clock=clock)
    assert abs(r['drift_ppm'] - 80) < 5
    board_now = device.now_ms()
    assert abs(e.board_to_host(board_now) - clock()) < 0.002


def test_read_ordered(connect, clock):
    e = connect(['SINE'])
    e.sendCommand('HELLO there')
    e.start()
    stream_types = []
    end = clock() + 0.1
    while clock() < end:
        stream_types += [t for t, _ in e.readOrdered()]
    assert 'T' in stream_types and 'D' in stream_types


def test_recorder_csv(connect, clock, tmp_path):
    from eris.recorder import Recorder
    e = connect()
    d = tmp_path / 'trial'
    with Recorder(e, str(d), meta={'subject': 'S01'}) as rec:
        e.start()
        end = clock() + 0.5
        while clock() < end:
            rec.write(e.read())
    sess = json.loads((d / 'session.json').read_text())
    assert sess['meta'] == {'subject': 'S01'} and sess['crc'] is True
    assert sess['samples']['SINE'] > 40
    assert sess['schemas']['ADC']['fields'][0] == ['timestamp', 'f32', 't']
    rows = (d / 'ADC.csv').read_text().splitlines()
    assert rows[0] == 'timestamp,ch0,ch1,ch2,ch3,host_time'
    host = [float(r.split(',')[-1]) for r in rows[1:]]
    assert host == sorted(host)
    assert abs(host[-1] - clock()) < 0.05       # board time mapped onto the host clock


def test_recorder_h5(connect, clock, tmp_path):
    h5py = pytest.importorskip('h5py')
    from eris.recorder import Recorder
    e = connect(['SINE'])
    with Recorder(e, str(tmp_path / 'trial'), fmt='h5') as rec:
        e.start()
        end = clock() + 0.3
        while clock() < end:
            rec.write(e.read())
    with h5py.File(str(tmp_path / 'trial.h5')) as f:
        assert json.loads(f['SINE'].attrs['columns']) == ['timestamp', 'value', 'host_time']
        assert f['SINE'].shape[0] > 20
        assert json.loads(f.attrs['session'])['features'] == ['SINE']


def test_read_sd_file(tmp_path):
    from eris.recorder import read_sd_file
    body = 'timestamp:f32:t,ch0:f32,flag:u8,_p0:pad:p'
    p = tmp_path / 'ADC.BIN'
    with open(p, 'wb') as fh:
        fh.write(('#ERIS DESC ADC %s\r\n' % body).encode())
        for i in range(3):
            fh.write(struct.pack('<ffBx', i * 10.0, i * 0.5, i) + b'\r\n')
    feature, cols, rows = read_sd_file(str(p))
    assert feature == 'ADC' and cols == ['timestamp', 'ch0', 'flag']
    assert rows == [[0.0, 0.0, 0], [10.0, 0.5, 1], [20.0, 1.0, 2]]
    assert parse_desc_body('ADC', body)['size'] == 10


def test_lsl_bridge(connect, clock, fake_pylsl):
    from eris.lsl import LSLBridge
    e = connect()
    b = LSLBridge(e, srate={'ADC': 100})
    names = {o.info.name: o for o in fake_pylsl.outlets}
    assert set(names) == {'Eris_SINE', 'Eris_ADC'}
    assert names['Eris_ADC'].info.n == 4 and names['Eris_ADC'].info.rate == 100
    e.start()
    end = clock() + 0.3
    while clock() < end:
        b.push(e.read())
    samples = names['Eris_ADC'].samples
    assert len(samples) > 20 and len(samples[0][0]) == 4
    ts = [t for _, t in samples]
    assert ts == sorted(ts) and abs(ts[-1] - clock()) < 0.05


def test_smoke_checks_pass_on_mock(connect, clock):
    import smoke_test
    e = connect()
    lines = []
    r = smoke_test.run_checks(e, ['SINE', 'ADC'], duration=1.0, clock=clock, sleep=clock.sleep,
                              out=lines.append)
    assert r.passed, '\n'.join(lines)
    assert any(l.startswith('health') for l in lines)


def test_smoke_checks_catch_a_slow_feature(connect, clock, device):
    import smoke_test
    e = connect()
    name, _, gen = device.features['ADC']
    device.features['ADC'] = (name, 50, gen)      # board streams 50 Hz, STATS claims 100
    lines = []
    r = smoke_test.run_checks(e, ['SINE', 'ADC'], duration=1.0, clock=clock, sleep=clock.sleep,
                              out=lines.append)
    assert not r.passed
    assert any('ADC' in l and 'FAIL' in l for l in lines)


def test_boot_ascii_in_flight_does_not_break_connect(device, clock, port):
    """The board boots streaming ASCII; text still in flight when S_MODE BIN
    takes effect has no 0x00 and lands in front of the first binary reply."""
    from eris.eris import Eris
    device.streaming = True
    device.binary = False
    for _ in range(5):                 # ASCII already queued before the driver connects
        clock.sleep(0.02)
        device.tick()

    real = device.command

    def late_switch(cmd):              # one more ASCII line slips out after S_MODE BIN
        real(cmd)
        if cmd.startswith('S_MODE'):
            device.emit(b'SINE.value:1.000,ADC.ch0:2.000\r\n')
    device.command = late_switch
    e = Eris(['SINE', 'ADC'], port=port, transport='port')
    assert e.version == 2 and e._crc is True
    assert e.decode_errors == 0
