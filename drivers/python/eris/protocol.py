"""Wire-format helpers shared by the driver, the recorder and the SD reader.

Kept free of any port/transport code so a recording can be decoded with no
board attached.
"""
from construct import (Struct, Padding, Float32l, Int8ub, Int8sb, Int16ul,
                       Int16sl, Int32ul, Int32sl)

# DESC type tag -> construct type. Little-endian throughout: the firmware
# memcpy's the struct natively and every supported MCU is little-endian.
DESC_TYPES = {
    'f32': Float32l,
    'u8':  Int8ub,   'i8':  Int8sb,
    'u16': Int16ul,  'i16': Int16sl,
    'u32': Int32ul,  'i32': Int32sl,
}
TYPE_SIZES = {'f32': 4, 'u8': 1, 'i8': 1, 'u16': 2, 'i16': 2, 'u32': 4, 'i32': 4, 'pad': 1}


def parse_desc_body(feature, body):
    '''Parse "timestamp:f32:t,ax:f32,..." into
    {'fields': [(name, tag, role), ...], 'construct': Struct, 'summary': str,
     'size': bytes per record}.'''
    fields = []
    members = []
    size = 0
    for spec in body.split(','):
        bits = spec.split(':')
        if len(bits) < 2:
            raise RuntimeError('Malformed DESC field %r for %s' % (spec, feature))
        name, tag = bits[0], bits[1]
        role = bits[2] if len(bits) > 2 else ''
        fields.append((name, tag, role))
        if tag == 'pad':
            # Padding carries no value; consume the byte so following
            # offsets stay right. ERIS_PAD is one byte per entry.
            members.append(Padding(1))
            size += 1
            continue
        if tag not in DESC_TYPES:
            raise RuntimeError('DESC reported unknown type %r for %s.%s' % (tag, feature, name))
        members.append(name / DESC_TYPES[tag])
        size += TYPE_SIZES[tag]
    summary = ', '.join('%s:%s' % (n, t) for n, t, _ in fields)
    return {'fields': fields, 'construct': Struct(*members), 'summary': summary, 'size': size}


def value_fields(schema):
    '''Names of the fields that carry values (no padding).'''
    return [n for n, t, _ in schema['fields'] if t != 'pad']


def time_field(schema):
    '''Name of the timestamp field (role t), or None.'''
    for n, _, r in schema['fields']:
        if r == 't':
            return n
    return None


def crc16(data):
    '''CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), as Packet::crc16.'''
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc
