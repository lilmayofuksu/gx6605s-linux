"""TKGS (Türksat Kanal Güncelleme Sistemi) table decoder.
py -3.10 tkgs.py <capture.ts | blob.bin>   -> stdout list + tkgs_channels.csv

Format reverse-engineered from the Türksat 42E broadcast (Dec 2026); no spec used.
Transport: PID 0x1FF5 (PMT stream_type 0x05, descriptor 0x98 "TKGS" 0x80), private
long sections table_id 0xA7, ext 0x0000, CRC-32/MPEG, 4093-byte sections; the
payloads of sections 0..last concatenate into one blob. The inserter resets the
TS continuity counter at every carousel cycle (~3.6 s), so CC checkers flag it.

Blob (strings ISO 8859-9, numbers big-endian):
  u16 len, descriptors      0x90 = lang[3] + len + list name ("09.12.2026 Güncel Listesi")
                            0x91 = 1 byte (17 in the Dec 2026 list; list version?)
  u24 len, satellite loop:
    u8 len, descriptors     0xA0 = 00 00 00, len + name ("Turksat 42E"), orbital BCD u16, 0x80 = east
    u24 len, transponder loop:
      u8 len, descriptors   0x43 = DVB satellite_delivery_system_descriptor
      1..n records type 0x42 (service list, split into parts when long):
          [ts_index u16][01][part][last_part][00 00 00] then per service:
          [sid u16][00][0x8 | desc_len u12][descriptors]
              0x48 = DVB service_descriptor
              0x95 = (service_index << 4) u24, lang[3], [category id u16]
      u16 len, then per service: [channel number u16][record type 0x02 = PMT copy:
          sid u16, 01 00 00, PCR PID u16, prog_info_len u16 + descs,
          streams (stream_type, PID u16, es_info_len u16 + descs)]
  u24 len, lists: per list [0x0 | len u12][0x93 lang[3] + len + name ("HD"/"SD")]
                  [0x94 (position u16, channel number u16)]...
  u16 len, categories: 0x92 = id u16, lang[3], len + name
  u16 0 (empty trailing loop)
Record = [type u8][0x8 | len u12][payload][CRC-32/MPEG over type..payload]; for
0x42 the CRC is computed with last_part = 0 (generator quirk).
"""
import sys

T = []
for i in range(256):
    c = i << 24
    for _ in range(8):
        c = ((c << 1) ^ 0x04c11db7) & 0xffffffff if c & 0x80000000 else (c << 1) & 0xffffffff
    T.append(c)

def crc(x):
    c = 0xffffffff
    for v in x:
        c = ((c << 8) & 0xffffffff) ^ T[(c >> 24) ^ v]
    return c

def load(path):
    d = open(path, 'rb').read()
    if path.endswith('.bin'):
        return d
    buf = None; secs = {}
    for i in range(len(d) // 188):
        p = d[i * 188:i * 188 + 188]
        if ((p[1] & 0x1f) << 8 | p[2]) != 0x1ff5:
            continue
        pl = p[4:]
        if p[1] & 0x40:
            if buf is not None:
                buf += pl[1:1 + pl[0]]
                L = ((buf[1] & 0xf) << 8) | buf[2]; s = bytes(buf[:3 + L])
                if s[0] == 0xa7 and crc(s) == 0:
                    secs.setdefault((s[5] >> 1) & 31, {})[s[6]] = s
            buf = bytearray(pl[1 + pl[0]:])
        elif buf is not None:
            buf += pl
    for ver, ss in secs.items():
        last = next(iter(ss.values()))[7]
        if len(ss) == last + 1:
            print(f"# table 0xA7 version {ver}, {last + 1} sections, all CRCs OK")
            return b''.join(ss[k][8:-4] for k in range(last + 1))
    sys.exit("no complete TKGS table in capture")

def dvbstr(b):
    if b and b[0] < 0x20:
        b = b[1:]
    return b.decode('iso8859-9', 'replace')

def descs(b):
    out = []; i = 0
    while i + 2 <= len(b):
        out.append((b[i], b[i + 2:i + 2 + b[i + 1]])); i += 2 + b[i + 1]
    return out

FEC = {0: '?', 1: '1/2', 2: '2/3', 3: '3/4', 4: '5/6', 5: '7/8', 6: '8/9', 7: '3/5', 8: '4/5', 9: '9/10', 15: '-'}
def satdel(b):
    f = b[0:4].hex(); sr = b[7:11].hex()
    pol = 'HVLR'[(b[6] >> 5) & 3]; s2 = (b[6] >> 2) & 1
    mod = ['auto', 'QPSK', '8PSK', '16QAM'][b[6] & 3]
    mhz = int(f[:3]) * 1000 + int(f[3:8]) / 100          # BCD GHz: 3 + 5 digits
    ms = int(sr[:3]) + int(sr[3:7]) / 10000              # BCD Msps: 3 + 4 digits
    return (f"{mhz:g} {pol} {ms:g} {FEC[b[10] & 15]} {'S2' if s2 else 'S'}" + (f" {mod}" if mod != 'auto' else ''))

STYPE = {1: 'TV', 2: 'radio', 0x0c: 'data', 0x16: 'TV(AVC SD)', 0x19: 'TV(AVC HD)', 0x1f: 'TV(HEVC)', 0x0a: 'radio(AAC)'}
SCODE = {0x01: 'mpg1v', 0x02: 'mpg2v', 0x03: 'mp1a', 0x04: 'mp2a', 0x05: 'sect', 0x06: 'pes', 0x0f: 'aac',
         0x11: 'latm', 0x1b: 'h264', 0x24: 'hevc', 0x81: 'ac3', 0x87: 'eac3', 0x86: 'scte35'}

def record(b, i, want):
    t = b[i]; L = ((b[i + 1] & 0xf) << 8) | b[i + 2]
    r = bytearray(b[i:i + 3 + L])
    if t == 0x42:
        r[7] = 0        # generator quirk: CRC computed before last_part was filled in
    assert t == want and crc(r) == 0, f"bad record at {i:#x}: type {t:#x}"
    return bytes(b[i + 3:i + 3 + L - 4]), i + 3 + L


def parse(b):
    """Return dict with header, satellites, transponders, services, lists, categories."""
    out = {'hdr': [], 'sats': [], 'ts': [], 'svc': {}, 'lists': [], 'cats': {}, 'unk': []}
    i = 0
    L = (b[i] << 8) | b[i + 1]; out['hdr'] = descs(b[i + 2:i + 2 + L]); i += 2 + L
    satlen = int.from_bytes(b[i:i + 3], 'big'); i += 3; satend = i + satlen
    while i < satend:
        dl = b[i]; sd = descs(b[i + 1:i + 1 + dl]); i += 1 + dl
        tslen = int.from_bytes(b[i:i + 3], 'big'); i += 3; tsend = i + tslen
        out['sats'].append(sd)
        while i < tsend:
            dl = b[i]; dd = descs(b[i + 1:i + 1 + dl]); i += 1 + dl
            ts = {'deliv': dd, 'svcs': [], 'idx': None}
            while b[i] == 0x42:
                body, i = record(b, i, 0x42)
                ts['idx'] = (body[0] << 8) | body[1]; ts['hdr'] = body[2:8]
                k = 8
                while k < len(body):
                    sid = (body[k] << 8) | body[k + 1]; x = body[k + 2]
                    fl = body[k + 3] >> 4; dl2 = ((body[k + 3] & 0xf) << 8) | body[k + 4]
                    s = {'sid': sid, 'x': x, 'fl': fl, 'd': descs(body[k + 5:k + 5 + dl2]), 'ts': len(out['ts'])}
                    for t, v in s['d']:
                        if t == 0x48:
                            s['type'] = v[0]; pl = v[1]; s['prov'] = dvbstr(v[2:2 + pl])
                            s['name'] = dvbstr(v[3 + pl:3 + pl + v[2 + pl]])
                        elif t == 0x95:
                            h = int.from_bytes(v[0:3], 'big'); s['handle'] = h >> 4; s['hflags'] = h & 15
                            s['lang'] = v[3:6].decode('latin-1'); s['cat'] = int.from_bytes(v[6:8], 'big') if len(v) >= 8 else None
                    ts['svcs'].append(sid); out['svc'][(len(out['ts']), sid)] = s
                    k += 5 + dl2
            pl_ = (b[i] << 8) | b[i + 1]; pend = i + 2 + pl_; i += 2
            ts['pmts'] = []
            while i < pend:
                ch = (b[i] << 8) | b[i + 1]
                pb, i = record(b, i + 2, 0x02)
                sid = (pb[0] << 8) | pb[1]
                pcr = ((pb[5] & 0x1f) << 8) | pb[6]; pil = ((pb[7] & 0xf) << 8) | pb[8]
                k = 9 + pil; es = []
                while k < len(pb):
                    st = pb[k]; epid = ((pb[k + 1] & 0x1f) << 8) | pb[k + 2]; el = ((pb[k + 3] & 0xf) << 8) | pb[k + 4]
                    es.append((st, epid, descs(pb[k + 5:k + 5 + el]))); k += 5 + el
                key = (len(out['ts']), sid)
                out['svc'].setdefault(key, {'sid': sid, 'ts': len(out['ts'])})
                out['svc'][key].update(ch=ch, pcr=pcr, es=es, pre=pb[2:5])
                ts['pmts'].append(sid)
            out['ts'].append(ts)
    # lists block
    llen = int.from_bytes(b[i:i + 3], 'big'); i += 3; lend = i + llen
    while i < lend:
        fl = b[i] >> 4; L = ((b[i] & 0xf) << 8) | b[i + 1]; d = descs(b[i + 2:i + 2 + L]); i += 2 + L
        name = None; ent = []
        for t, v in d:
            if t == 0x93:
                name = dvbstr(v[4:4 + v[3]]); lang = v[:3].decode('latin-1')
            elif t == 0x94:
                ent.append(((v[0] << 8) | v[1], (v[2] << 8) | v[3]))
            else:
                out['unk'].append(('list', t, v.hex()))
        out['lists'].append((name, fl, ent))
    # categories
    L = (b[i] << 8) | b[i + 1]
    for t, v in descs(b[i + 2:i + 2 + L]):
        if t == 0x92:
            out['cats'][(v[0] << 8) | v[1]] = dvbstr(v[6:6 + v[5]])
    i += 2 + L
    out['rest'] = b[i:]
    return out


def main():
    b = load(sys.argv[1])
    o = parse(b)
    name = next((dvbstr(v[4:4 + v[3]]) for t, v in o['hdr'] if t == 0x90), '?')
    ver = next((v[0] for t, v in o['hdr'] if t == 0x91), None)
    sat = o['sats'][0][0][1]
    print(f"# list {name!r} (0x91 = {ver}), satellite {dvbstr(sat[4:4 + sat[3]])}, "
          f"{len(o['ts'])} transponders, {len(o['svc'])} services, lists {[n for n, _, _ in o['lists']]}")
    sdmap = {}
    for n, _, ent in o['lists']:
        if n == 'SD':
            sdmap = {ch: pos for pos, ch in ent}
    tsdesc = [satdel(next(v for t, v in ts['deliv'] if t == 0x43)) for ts in o['ts']]
    rows = []
    for s in o['svc'].values():
        es = s.get('es', [])
        v = next(((SCODE.get(st, hex(st)), p) for st, p, _ in es if st in (1, 2, 0x1b, 0x24)), None)
        a = [f"{SCODE.get(st, hex(st))}:{p:#x}" for st, p, _ in es if st in (3, 4, 0x0f, 0x11, 0x81, 0x87)]
        o_ = [f"{SCODE.get(st, hex(st))}:{p:#x}" for st, p, _ in es if st not in (1, 2, 0x1b, 0x24, 3, 4, 0x0f, 0x11, 0x81, 0x87)]
        rows.append((s['ch'], s['name'], STYPE.get(s['type'], hex(s['type'])), o['cats'].get(s['cat'], '') if s['cat'] is not None else '',
                     tsdesc[s['ts']], s['sid'], f"{v[0]}:{v[1]:#x}" if v else '', ' '.join(a), ' '.join(o_),
                     sdmap.get(s['ch'], '') if sdmap.get(s['ch']) != s['ch'] else '='))
    rows.sort()
    with open('tkgs_channels.csv', 'w', encoding='utf-8') as f:
        f.write('ch,name,type,category,transponder,sid,video,audio,other,sd_list_pos\n')
        for r in rows:
            f.write(','.join(f'"{x}"' if isinstance(x, str) and ',' in x else str(x) for x in r) + '\n')
    for r in rows:
        print(f"{r[0]:5d}  {r[1]:28.28s} {r[2]:11s} {r[3]:13s} {r[4]:22s} sid {r[5]:#06x}  {r[6]:12s} {r[7]:24.24s} {r[8]} {'' if r[9] == '=' else 'SD-list pos ' + str(r[9])}")
    return o, rows


if __name__ == '__main__':
    o, rows = main()
