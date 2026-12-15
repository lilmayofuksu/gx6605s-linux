"""Build an M3U of the free-to-air TV and radio services on Türksat 42E,
served by minisatip on the GX6605S box (HTTP SAT>IP-style URLs).

For each transponder the box can lock (blind-scan results), read PAT + SDT,
then the PMTs, through minisatip itself; keep TV/radio services without a CA
descriptor; name, number and group them from the TKGS list where the
service id matches, else from the SDT. Each entry asks for PAT, PMT, PCR and
every video/audio/subtitle/teletext PID, so VLC sees all tracks.

  py -3.10 m3u42e.py [--host 127.0.0.1:18080] [--out 42E-FTA.m3u8]
                     [--only 11225V,12188V] [--json tables.json]
"""
import argparse
import csv
import http.client
import json
import re
import socket
import sys
import time
import zlib  # noqa: F401  (crc32 below is MPEG-2, not zlib's)

import os

HERE = os.path.dirname(os.path.abspath(__file__))
# TKGS channel list (tkgs.py output) and the box's blind-scan result (gxfe scan)
TKGS_CSV = os.path.join(HERE, 'data', 'tkgs_channels.csv')
BLINDSCAN = os.path.join(HERE, 'data', 'blindscan-42E-2026-12-15.txt')


def crc32_mpeg(b):
    c = 0xFFFFFFFF
    for x in b:
        c ^= x << 24
        for _ in range(8):
            c = ((c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if c & 0x80000000 else (c << 1) & 0xFFFFFFFF
    return c


class Sections:
    """PSI section assembly per PID from 188-byte TS packets."""

    def __init__(self):
        self.buf = {}
        self.out = []  # (pid, section bytes)

    def packet(self, p):
        if p[0] != 0x47:
            return
        pid = ((p[1] & 0x1F) << 8) | p[2]
        pusi = p[1] & 0x40
        afc = (p[3] >> 4) & 3
        if not afc & 1:
            return
        i = 4
        if afc & 2:
            i += 1 + p[4]
        if i >= 188:
            return
        data = p[i:]
        if pusi:
            ptr = data[0]
            if pid in self.buf:
                self._feed(pid, self.buf[pid] + data[1:1 + ptr])
            self.buf[pid] = b''
            self._feed(pid, data[1 + ptr:], start=True)
        elif pid in self.buf:
            self._feed(pid, self.buf[pid] + data)

    def _feed(self, pid, b, start=False):
        while b and b[0] != 0xFF:
            if len(b) < 3:
                break  # header continues in the next packet
            ln = 3 + (((b[1] & 0x0F) << 8) | b[2])
            if len(b) < ln:
                break
            sec = b[:ln]
            if crc32_mpeg(sec) == 0:
                self.out.append((pid, sec))
            b = b[ln:]
        self.buf[pid] = b if b and b[0] != 0xFF else b''


def dvb_text(b):
    if not b:
        return ''
    if b[0] >= 0x20:
        enc, b = 'iso8859-9', b  # Türksat leaves names in the default table; Turkish letters as 8859-9
    elif b[0] == 0x10 and len(b) >= 3:
        enc, b = 'iso8859-%d' % b[2], b[3:]
    elif 0x01 <= b[0] <= 0x0B:
        enc, b = 'iso8859-%d' % (b[0] + 4), b[1:]
    elif b[0] == 0x11:
        enc, b = 'utf-16-be', b[1:]
    elif b[0] == 0x15:
        enc, b = 'utf-8', b[1:]
    else:
        enc, b = 'latin1', b[1:]
    b = bytes(x for x in b if x not in (0x86, 0x87)) if enc != 'utf-16-be' else b
    try:
        s = b.decode(enc, 'replace')
    except LookupError:
        s = b.decode('latin1', 'replace')
    return s.replace('\x8a', ' ').strip()


def parse_pat(sec):
    progs = {}
    for i in range(8, len(sec) - 4, 4):
        num = (sec[i] << 8) | sec[i + 1]
        pid = ((sec[i + 2] & 0x1F) << 8) | sec[i + 3]
        if num:
            progs[num] = pid
    return (sec[3] << 8) | sec[4], progs


def parse_sdt(sec):
    services = {}
    i = 11
    while i < len(sec) - 4:
        sid = (sec[i] << 8) | sec[i + 1]
        free_ca = (sec[i + 3] >> 4) & 1
        dl = ((sec[i + 3] & 0x0F) << 8) | sec[i + 4]
        j, end = i + 5, i + 5 + dl
        s = {'free_ca': free_ca}
        while j < end:
            tag, ln = sec[j], sec[j + 1]
            d = sec[j + 2:j + 2 + ln]
            if tag == 0x48 and len(d) >= 3:
                s['type'] = d[0]
                pl = d[1]
                s['provider'] = dvb_text(d[2:2 + pl])
                nl = d[2 + pl]
                s['name'] = dvb_text(d[3 + pl:3 + pl + nl])
            j += 2 + ln
        services[sid] = s
        i = end
    return services


AUDIO_TYPES = {0x03, 0x04, 0x0F, 0x11, 0x81, 0x87}
VIDEO_TYPES = {0x01, 0x02, 0x10, 0x1B, 0x24, 0x42, 0xD1, 0xEA}


def parse_pmt(sec):
    prog = (sec[3] << 8) | sec[4]
    pcr = ((sec[8] & 0x1F) << 8) | sec[9]
    pil = ((sec[10] & 0x0F) << 8) | sec[11]
    descs = sec[12:12 + pil]
    ca = any(descs[k] == 0x09 for k in iter_desc(descs))
    i = 12 + pil
    es = []
    while i + 5 <= len(sec) - 4:
        st = sec[i]
        pid = ((sec[i + 1] & 0x1F) << 8) | sec[i + 2]
        el = ((sec[i + 3] & 0x0F) << 8) | sec[i + 4]
        d = sec[i + 5:i + 5 + el]
        tags = [d[k] for k in iter_desc(d)]
        if 0x09 in tags:
            ca = True
        if st in VIDEO_TYPES:
            kind = 'video'
        elif st in AUDIO_TYPES or (st == 0x06 and ({0x6A, 0x7A, 0x7C} & set(tags))):
            kind = 'audio'
        elif st == 0x06 and ({0x56, 0x59} & set(tags)):
            kind = 'text'
        else:
            kind = 'other'
        es.append({'type': st, 'pid': pid, 'kind': kind})
        i += 5 + el
    return prog, {'pcr': pcr, 'ca': ca, 'es': es}


def iter_desc(d):
    k = 0
    while k + 2 <= len(d):
        yield k
        k += 2 + d[k + 1]


def fetch(host, query, until, timeout):
    """Stream minisatip's HTTP TS for this query until until(sections) or timeout."""
    h, p = host.split(':')
    # long socket timeout: minisatip sends nothing until the tuner locks,
    # which takes ~3 s on low-symbol-rate DVB-S (11522 V 1.8 MS/s); a
    # timed-out read leaves http.client's response unusable
    conn = http.client.HTTPConnection(h, int(p), timeout=timeout + 2)
    conn.request('GET', '/?' + query)
    r = conn.getresponse()
    if r.status != 200:
        conn.close()
        raise RuntimeError('HTTP %d for %s' % (r.status, query))
    secs = Sections()
    t0 = time.time()
    pend = b''
    try:
        while time.time() - t0 < timeout:
            try:
                chunk = r.read1(65536) if hasattr(r, 'read1') else r.read(4096)
            except socket.timeout:
                continue
            if not chunk:
                break
            pend += chunk
            n = len(pend) // 188 * 188
            for k in range(0, n, 188):
                secs.packet(pend[k:k + 188])
            pend = pend[n:]
            if until(secs.out):
                break
    finally:
        conn.close()
    return secs.out, time.time() - t0


def transponders():
    """Locked transponders from the blind scan, snapped to TKGS nominal freqs."""
    tkgs = {}
    for r in csv.DictReader(open(TKGS_CSV, encoding='utf-8')):
        f, pol, sr = r['transponder'].split()[:3]
        tkgs[(int(f), pol)] = float(sr)
    tps, pol = [], None
    for ln in open(BLINDSCAN, encoding='utf-8', errors='replace'):
        m = re.match(r'#### (low|high) ([VH])', ln)
        if m:
            pol = m.group(2)
            continue
        m = re.search(r'locked: (DVB-S2?) ([\d.]+) MHz (\d+) kS/s (\S+) (\S+)', ln)
        if not m:
            continue
        f = float(m.group(2))
        near = [k for k in tkgs if k[1] == pol and abs(k[0] - f) <= 2]
        fn = near[0][0] if near else round(f)
        tps.append({'freq': fn, 'pol': pol, 'sr': int(m.group(3)),
                    'msys': 'dvbs2' if m.group(1) == 'DVB-S2' else 'dvbs',
                    'mod': m.group(4), 'fec': m.group(5), 'tkgs': bool(near)})
    seen, out = set(), []
    for t in tps:
        k = (t['freq'], t['pol'])
        if k not in seen:
            seen.add(k)
            out.append(t)
    # 12458 H is at the lock threshold and missed the blind scan's 1.5 s check
    if (12458, 'H') not in seen:
        out.append({'freq': 12458, 'pol': 'H', 'sr': 27500, 'msys': 'dvbs2',
                    'mod': '8PSK', 'fec': '2/3', 'tkgs': True})
    return sorted(out, key=lambda t: (t['freq'], t['pol']))


def tp_query(t, pids):
    return 'msys=%s&freq=%d&pol=%s&sr=%d&pids=%s' % (
        t['msys'], t['freq'], t['pol'].lower(), t['sr'], ','.join(str(p) for p in pids))


def scan_tp(host, t):
    # phase 1: PAT + SDT actual (all sections)
    def pat_sdt_done(out):
        pat = any(p == 0 and s[0] == 0x00 for p, s in out)
        sdt = {}
        for p, s in out:
            if p == 0x11 and s[0] == 0x42:
                sdt[s[6]] = s[7]
        return pat and sdt and len(sdt) == list(sdt.values())[0] + 1
    out, dt1 = fetch(host, tp_query(t, [0, 17]), pat_sdt_done, 10)
    tsid, progs = None, {}
    sdt = {}
    for p, s in out:
        if p == 0 and s[0] == 0x00:
            tsid, progs = parse_pat(s)
        elif p == 0x11 and s[0] == 0x42:
            sdt.update(parse_sdt(s))
    if not progs:
        return {'error': 'no PAT (%.1f s)' % dt1}
    # phase 2: all PMTs
    want = {pid for pid in progs.values()}

    def pmts_done(o):
        got = {(s[3] << 8) | s[4] for p, s in o if s[0] == 0x02}
        return set(progs) <= got
    out2, dt2 = fetch(host, tp_query(t, sorted(want)), pmts_done, 5)
    pmts = {}
    for p, s in out2:
        if s[0] == 0x02:
            prog, info = parse_pmt(s)
            info['pmt_pid'] = p
            pmts[prog] = info
    return {'tsid': tsid, 'progs': progs, 'sdt': sdt, 'pmts': pmts,
            'secs': round(dt1 + dt2, 1)}


TV_TYPES = {0x01, 0x11, 0x16, 0x19, 0x1F, 0x20}
RADIO_TYPES = {0x02, 0x0A}


def classify(tb, sid):
    """'tv', 'radio', 'ca' or None for one program of a transponder's tables."""
    s = tb['sdt'].get(str(sid), {})
    pm = tb['pmts'].get(str(sid))
    if pm is None:
        return None
    st = s.get('type')
    kinds = {e['kind'] for e in pm['es']}
    radio = st in RADIO_TYPES or ('video' not in kinds and 'audio' in kinds)
    if not (st in TV_TYPES or radio or (st is None and kinds & {'video', 'audio'})):
        return None
    if pm['ca'] or s.get('free_ca'):
        return 'ca'
    return 'radio' if radio else 'tv'


def count_services(tb):
    c = [classify(tb, int(sid)) for sid in tb['progs']]
    return sum(x in ('tv', 'radio') for x in c), c.count('ca')


# per-service extra VLC options, keyed (freq, pol, sid)
OVERRIDES = {
    # TRT 4K: the broadcast E-AC-3 5.1 track is mis-mixed (left surround +9 dB,
    # clipping); the AAC stereo track is clean
    (11767, 'V', 16300): ['audio-track-id=5055'],
}
# SDT + EIT + TDT: VLC's own now/next and programme guide for the mux. VLC's
# TS demux ("standard Auto") only attaches its EIT decoder after it has seen
# an SDT on PID 17, so the SDT must be in the stream too.
EPG_PIDS = [17, 18, 20]


def chan_id(freq, pol, sid):
    """tvg-id / XMLTV channel id, stable across renames: <freq><pol>.<sid>"""
    return '%d%s.%d' % (freq, pol, sid)


def services(tb, tkgs, host, base):
    t = tb['tp']
    key = '%d %s' % (t['freq'], t['pol'])
    out = []
    for sid_s, pmt_pid in sorted(tb['progs'].items(), key=lambda kv: int(kv[0])):
        sid = int(sid_s)
        kind = classify(tb, sid)
        if kind not in ('tv', 'radio'):
            continue
        s = tb['sdt'].get(sid_s, {})
        pm = tb['pmts'][sid_s]
        tk = tkgs.get((t['freq'], t['pol'], sid))
        pids = [0, pmt_pid]
        if pm['pcr'] != 0x1FFF:
            pids.append(pm['pcr'])
        pids += [e['pid'] for e in pm['es'] if e['kind'] in ('video', 'audio', 'text')]
        pids = list(dict.fromkeys(pids + EPG_PIDS))
        name = (tk['name'] if tk else '') or s.get('name') or 'sid %d' % sid
        group = 'Radio' if kind == 'radio' else (
            tk['category'] if tk and tk['category'] else 'Other 42E')
        num = int(tk['ch']) if tk else 100000 + base + len(out)
        out.append({'num': num, 'name': name, 'group': group, 'tp': key,
                    'id': chan_id(t['freq'], t['pol'], sid),
                    'opts': OVERRIDES.get((t['freq'], t['pol'], sid), []),
                    'url': 'http://%s/?%s' % (host, tp_query(t, pids)),
                    'provider': s.get('provider', '')})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', default='127.0.0.1:18080')
    ap.add_argument('--out', default=HERE + '/42E-FTA.m3u8')
    ap.add_argument('--json', default=HERE + '/42E-tables.json')
    ap.add_argument('--only', default='')
    a = ap.parse_args()

    tkgs = {}
    for r in csv.DictReader(open(TKGS_CSV, encoding='utf-8')):
        f, pol = r['transponder'].split()[:2]
        tkgs[(int(f), pol, int(r['sid']))] = r

    tps = transponders()
    if a.only:
        keep = {x.strip().upper() for x in a.only.split(',')}
        tps = [t for t in tps if '%d%s' % (t['freq'], t['pol']) in keep]

    # Tables from earlier runs: a transponder that fails now (fade on the
    # marginal 12458 H/V) keeps its last good tables, and --only runs top
    # the saved set up instead of replacing it.
    try:
        tables = json.load(open(a.json, encoding='utf-8'))
    except (OSError, ValueError):
        tables = {}

    for t in tps:
        key = '%d %s' % (t['freq'], t['pol'])
        for attempt in range(3):
            try:
                r = scan_tp(a.host, t)
            except Exception as e:  # noqa: BLE001
                r = {'error': str(e)}
            if 'error' not in r:
                break
            r['error'] += ' (attempt %d)' % (attempt + 1)
        if 'error' in r:
            old = tables.get(key, {})
            note = (', keeping tables from %s' % old.get('when', 'an earlier run')
                    if 'progs' in old else '')
            print('%-9s %s%s' % (key, r['error'], note), flush=True)
            if 'progs' not in old:
                tables[key] = {'tp': t, 'error': r['error']}
            continue
        # JSON-shaped (string keys) so fresh and loaded tables look alike
        tables[key] = {'tp': t, 'tsid': r['tsid'], 'secs': r['secs'],
                       'when': time.strftime('%Y-%m-%d %H:%M'),
                       'progs': {str(k): v for k, v in r['progs'].items()},
                       'pmts': {str(k): v for k, v in r['pmts'].items()},
                       'sdt': {str(k): v for k, v in r['sdt'].items()}}
        n_fta, n_ca = count_services(tables[key])
        print('%-9s %-6s %5d kS/s  %2d services: %2d FTA, %2d CA  (%.1f s)' % (
            key, t['msys'], t['sr'], len(r['progs']), n_fta, n_ca, r['secs']), flush=True)

    entries = []
    for key, tb in sorted(tables.items()):
        if 'progs' in tb:
            entries += services(tb, tkgs, a.host, len(entries))
    entries.sort(key=lambda e: (e['group'] == 'Radio', e['num']))
    with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write('#EXTM3U\n')
        for e in entries:
            f.write('#EXTINF:-1 tvg-id="%s" tvg-chno="%s" group-title="%s",%s\n' % (
                e['id'], e['num'] if e['num'] < 100000 else '', e['group'], e['name']))
            f.write('#EXTVLCOPT:network-caching=1500\n')
            for o in e['opts']:
                f.write('#EXTVLCOPT:%s\n' % o)
            f.write('%s\n' % e['url'])
    with open(a.json, 'w', encoding='utf-8') as f:
        json.dump(tables, f, ensure_ascii=False, indent=1)
    tv = sum(1 for e in entries if e['group'] != 'Radio')
    print('%d entries (%d TV, %d radio) -> %s' % (len(entries), tv, len(entries) - tv, a.out))


if __name__ == '__main__':
    sys.exit(main())
