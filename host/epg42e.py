"""EPG for Türksat 42E from the box: read the DVB EIT (PID 0x12) through
minisatip and write XMLTV whose channel ids match the playlist's tvg-id.

Every 42E transponder carries only its own services' EIT (now/next 0x4E +
schedule 0x50, today and tomorrow), so each transponder of the playlist is
visited in turn (~10-30 s each). Events are merged into a cache, so a
transponder that fails this run keeps its earlier schedule.

  py -3.10 epg42e.py [--host 127.0.0.1:18080] [--only 11794V,12226V]
  py -3.10 epg42e.py --analyze capture.ts      what EIT a TS capture holds
"""
import argparse
import collections
import csv
import datetime as dt
import json
import os
import socket
import sys
import time
from xml.sax.saxutils import escape, quoteattr

import m3u42e  # noqa: E402  (beside this script: Sections, dvb_text, parse_sdt, services)

# table-driven MPEG-2 CRC: the bitwise one in m3u42e is too slow for EIT volume
_T = []
for _i in range(256):
    _c = _i << 24
    for _ in range(8):
        _c = ((_c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if _c & 0x80000000 else (_c << 1) & 0xFFFFFFFF
    _T.append(_c)


def crc32_fast(b):
    c = 0xFFFFFFFF
    for x in b:
        c = ((c << 8) & 0xFFFFFFFF) ^ _T[(c >> 24) ^ x]
    return c


m3u42e.crc32_mpeg = crc32_fast


def bcd(b):
    return (b >> 4) * 10 + (b & 15)


def text_prefix(b):
    """DVB character-table selector at the start of a text, if any"""
    if not b or b[0] >= 0x20:
        return b''
    return b[:3] if b[0] == 0x10 else b[:1]


def parse_eit(sec):
    """-> (table_id, (onid, tsid, sid), version, section_no, [event dict])"""
    tid = sec[0]
    sid = (sec[3] << 8) | sec[4]
    ver = (sec[5] >> 1) & 31
    tsid = (sec[8] << 8) | sec[9]
    onid = (sec[10] << 8) | sec[11]
    evs = []
    i = 14
    while i + 12 <= len(sec) - 4:
        eid = (sec[i] << 8) | sec[i + 1]
        mjd = (sec[i + 2] << 8) | sec[i + 3]
        h, m, s = bcd(sec[i + 4]), bcd(sec[i + 5]), bcd(sec[i + 6])
        dur = bcd(sec[i + 7]) * 3600 + bcd(sec[i + 8]) * 60 + bcd(sec[i + 9])
        dl = ((sec[i + 10] & 15) << 8) | sec[i + 11]
        ev = {'id': eid, 'start': None if mjd == 0xFFFF else (mjd - 40587) * 86400 + h * 3600 + m * 60 + s,
              'dur': dur, 'running': sec[i + 10] >> 5}
        ext = {}
        j, end = i + 12, i + 12 + dl
        while j + 2 <= end:
            tag, ln = sec[j], sec[j + 1]
            d = sec[j + 2:j + 2 + ln]
            if tag == 0x4D and len(d) >= 5:
                ev['lang'] = d[:3].decode('latin1')
                nl = d[3]
                ev['title'] = m3u42e.dvb_text(d[4:4 + nl])
                tl = d[4 + nl]
                ev['short'] = m3u42e.dvb_text(d[5 + nl:5 + nl + tl])
            elif tag == 0x4E and len(d) >= 6:
                il = d[4]
                tl = d[5 + il]
                ext[d[0] >> 4] = d[6 + il:6 + il + tl]
            elif tag == 0x54:
                ev['content'] = [d[k] for k in range(0, len(d), 2)]
            elif tag == 0x55 and len(d) >= 4:
                ev['rating'] = d[3]
            j += 2 + ln
        if ext:
            # each piece may repeat the character-table prefix; keep the first's
            parts = [ext[k] for k in sorted(ext)]
            pre = text_prefix(parts[0])
            ev['ext'] = m3u42e.dvb_text(parts[0] + b''.join(
                p[len(pre):] if pre and p.startswith(pre) else p for p in parts[1:]))
        evs.append(ev)
        i = end
    return tid, (onid, tsid, sid), ver, sec[6], evs


def read_ts(path):
    sec = m3u42e.Sections()
    data = open(path, 'rb').read()
    for i in range(0, len(data) - 187, 188):
        sec.packet(data[i:i + 188])
    return sec.out


def analyze(path):
    secs = read_ts(path)
    names = {}
    eit = collections.defaultdict(dict)   # svc -> eid -> ev
    tables = collections.Counter()
    svc_tables = collections.defaultdict(set)
    for pid, s in secs:
        if pid == 0x11 and s[0] in (0x42, 0x46):
            tsid, onid = (s[3] << 8) | s[4], (s[8] << 8) | s[9]
            for sid, v in m3u42e.parse_sdt(s).items():
                names[(onid, tsid, sid)] = v.get('name', '?')
        elif pid == 0x12 and 0x4E <= s[0] <= 0x6F:
            tid, svc, ver, sn, evs = parse_eit(s)
            tables[tid] += 1
            svc_tables[svc].add(tid)
            for e in evs:
                eit[svc][e['id']] = e
    print('sections by table_id:', {hex(k): v for k, v in sorted(tables.items())})
    now = max((e['start'] for d in eit.values() for e in d.values() if e['start']), default=0)
    print('%d services with EIT, %d with names from SDT' % (len(eit), sum(1 for s in eit if s in names)))
    rows = []
    for svc, d in eit.items():
        st = [e['start'] for e in d.values() if e['start']]
        en = [e['start'] + e['dur'] for e in d.values() if e['start']]
        kinds = ''.join(sorted({'pf' if t in (0x4E, 0x4F) else 'sch' for t in svc_tables[svc]}))
        rows.append((names.get(svc, '?'), svc, len(d), min(st) if st else 0, max(en) if en else 0,
                     'actual' if any(t in (0x4E,) or 0x50 <= t <= 0x5F for t in svc_tables[svc]) else 'other', kinds))
    rows.sort(key=lambda r: -(r[4] - r[3]))
    for n, svc, cnt, a, b, where, kinds in rows[:200]:
        print('  %-26s onid %5d tsid %5d sid %5d  %3d events  %s .. %s (%.1f days)  %s %s' % (
            n[:26], svc[0], svc[1], svc[2], cnt,
            dt.datetime.utcfromtimestamp(a).strftime('%m-%d %H:%M') if a else '-',
            dt.datetime.utcfromtimestamp(b).strftime('%m-%d %H:%M') if b else '-',
            (b - a) / 86400 if a else 0, where, kinds))
    # sample events of the first named service
    for n, svc, *_ in rows:
        if n != '?':
            print('\nsample: %s' % n)
            for e in sorted(eit[svc].values(), key=lambda e: e['start'] or 0)[:6]:
                print('  %s %3d min  %s | %s | %s' % (
                    dt.datetime.utcfromtimestamp(e['start']).strftime('%m-%d %H:%M') if e['start'] else '-',
                    e['dur'] // 60, e.get('title'), (e.get('short') or '')[:60], (e.get('ext') or '')[:60]))
            break


HERE = os.path.dirname(os.path.abspath(__file__))
TABLES = os.path.join(HERE, '42E-tables.json')  # m3u42e.py's output
GENRES = {1: 'Movie / Drama', 2: 'News / Current affairs', 3: 'Show / Game show', 4: 'Sports',
          5: "Children's / Youth programmes", 6: 'Music / Ballet / Dance',
          7: 'Arts / Culture (without music)', 8: 'Social / Political issues / Economics',
          9: 'Education / Science / Factual topics', 10: 'Leisure hobbies'}


def playlist_channels():
    """{tp key: (tp, {sid: entry}, tsid)} for the services the playlist has"""
    tables = json.load(open(TABLES, encoding='utf-8'))
    tkgs = {}
    for r in csv.DictReader(open(m3u42e.TKGS_CSV, encoding='utf-8')):
        f, pol = r['transponder'].split()[:2]
        tkgs[(int(f), pol, int(r['sid']))] = r
    out = {}
    for key, tb in sorted(tables.items()):
        if 'progs' not in tb:
            continue
        ents = m3u42e.services(tb, tkgs, '-', 0)
        if ents:
            out[key] = (tb['tp'], {int(e['id'].split('.')[1]): e for e in ents}, tb.get('tsid'))
    return out


def grab_tp(host, t, sids, others, timeout=75):
    """EIT p/f + schedule for these sids from one transponder (actual tables),
    plus whatever 'other TS' tables it carries for the (tsid, sid)s in others"""
    st = {'n': 0, 'keys': set(), 'seg': {}, 'last': {}, 'ltid': {}, 't0': time.time(), 'new': time.time()}

    def complete():
        # every segment is sent, empty ones as one empty section (checked on 11794 V)
        for (sid, tid, ver), last in st['last'].items():
            if tid != 0x4E and any((sid, tid, ver, g) not in st['seg'] for g in range(last // 8 + 1)):
                return False
        tabs = {(sid, tid) for sid, tid, _ in st['last']}
        for (sid, ltid) in st['ltid'].items():
            if any((sid, t) not in tabs for t in range(0x50, ltid + 1)):
                return False
        for (sid, tid, ver, seg), last in st['seg'].items():
            for n in range(seg * 8, last + 1):
                if (sid, tid, n, ver) not in st['keys']:
                    return False
        return True

    def until(out):
        now = time.time()
        for pid, s in out[st['n']:]:
            if pid == 0 and s[0] == 0:
                st['locked'] = True
            if pid != 0x12 or not (s[0] == 0x4E or 0x50 <= s[0] <= 0x5F):
                continue
            sid = (s[3] << 8) | s[4]
            if sid not in sids:
                continue
            ver = (s[5] >> 1) & 31
            k = (sid, s[0], s[6], ver)
            if k not in st['keys']:
                st['keys'].add(k)
                st['new'] = now
                st['seg'][(sid, s[0], ver, s[6] // 8)] = s[12] if s[0] != 0x4E else s[7]
                st['last'][(sid, s[0], ver)] = s[7]
                if s[0] != 0x4E:
                    st['ltid'][sid] = max(st['ltid'].get(sid, 0), s[13])
        st['n'] = len(out)
        el, quiet = now - st['t0'], now - st['new']
        return el >= 10 and (quiet >= 15 or (quiet >= 5 and complete()))

    out, secs = fetch_raw(host, m3u42e.tp_query(t, [0, 18]), until, timeout)
    ev = collections.defaultdict(dict)     # actual: sid -> eid -> event
    other = collections.defaultdict(dict)  # other TS: (tsid, sid) -> eid -> event
    for pid, s in out:
        if pid != 0x12:
            continue
        actual = s[0] == 0x4E or 0x50 <= s[0] <= 0x5F
        oth = s[0] == 0x4F or 0x60 <= s[0] <= 0x6F
        key = ((s[8] << 8) | s[9], (s[3] << 8) | s[4])
        if not ((actual and key[1] in sids) or (oth and key in others)):
            continue
        tid, svc, ver, sn, evs = parse_eit(s)
        dst = ev[key[1]] if actual else other[key]
        for e in evs:
            if e['start'] is None or not e.get('title'):
                continue
            old = dst.get(e['id'], {})
            old.update({k: v for k, v in e.items() if v not in (None, '', [])})
            dst[e['id']] = old
    return ev, other, secs, len(st['keys']), st.get('locked', False)


def fetch_raw(host, query, until, timeout):
    """minisatip HTTP TS (HTTP/1.0, raw TS after the headers) on a plain socket,
    so a transponder that sends nothing on the PIDs ends via until() instead of
    blocking in a read; until() is called on data and once a second."""
    h, p = host.split(':')
    s = socket.create_connection((h, int(p)), timeout=10)
    try:
        s.sendall(('GET /?%s HTTP/1.0\r\nHost: %s\r\n\r\n' % (query, host)).encode())
        s.settimeout(1.0)
        buf, t0 = b'', time.time()
        while b'\r\n\r\n' not in buf:
            if time.time() - t0 > 10:
                raise RuntimeError('no HTTP response')
            try:
                d = s.recv(65536)
            except socket.timeout:
                continue
            if not d:
                raise RuntimeError('connection closed')
            buf += d
        head, buf = buf.split(b'\r\n\r\n', 1)
        status = head.split(b'\r\n')[0].decode('latin1')
        if ' 200 ' not in status:
            raise RuntimeError(status)
        secs, t0 = m3u42e.Sections(), time.time()
        while time.time() - t0 < timeout:
            try:
                d = s.recv(65536)
            except socket.timeout:
                d = None
            if d == b'':
                break
            if d:
                buf += d
                n = len(buf) // 188 * 188
                for k in range(0, n, 188):
                    secs.packet(buf[k:k + 188])
                buf = buf[n:]
            if until(secs.out):
                break
    finally:
        s.close()
    return secs.out, time.time() - t0


def xmltv(chans, cache, path):
    now = time.time()
    fmt = lambda t: time.strftime('%Y%m%d%H%M%S +0000', time.gmtime(t))  # noqa: E731
    n = 0
    with open(path + '.tmp', 'w', encoding='utf-8', newline='\n') as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n<!DOCTYPE tv SYSTEM "xmltv.dtd">\n')
        f.write('<tv generator-info-name="epg42e" source-info-name="Türksat 42E DVB EIT">\n')
        for cid, e in chans:
            f.write('  <channel id=%s>\n    <display-name lang="tr">%s</display-name>\n' % (
                quoteattr(cid), escape(e['name'])))
            if e['num'] < 100000:
                f.write('    <display-name>%d</display-name>\n' % e['num'])
            f.write('  </channel>\n')
        for cid, e in chans:
            for ev in sorted(cache.get(cid, {}).values(), key=lambda v: v['start']):
                if ev['start'] + ev['dur'] < now - 6 * 3600:
                    continue
                f.write('  <programme start="%s" stop="%s" channel=%s>\n' % (
                    fmt(ev['start']), fmt(ev['start'] + ev['dur']), quoteattr(cid)))
                f.write('    <title lang="tr">%s</title>\n' % escape(ev['title']))
                short, ext = ev.get('short', ''), ev.get('ext', '')
                if short and ext and short != ext:
                    f.write('    <sub-title lang="tr">%s</sub-title>\n' % escape(short))
                if ext or short:
                    f.write('    <desc lang="tr">%s</desc>\n' % escape(ext or short))
                for c in ev.get('content', [])[:1]:
                    if c >> 4 in GENRES:
                        f.write('    <category lang="en">%s</category>\n' % escape(GENRES[c >> 4]))
                r = ev.get('rating')
                if r and 1 <= r <= 0x0F:
                    f.write('    <rating system="TR">\n      <value>%d+</value>\n    </rating>\n' % (r + 3))
                f.write('  </programme>\n')
                n += 1
        f.write('</tv>\n')
    os.replace(path + '.tmp', path)
    return n


def store(cache, cid, events):
    """a fresh schedule replaces the cached future of that channel"""
    now = time.time()
    evs = {k: v for k, v in cache.get(cid, {}).items() if v['start'] + v['dur'] < now}
    evs.update({str(k): v for k, v in events.items()})
    cache[cid] = evs


def grab(a):
    allch = playlist_channels()
    tps = allch
    if a.only:
        keep = {x.strip().upper() for x in a.only.split(',')}
        tps = {k: v for k, v in tps.items() if k.replace(' ', '') in keep}
    # 'other TS' EIT is keyed by (tsid, sid)
    others = {(tsid, sid): e['id'] for _, (_, ents, tsid) in allch.items() for sid, e in ents.items()}
    try:
        cache = json.load(open(a.cache, encoding='utf-8'))
    except (OSError, ValueError):
        cache = {}
    t_all = time.time()
    fresh, other_ev = set(), collections.defaultdict(dict)
    for key, (t, ents, tsid) in tps.items():
        ev, err = None, ''
        for attempt in range(2):
            try:
                ev, oth, secs, nsec, locked = grab_tp(a.host, t, set(ents), others)
            except Exception as e:  # noqa: BLE001
                ev, err = None, str(e)
                continue
            if locked:
                break
            ev, err = None, 'no lock'
        if ev is None:
            print('%-9s failed: %s (keeping cached events)' % (key, err), flush=True)
            continue
        for sid, e in ents.items():
            if ev.get(sid):
                store(cache, e['id'], ev[sid])
                fresh.add(e['id'])
        for k, evs in oth.items():
            other_ev[others[k]].update(evs)
        print('%-9s %4.1f s  %3d sections  %2d/%2d channels with EPG, %4d events%s' % (
            key, secs, nsec, sum(1 for sid in ents if ev.get(sid)), len(ents),
            sum(len(ev.get(sid, {})) for sid in ents),
            ', other-TS EIT for %d services' % sum(1 for v in oth.values() if v)
            if any(oth.values()) else ''), flush=True)
    # services whose own transponder had nothing, but another carried their EIT
    used = [cid for cid, evs in other_ev.items() if cid not in fresh and evs]
    for cid in used:
        store(cache, cid, other_ev[cid])
    if used:
        print('other-TS EIT filled %d channels' % len(used))
    cutoff = time.time() - 12 * 3600
    cache = {cid: {k: v for k, v in evs.items() if v['start'] + v['dur'] > cutoff}
             for cid, evs in cache.items()}
    with open(a.cache + '.tmp', 'w', encoding='utf-8') as f:
        json.dump(cache, f, ensure_ascii=False)
    os.replace(a.cache + '.tmp', a.cache)
    chans = sorted(((e['id'], e) for _, (_, ents, _) in allch.items() for e in ents.values()),
                   key=lambda x: (x[1]['group'] == 'Radio', x[1]['num']))
    n = xmltv(chans, cache, a.out)
    have = sum(1 for cid, _ in chans if cache.get(cid))
    print('%d programmes for %d of %d channels -> %s (%.0f s)' % (n, have, len(chans), a.out, time.time() - t_all))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--analyze')
    ap.add_argument('--host', default='127.0.0.1:18080')
    ap.add_argument('--only', default='')
    ap.add_argument('--out', default=HERE + '/42E-epg.xml')
    ap.add_argument('--cache', default=HERE + '/epg-cache.json')
    a = ap.parse_args()
    if a.analyze:
        analyze(a.analyze)
    else:
        grab(a)
