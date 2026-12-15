"""Summarise the box's signal log (gxmon, /var/log/gxmon/*.log).

  py -3.10 gxmon_report.py --ssh "ssh root@gx6605s" [--days 2]
  py -3.10 gxmon_report.py --file 2026-12-15.log ...

With --ssh, fetches the last --days logs from the box (the command must run
its last argument as a shell command there) and keeps a copy in ./logs/.
Prints, per reference transponder, lock rate and SNR (mean/min/max, latest),
then an hourly SNR grid (local time) so fades line up with the weather.
"""
import argparse
import collections
import datetime as dt
import os
import re
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
LINE = re.compile(r'^(\S+Z) (sweep|live) (\d+[VH]) (\d+) (lock|lost|nolock)\s+\S+(?:\s+snr (\S+))?'
                  r'(?:\s+min (\S+))?(?:\s+st \S+\s+snr (\S+))?.*?(?:sig (\d+))?(?:\s+ucb (\d+))?$')


def fetch(ssh, days):
    """ssh: any command that runs its last argument as a shell command on the
    box, e.g. 'ssh root@gx6605s' or 'plink -batch root@<box>'"""
    # no double quotes or backslashes inside: the command line goes through a shell
    cmd = 'for f in $(ls /var/log/gxmon/*.log | tail -%d); do echo == $f; cat $f; done' % days
    out = subprocess.run('%s "%s"' % (ssh, cmd), shell=True, capture_output=True,
                         text=True, encoding='utf-8', errors='replace').stdout
    os.makedirs(HERE + '/logs', exist_ok=True)
    lines, name = [], None
    files = collections.defaultdict(list)
    for ln in out.splitlines():
        if ln.startswith('== '):
            name = os.path.basename(ln[3:].strip())
        elif name and re.match(r'^\d{4}-', ln):
            files[name].append(ln)
            lines.append(ln)
    for n, ls in files.items():
        with open(os.path.join(HERE, 'logs', n), 'w', encoding='utf-8', newline='\n') as f:
            f.write('\n'.join(ls) + '\n')
    return lines


def parse(lines):
    recs = []
    for ln in lines:
        m = LINE.match(ln)
        if not m:
            continue
        t = dt.datetime.strptime(m.group(1), '%Y-%m-%dT%H:%M:%SZ').replace(tzinfo=dt.timezone.utc)
        snr = m.group(6) or m.group(8)
        recs.append({'t': t, 'kind': m.group(2), 'tp': m.group(3), 'state': m.group(5),
                     'snr': float(snr) if snr and snr != '-' else None,
                     'min': float(m.group(7)) if m.group(7) and m.group(7) != '-' else None,
                     'ucb': int(m.group(10)) if m.group(10) else 0})
    return recs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ssh', help='command that runs a shell command on the box')
    ap.add_argument('--days', type=int, default=2)
    ap.add_argument('--file', nargs='*')
    a = ap.parse_args()
    lines = []
    if a.file:
        for p in a.file:
            lines += open(p, encoding='utf-8').read().splitlines()
    elif a.ssh:
        lines = fetch(a.ssh, a.days)
    else:
        ap.error('give --ssh "<command that runs a shell command on the box>" or --file')
    recs = [r for r in parse(lines) if r['kind'] == 'sweep']
    if not recs:
        print('no sweep records yet')
        return 1
    tps = sorted({r['tp'] for r in recs}, key=lambda s: (int(s[:-1]), s[-1]))
    local = dt.datetime.now().astimezone().tzinfo
    print('%d sweeps of %d TPs, %s .. %s (local)\n' % (
        len({r['t'].replace(second=0) for r in recs}), len(tps),
        recs[0]['t'].astimezone(local).strftime('%m-%d %H:%M'), recs[-1]['t'].astimezone(local).strftime('%m-%d %H:%M')))
    print('%-8s %6s %6s  %5s %5s %5s  %6s  %s' % ('TP', 'tries', 'lock%', 'mean', 'min', 'max', 'latest', 'ucb'))
    for tp in tps:
        rs = [r for r in recs if r['tp'] == tp]
        ok = [r for r in rs if r['state'] == 'lock']
        s = [r['snr'] for r in ok if r['snr'] is not None]
        last = rs[-1]
        print('%-8s %6d %5.0f%%  %5s %5s %5s  %6s  %d' % (
            tp, len(rs), 100 * len(ok) / len(rs),
            '%.1f' % statistics.mean(s) if s else '-', '%.1f' % min(s) if s else '-',
            '%.1f' % max(s) if s else '-',
            ('%.1f' % last['snr'] if last['snr'] is not None and last['state'] == 'lock' else last['state']),
            sum(r['ucb'] for r in rs)))
    # hourly grid
    print('\nhourly mean SNR (dB; "x" = no lock in that hour, "~" = some failed)')
    print('%-11s' % 'hour' + ''.join('%8s' % tp for tp in tps))
    hours = collections.defaultdict(lambda: collections.defaultdict(list))
    for r in recs:
        h = r['t'].astimezone(local).strftime('%m-%d %H:00')
        hours[h][r['tp']].append(r)
    for h in sorted(hours):
        row = '%-11s' % h
        for tp in tps:
            rs = hours[h].get(tp, [])
            s = [r['snr'] for r in rs if r['state'] == 'lock' and r['snr'] is not None]
            fail = sum(r['state'] != 'lock' for r in rs)
            cell = '' if not rs else ('x' if not s else '%.1f%s' % (statistics.mean(s), '~' if fail else ''))
            row += '%8s' % cell
        print(row)
    return 0


if __name__ == '__main__':
    sys.exit(main())
