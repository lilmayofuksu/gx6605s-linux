#!/usr/bin/env python3
"""Scan C-SKY ABIV1 binaries for r1 read after a gas PIC long branch.

gas widens an out-of-range jbt/jbf/jbr in -pic code to
    subi r0,8; st.w r15,(r0); bsr .+2; lrw r1,LIT; addu r1,r15;
    ld.w r15,(r0); addi r0,8; jmp r1
so r1 holds the branch target when it arrives.  Code at the target that
reads r1 before writing it got garbage (the static chain bug of patch
0013).  For each such sequence this walks the code at the target
(following branches, up to a limit) and reports a read of r1.

    binr1.py [--objdump PATH] file ...      exit 1 on a finding
"""
import re
import subprocess
import sys

OBJDUMP = 'csky-linux-uclibc-objdump'
LINE = re.compile(r'^\s*([0-9a-f]+):\s+(?:[0-9a-f]{4}\s+)+\s*(\S+)\s*(.*)$')
R1 = re.compile(r'(?<![\w])r1(?![\w])')
WRITE_FIRST = {'lrw', 'movi', 'mov', 'ld.w', 'ld.h', 'ld.b', 'ldw', 'ldh', 'ldb',
               'bgeni', 'bmaski', 'mvc', 'mvcv', 'mfcr', 'xtrb0', 'xtrb1',
               'xtrb2', 'xtrb3'}
COND = {'bt', 'bf'}
UNCOND = {'br'}
STOP = {'jmp', 'rts', 'rte', 'rfi', 'jmpi'}
CALL = {'bsr', 'jsr', 'jsri'}
TARGET = re.compile(r'//\s*([0-9a-f]+)\s*(<[^>]*>)?')


def disasm(path):
    out = subprocess.run([OBJDUMP, '-d', path], capture_output=True,
                         text=True, errors='replace').stdout
    insns = {}
    order = []
    for line in out.splitlines():
        m = LINE.match(line)
        if not m:
            continue
        a = int(m.group(1), 16)
        op = m.group(2)
        rest = m.group(3)
        ops, _, comment = rest.partition('//')
        insns[a] = (op, [o.strip() for o in ops.split(',')] if ops.strip() else [],
                    comment.strip(), line.strip())
        order.append(a)
    return insns, order


def r1_effect(op, ops):
    """'w' write first, 'r' read, None neither"""
    if not any(R1.search(o) for o in ops):
        return None
    if op in WRITE_FIRST and ops and ops[0] == 'r1' \
            and not any(R1.search(o) for o in ops[1:]):
        return 'w'
    return 'r'


def walk(insns, order_index, order, start, limit=400):
    """return the first instruction reading r1 before a write, or None"""
    todo, seen, steps = [start], set(), 0
    while todo and steps < limit:
        a = todo.pop()
        while a in insns and a not in seen and steps < limit:
            seen.add(a)
            steps += 1
            op, ops, comment, text = insns[a]
            idx = order_index[a]
            nxt = order[idx + 1] if idx + 1 < len(order) else None
            if op in CALL:
                t = TARGET.search(comment)
                if op == 'bsr' and t and int(t.group(1), 16) == nxt:
                    a = nxt                     # bsr .+2 (PC base)
                    continue
                # nested functions are name.N (clones are foo.isra.0 etc.)
                if t and t.group(2) and re.fullmatch(r'<[^.+>]+\.\d+>', t.group(2)):
                    return text                 # call of a nested function
                if op == 'jsr' and ops and ops[0] == 'r1':
                    return text
                break                           # r1 is call-clobbered
            eff = r1_effect(op, ops)
            if eff == 'r':
                return text
            if eff == 'w':
                break
            if op in STOP:
                break
            if op in COND or op in UNCOND:
                t = TARGET.search(comment)
                if t:
                    todo.append(int(t.group(1), 16))
                if op in UNCOND:
                    break
            a = nxt
    return None


def scan(path):
    insns, order = disasm(path)
    order_index = {a: i for i, a in enumerate(order)}
    found, nseq = [], 0
    for i in range(len(order) - 7):
        a = order[i]
        seq = [insns[order[i + k]] for k in range(8)]
        ops = [s[0] for s in seq]
        if ops != ['subi', 'st.w', 'bsr', 'lrw', 'addu', 'ld.w', 'addi', 'jmp']:
            continue
        if seq[3][1][:1] != ['r1'] or seq[7][1] != ['r1'] or seq[0][1][-1:] != ['8']:
            continue
        nseq += 1
        lrw_addr = order[i + 3]
        lit = int(seq[3][1][1], 16) if seq[3][1][1].startswith('0x') else int(seq[3][1][1])
        target = (lrw_addr + lit) & 0xffffffff
        if target not in insns:
            found.append(f'{path}: {a:#x}: long branch to {target:#x}, not an instruction')
            continue
        bad = walk(insns, order_index, order, target)
        if bad:
            found.append(f'{path}: {a:#x}: long branch to {target:#x} reads r1: {bad}')
    return nseq, found


def main():
    global OBJDUMP
    args = sys.argv[1:]
    if args[:1] == ['--objdump']:
        OBJDUMP, args = args[1], args[2:]
    total, bad = 0, 0
    for p in args:
        n, found = scan(p)
        total += n
        for f in found:
            print(f)
            bad += 1
    print(f'# {len(args)} files, {total} long branches, {bad} reading r1', file=sys.stderr)
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
