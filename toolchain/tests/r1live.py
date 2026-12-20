#!/usr/bin/env python3
"""Find r1 live across a relaxable branch in C-SKY ABIV1 assembly.

gas turns an out-of-range jbt/jbf/jbr into a sequence that loads the
target into r1 (with -pic, the default for PIC and PIE code since patch
0010; without it the unconditional form is jmpi and r1 survives):

    jbf L   ->   bt 1f; subi sp,8; stw r15,(sp); bsr 0f; 0: lrw r1,disp;
                 addu r1,r15; ldw r15,(sp); addi sp,8; jmp r1; .long; 1:

So r1 is destroyed on the TAKEN edge of every jbt/jbf/jbr, but not on the
fall-through edge of a conditional one.  GCC keeps r1 fixed; the only
value it carries is the static chain of nested functions (live from
function entry to its first use, and from its load to the call).  This
builds each function's control flow graph from GCC's .s output, computes
r1 liveness backwards and reports every jbt/jbf/jbr whose target has r1
live on entry.

    r1live.py [--pic-only] file.s ...     exit 1 on a finding

Calls clobber r1 (it is call-used); a call also reads it when the callee
takes a static chain (r1 live at the callee's entry; same file).  `jmp rX` (switch tables,
nonlocal goto) is treated as having no successors.
"""
import re
import sys

WRITE_ONLY = {
    'mov', 'movi', 'lrw', 'ldw', 'ldh', 'ldb', 'ld', 'ld.w', 'ld.h', 'ld.b',
    'bgeni', 'bmaski', 'mvc', 'mvcv', 'mfcr', 'xtrb0', 'xtrb1', 'xtrb2',
    'xtrb3', 'grs',
}
RELAX = {'jbt', 'jbf', 'jbr'}           # gas may expand these through r1
COND = {'jbt', 'jbf', 'bt', 'bf'}
UNCOND = {'jbr', 'br'}
STOP = {'rts', 'rte', 'rfi', 'jmp', 'jmpi'}   # no successor in the function
CALLS = {'bsr', 'jbsr', 'jsr', 'jsri'}
R1 = re.compile(r'(?<![\w.])r1(?![\w-])')
LABEL = re.compile(r'^([.\w$]+):')


class Insn:
    __slots__ = ('op', 'args', 'line', 'text', 'use', 'defn', 'succ',
                 'target', 'live_in')


def parse(path):
    """yield (function name, [Insn], {label: index})"""
    fn, insns, labels = None, [], {}
    for no, raw in enumerate(open(path, errors='replace'), 1):
        line = raw.split('//')[0].split('#')[0].strip()
        while True:
            m = LABEL.match(line)
            if not m:
                break
            name = m.group(1)
            if not name.startswith('.L') and not name.startswith('$'):
                if fn is not None and insns:
                    yield fn, insns, labels
                fn, insns, labels = name, [], {}
            else:
                labels[name] = len(insns)
            line = line[m.end():].strip()
        if not line or line.startswith('.') or fn is None:
            if line.startswith('.size') and fn is not None:
                yield fn, insns, labels
                fn, insns, labels = None, [], {}
            continue
        parts = line.split(None, 1)
        i = Insn()
        i.op = parts[0].lower()
        i.args = [a.strip() for a in parts[1].split(',')] if len(parts) > 1 else []
        i.line, i.text = no, line
        insns.append(i)
    if fn is not None and insns:
        yield fn, insns, labels


def analyse(fn, insns, labels, takers):
    n = len(insns)
    for k, i in enumerate(insns):
        argstr = ','.join(i.args)
        i.use = i.defn = False
        i.target = None
        nxt = [k + 1] if k + 1 < n else []
        if i.op in CALLS:
            tgt = i.args[0] if i.args else ''
            if i.op == 'bsr' and labels.get(tgt) == k + 1:
                i.succ = nxt                    # PIC base: bsr to next insn
                continue
            i.use = bool(R1.search(argstr)) or tgt in takers
            i.defn = True                       # r1 is call-clobbered
            i.succ = nxt
            continue
        if i.op in COND or i.op in UNCOND:
            t = labels.get(i.args[0]) if i.args else None
            if t is not None and t >= n:
                t = None
            i.target = t
            i.succ = ([t] if t is not None else []) + (nxt if i.op in COND else [])
            continue
        if i.op in STOP:
            i.use = bool(R1.search(argstr))
            i.succ = []
            continue
        i.succ = nxt
        if R1.search(argstr):
            if (i.op in WRITE_ONLY and i.args and i.args[0] == 'r1'
                    and not any(R1.search(a) for a in i.args[1:])):
                i.defn = True
            else:
                i.use = True
                if i.op in ('ldm', 'ldq', 'pop'):
                    i.defn = True
    # backward liveness to a fixed point
    for i in insns:
        i.live_in = False
    changed = True
    while changed:
        changed = False
        for i in reversed(insns):
            out = any(insns[s].live_in for s in i.succ)
            li = i.use or (out and not i.defn)
            if li != i.live_in:
                i.live_in, changed = li, True
    found = []
    if insns and insns[0].live_in:
        found.append((fn, None, None))          # takes a static chain
    for i in insns:
        if i.op in RELAX and i.target is not None and insns[i.target].live_in:
            found.append((fn, i, insns[i.target]))
    return found


def main():
    args = sys.argv[1:]
    hits = 0
    for p in args:
        funcs = list(parse(p))
        # a call reads r1 if the callee takes a static chain, i.e. has r1
        # live on entry (nested functions are local to the file); iterate
        # until that set is stable (it only grows)
        takers = set()
        while True:
            results = {fn: analyse(fn, insns, labels, takers)
                       for fn, insns, labels in funcs}
            new = {fn for fn, r in results.items()
                   if any(br is None for _, br, _ in r)}
            if new <= takers:
                break
            takers |= new
        for fn, r in results.items():
            for fn_, br, tgt in r:
                if br is None:
                    continue
                hits += 1
                print(f'{p}:{br.line}: {fn_}: r1 live at the target of '
                      f'"{br.text}" (line {tgt.line}: {tgt.text})')
    sys.exit(1 if hits else 0)


if __name__ == '__main__':
    main()
