#!/usr/bin/env python3
"""Audit the C-SKY ABIv1 GCC backend for undeclared condition-bit / r1 effects.

On C-SKY ABIv1 the only condition flag is C (PSR bit 0).  GCC models it as
hard register 33 (CC_REGNUM, mode CC).  An insn whose assembly changes C but
whose RTL has neither (set (reg:CC 33) ...) nor (clobber (reg:CC 33)), or one
that reads C without mentioning reg 33, is a latent miscompile: late-combine,
the schedulers, shrink-wrapping etc. may move a compare across it.  The same
holds for r1, which gas uses behind the compiler's back in several pseudo-ops
(xtrbN, divs/divu, long branches under -pic).

The script parses the machine description (following (include ...)), takes
each pattern's RTL and output template(s) -- plain, "@" multi-alternative,
"*" C code and { } C blocks -- and for C code also the string literals of the
output functions it calls in the backend's .cc files.  Every emitted mnemonic
is classified with a table derived from QEMU's ABIv1 translator and binutils
2.47 (print it with --table).

Report sections:
  (a) emits an instruction that writes C; the RTL neither sets nor clobbers CC
  (b) emits an instruction that reads C (before writing it); the RTL never
      mentions CC
  (d) the RTL sets CC but no emitted instruction writes C
  (e) emits a pseudo-op that clobbers r1; the RTL does not set/clobber r1
  (c) subroutine calls and traps (jsr, jsri, jbsr, bsr, trap) with the
      registers the pattern declares; with --helper-src the helper's register
      writes are derived from its assembly source and compared.

Exit status: 1 if (a), (b), (d) or (e) has an unwaived finding, 2 on usage or
parse errors, 0 otherwise.  A finding can be waived with a comment inside the
pattern or on the three lines above it:
    ;; cc-check: ok <reason>
Waived findings are still printed.

Usage:
    python3 check-cc-clobbers.py <gcc source>/gcc/config/csky
    python3 check-cc-clobbers.py <dir> --helper-src abiv1_lib1.S read_tp.S
    python3 check-cc-clobbers.py --table
"""

import argparse
import glob
import os
import re
import sys

# ---------------------------------------------------------------------------
# Oracle: which ABIv1 instructions read or write C.
# Verified against qemu-csky target/csky/translate_v1.c (cpu_c = env->psr_c)
# and op_helper_v1.c / helper.c, and binutils 2.47 opcodes/csky-opc.h and
# gas/config/tc-csky.c (aliases, macros, pseudo-op expansions).
# ---------------------------------------------------------------------------

QT = 'qemu translate_v1.c'
QH = 'qemu op_helper_v1.c'
OPC = 'binutils csky-opc.h'
TC = 'binutils tc-csky.c'

# name -> (writes_C, reads_C, flags, reference)
#   writes_C / reads_C: 1, 0, or 'psr' (only when the control register
#   operand is psr/cr0)
#   flags: r1       always clobbers r1
#          r1src    clobbers r1 unless the source operand is r1 itself
#          piclong  clobbers r1 when gas -pic relaxes it to the long form
#          call     subroutine call (writes r15)
#          trap     kernel trap (effect defined by the trap handler)
#          hilo     writes hi/lo
ORACLE = {}


def _o(names, w, r, flags, ref):
    for n in names.split():
        ORACLE[n] = (w, r, flags, ref)


# --- write C -------------------------------------------------------------
_o('cmphs', 1, 0, '', QT + ' /*cmphs*/: C = rx >=u ry')
_o('cmplt', 1, 0, '', QT + ' /*cmplt*/: C = rx <s ry')
_o('cmpne', 1, 0, '', QT + ' /*cmpne*/: C = rx != ry')
_o('cmpnei', 1, 0, '', QT + ' /*cmpnei*/: C = rx != imm')
_o('cmplti', 1, 0, '', QT + ' /*cmplti*/: C = rx <s imm')
_o('tst', 1, 0, '', QT + ' /*tst*/: C = (rx & ry) != 0')
_o('tstnbz', 1, 0, '', QT + ' tstnbz(): C = rx has no zero byte')
_o('btsti', 1, 0, '', QT + ' /*btsti*/: C = bit imm of rx')
_o('decgt', 1, 0, '', QT + ' /*decgt*/: rx -= 1; C = rx >s 0')
_o('declt', 1, 0, '', QT + ' /*declt*/: rx -= 1; C = rx <s 0')
_o('decne', 1, 0, '', QT + ' /*decne*/: rx -= 1; C = rx != 0')
_o('asrc', 1, 0, '', QT + ' /*asrc*/: C = rx & 1; rx >>= 1 (asri rx,0 encoding)')
_o('lslc', 1, 0, '', QT + ' /*lslc*/: C = rx >> 31; rx <<= 1 (lsli rx,0 encoding)')
_o('lsrc', 1, 0, '', QT + ' /*lsrc*/: C = rx & 1; rx >>= 1 (lsri rx,0 encoding)')
_o('xsr', 1, 1, '', QT + ' xsr(): rotate right through C (rotli rx,0 encoding)')
_o('addc', 1, 1, '', QT + ' addc(): rx += ry + C; C = carry out')
_o('subc', 1, 1, '', QT + ' subc(): rx -= ry + !C; C = no borrow')
for _n, _b in (('xtrb0', '31:24'), ('xtrb1', '23:16'), ('xtrb2', '15:8'),
               ('xtrb3', '7:0')):
    _o(_n, 1, 0, 'r1', QT + ' /*%s*/: r1 = rx[%s]; C = r1 != 0; gas appends '
       '"mov rz, r1" (%s OPRND_TYPE_REG_r1a)' % (_n, _b, TC))
_o('mvtc', 1, 0, '', QT + ' /*mvtc*/: C = V (DSP)')
_o('cprc', 1, 0, '', QT + ' /*cprc*/ -> helper_cprc (' + QH + '): C = FSR.C')
_o('idly4', 1, 0, '', QT + ' /*idly4*/: C = 0; helper.c sets C = 1 if an '
   'exception hits the window')
_o('rte', 1, 0, '', QT + ' /*rte*/ -> helper_rte (' + QH + '): PSR = EPSR')
_o('rfe', 1, 0, '', OPC + ' alias of rte (0x0002)')
_o('rfi', 1, 0, '', QT + ' /*rfi*/ -> helper_rfi (' + QH + '): PSR = FPSR')
_o('mtcr', 'psr', 0, '', QT + ' gen_mtcr cr0 -> helper_mtcr_cr0 (' + QH +
   '): C = bit 0 of rx (only when writing psr/cr0)')
# binutils aliases
_o('setc', 1, 0, '', OPC + ' alias: cmphs r0, r0 (C = 1)')
_o('clrc', 1, 0, '', OPC + ' alias: cmpne r0, r0 (C = 0)')
_o('tstle', 1, 0, '', OPC + ' alias: cmplti rd, 1')
_o('cmplei', 1, 0, '', OPC + ' alias: cmplti rd, imm + 1')
_o('tstne', 1, 0, '', OPC + ' alias: cmpnei rd, 0')
_o('tstlt', 1, 0, '', OPC + ' alias: btsti rd, 31')
_o('mtsti', 1, 0, '', OPC + ' alias: btsti rd, log2(imm)')
# gas macros (v1_macros_table)
_o('addc64', 1, 0, '', TC + ' csky_addc64: cmplt rx,rx (C = 0); addc; addc')
_o('subc64', 1, 0, '', TC + ' csky_subc64: cmphs rx,rx (C = 1); subc; subc')
_o('rolc rotlc', 1, 1, '', TC + ' csky_rolc: addc rd, rd')
_o('sxtrb0 sxtrb1 sxtrb2', 1, 0, 'r1', TC + ' csky_sxtrb: xtrbN rz, rx; sextb rz')
_o('idly', 1, 0, '', TC + ' csky_idly: idly4')
# FPU v1 compares: lrw rT, <fpu insn>; cpwir rT; cprc
_o('fcmphsd fcmpltd fcmpned fcmpuod fcmphss fcmplts fcmpnes fcmpuos '
   'fcmpzhsd fcmpzltd fcmpzned fcmpzuod fcmpzhss fcmpzlts fcmpznes fcmpzuos',
   1, 0, '', TC + ' v1_work_fpu_fo_fc: lrw rT, insn; cpwir rT; cprc (C = FSR.C)')
# --- read C --------------------------------------------------------------
_o('bt', 0, 1, '', QT + ' bt(): branch if C')
_o('bf', 0, 1, '', QT + ' bf(): branch if !C')
_o('jbt jbf', 0, 1, 'piclong', TC + ' pseudo: bt/bf, long: "b!c 1f; jmpi", '
   'long -pic: "b!c 1f; subi sp,8; stw r15; bsr; lrw r1; addu r1,r15; ldw r15; '
   'addi sp,8; jmp r1" (md_convert_frag COND_JUMP[_PIC])')
_o('mvc', 0, 1, '', QT + ' /*mvc*/: rx = C')
_o('mvcv', 0, 1, '', QT + ' /*mvcv*/: rx = !C')
_o('movt', 0, 1, '', QT + ' /*movt*/: if (C) rx = ry')
_o('movf', 0, 1, '', QT + ' /*movf*/: if (!C) rx = ry')
_o('movtf', 0, 1, '', TC + ' csky_movtf: movt rz, rx; movf rz, ry')
_o('clrt', 0, 1, '', QT + ' /*clrt*/: if (C) rx = 0')
_o('clrf', 0, 1, '', QT + ' /*clrf*/: if (!C) rx = 0')
_o('inct', 0, 1, '', QT + ' /*inct*/: rx += C')
_o('incf', 0, 1, '', QT + ' /*incf*/: rx += !C')
_o('dect', 0, 1, '', QT + ' /*dect*/: rx -= C')
_o('decf', 0, 1, '', QT + ' /*decf*/: rx -= !C')
_o('mfcr', 0, 'psr', '', QT + ' gen_mfcr cr0 -> helper_mfcr_cr0 (' + QH +
   '): merges C into the value (only when reading psr/cr0)')
# --- r1 / calls / traps --------------------------------------------------
_o('divs', 0, 0, 'r1src', QT + ' divs(): rx = rx / r1; gas inserts '
   '"mov r1, ry" (' + TC + ' OPRND_TYPE_REG_r1b)')
_o('divu', 0, 0, 'r1src', QT + ' divu(): rx = rx /u r1; gas inserts '
   '"mov r1, ry" (' + TC + ' OPRND_TYPE_REG_r1b)')
_o('jbr', 0, 0, 'piclong', TC + ' pseudo: br, long: jmpi, long -pic: '
   'sequence through r1 (md_convert_frag UNCD_JUMP[_PIC])')
_o('jsr', 0, 0, 'call', QT + ' /*jsr*/: r15 = pc + 2')
_o('jsri', 0, 0, 'call', QT + ' /*jsri*/: r15 = pc + 2')
_o('bsr', 0, 0, 'call', QT + ' bsr(): r15 = pc + 2')
_o('jbsr', 0, 0, 'call', TC + ' v1_work_jbsr: bsr or jsri [literal]; r15 only')
_o('trap', 0, 0, 'trap', QT + ' /*trapN*/: exception; Linux trap 3 = '
   'csky_get_tls (arch/csky/kernel/entry.S): writes a0 only, rte restores C')
_o('muls mulu mulsa mulua mulss mulus mac mulsha mulshs vmulsh vmulsha '
   'vmulshs vmulsw vmulswa vmulsws mulsw mulswa mulsws', 0, 0, 'hilo',
   QT + ': writes hi/lo (and V), not C')
_o('mthi mtlo', 0, 0, 'hilo', QT + ' /*mthi*/ /*mtlo*/: hi/lo = rx, V = 0')

# Every other ABIv1 mnemonic in binutils' csky_v1_opcodes[] (and the gas v1
# macros) neither reads nor writes C: their translate_v1.c cases do not touch
# cpu_c.
_V1_ALL = """
bkpt sync rfi stop wait doze idly4 trap mvtc cprc cpseti mvc mvcv ldq stq ldm
stm dect decf inct incf jmp jsr ff1 brev xtrb3 xtrb2 xtrb1 xtrb0 zextb sextb
zexth sexth declt tstnbz decgt decne clrt clrf abs not movt mult mac subu sub
addc subc cprgr movf lsr cmphs cmplt tst cmpne mfcr psrclr psrset mov bgenr
rsub ixw and xor mtcr asr lsl addu add ixh or andn addi cmplti subi cpwgr rsubi
cmpnei bmaski divu mflos mfhis mtlo mthi mflo mfhi andi bclri bgeni cpwir divs
cprsr cpwsr bseti btsti rotli xsr asrc asri lslc lsli lsrc lsri ldex ldex.w
ldwex stex stex.w stwex omflip0 omflip1 omflip2 omflip3 muls mulsa mulss mulu
mulua mulus vmulsh vmulsha vmulshs vmulsw vmulswa vmulsws movi mulsh mulsh.h
mulsha mulshs cprcr mulsw mulswa mulsws cpwcr jmpi jsri lrw ld.w ldw ld st.w
stw st ld.b ldb st.b stb ld.h ldh st.h sth bt bf br bsr jbt jbf jbr jbsr rts
rte rfe setc clrc tstle cmplei neg tstne tstlt mclri mgeni mseti mtsti rori
rotri nop fabss fnegs fsqrts frecips fadds fsubs fmacs fmscs fmuls fdivs
fnmacs fnmscs fnmuls fabsd fnegd fsqrtd frecipd faddd fsubd fmacd fmscd fmuld
fdivd fnmacd fnmscd fnmuld fabsm fnegm faddm fsubm fmacm fmscm fmulm fnmacm
fnmscm fnmulm fcmphsd fcmpltd fcmpned fcmpuod fcmphss fcmplts fcmpnes fcmpuos
fcmpzhsd fcmpzltd fcmpzned fcmpzuod fcmpzhss fcmpzlts fcmpznes fcmpzuos fstod
fdtos fsitos fsitod fuitos fuitod fstosi fdtosi fstoui fdtoui fmovd fmovs fmts
fmfs fmtd fmfd idly rolc rotlc sxtrb0 sxtrb1 sxtrb2 movtf addc64 subc64 or64
xor64
""".split()
FPU_FO = set("""fabss fnegs fsqrts frecips fadds fsubs fmacs fmscs fmuls fdivs
fnmacs fnmscs fnmuls fabsd fnegd fsqrtd frecipd faddd fsubd fmacd fmscd fmuld
fdivd fnmacd fnmscd fnmuld fabsm fnegm faddm fsubm fmacm fmscm fmulm fnmacm
fnmscm fnmulm fstod fdtos fsitos fsitod fuitos fuitod fstosi fdtosi fstoui
fdtoui fmovd fmovs fcmphsd fcmpltd fcmpned fcmpuod fcmphss fcmplts fcmpnes
fcmpuos fcmpzhsd fcmpzltd fcmpzned fcmpzuod fcmpzhss fcmpzlts fcmpznes
fcmpzuos""".split())
for _n in _V1_ALL:
    if _n not in ORACLE:
        if _n in FPU_FO:
            ref = TC + ' v1_work_fpu_fo: lrw rT, insn; cpwir rT (no C)'
        elif _n in ('ldex', 'ldex.w', 'ldwex', 'stex', 'stex.w', 'stwex'):
            ref = OPC + ' CSKY_ISA_MP only; ' + QT + ' decodes 0x4xxx as illegal'
        elif _n in ('or64', 'xor64'):
            ref = TC + ' macro: or/or, xor/xor (no C)'
        else:
            ref = QT + ': no cpu_c access'
        ORACLE[_n] = (0, 0, '', ref)

CALL_MNEMS = {m for m, v in ORACLE.items() if v[2] == 'call'}
BRANCH_PIC = {m for m, v in ORACLE.items() if v[2] == 'piclong'}


def cc_effect(mn, ops):
    """Return (writes, reads) for one instruction."""
    ent = ORACLE.get(mn)
    if ent is None:
        return None
    w, r, _, _ = ent
    if w == 'psr' or r == 'psr':
        # mtcr rx, psr / mfcr rx, psr
        cr = ops[-1].strip().lower() if ops else ''
        is_psr = cr in ('psr', 'cr0', 'cr<0, 0>', '%psr')
        return (1 if (w == 'psr' and is_psr) else (w if w != 'psr' else 0),
                1 if (r == 'psr' and is_psr) else (r if r != 'psr' else 0))
    return w, r


# ---------------------------------------------------------------------------
# .md reader: tokens, s-expressions
# ---------------------------------------------------------------------------

class Leaf:
    __slots__ = ('kind', 'val', 'file', 'line')

    def __init__(self, kind, val, file, line):
        self.kind, self.val, self.file, self.line = kind, val, file, line

    def __repr__(self):
        return '%s:%r' % (self.kind, self.val)


class Node:
    __slots__ = ('kind', 'items', 'file', 'line', 'end')

    def __init__(self, kind, file, line):
        self.kind, self.items, self.file, self.line = kind, [], file, line
        self.end = line

    def head(self):
        if self.kind == 'list' and self.items and isinstance(self.items[0], Leaf) \
                and self.items[0].kind == 'atom':
            return self.items[0].val
        return None

    def code(self):
        h = self.head()
        return h.split(':')[0] if h else None


class MdError(Exception):
    pass


def skip_c_quoted(text, i):
    q = text[i]
    i += 1
    n = len(text)
    while i < n and text[i] != q:
        i += 2 if text[i] == '\\' else 1
    return i + 1


def read_md_string(text, i, line):
    """Read an md string starting at text[i] == '"' with read-md.cc's escape
    rules: \\<newline> vanishes, \\\\ \\" \\' give the character, \\; gives the
    four characters \\n\\t, other escapes are kept for the C compiler."""
    i += 1
    out = []
    n = len(text)
    while i < n:
        c = text[i]
        if c == '\\' and i + 1 < n:
            d = text[i + 1]
            if d == '\n':
                line += 1
            elif d in '\\"\'':
                out.append(d)
            elif d == ';':
                out.append('\\n\\t')
            else:
                out.append('\\' + d)
            i += 2
            continue
        if c == '"':
            return ''.join(out), i + 1, line
        if c == '\n':
            line += 1
        out.append(c)
        i += 1
    raise MdError('unterminated string')


def read_brace(text, i, line):
    depth = 0
    start = i
    n = len(text)
    while i < n:
        c = text[i]
        if c in '"\'':
            j = skip_c_quoted(text, i)
            line += text.count('\n', i, j)
            i = j
            continue
        if text.startswith('/*', i):
            j = text.find('*/', i + 2)
            j = n if j < 0 else j + 2
            line += text.count('\n', i, j)
            i = j
            continue
        if text.startswith('//', i):
            j = text.find('\n', i)
            i = n if j < 0 else j
            continue
        if c == '\n':
            line += 1
        elif c == '{':
            depth += 1
        elif c == '}':
            depth -= 1
            if depth == 0:
                return text[start + 1:i], i + 1, line
        i += 1
    raise MdError('unterminated { } block')


def tokenize_md(text, fname):
    toks, comments = [], []
    i, n, line = 0, len(text), 1
    while i < n:
        c = text[i]
        if c == '\n':
            line += 1
            i += 1
        elif c in ' \t\r\f\v':
            i += 1
        elif c == ';':
            j = text.find('\n', i)
            j = n if j < 0 else j
            comments.append((line, text[i:j]))
            i = j
        elif c in '()[]':
            toks.append(Leaf(c, c, fname, line))
            i += 1
        elif c == '"':
            l0 = line
            s, i, line = read_md_string(text, i, line)
            toks.append(Leaf('str', s, fname, l0))
        elif c == '{':
            l0 = line
            s, i, line = read_brace(text, i, line)
            toks.append(Leaf('brace', s, fname, l0))
        else:
            j = i
            while j < n and text[j] not in ' \t\r\n\f\v()[]";{':
                j += 1
            toks.append(Leaf('atom', text[i:j], fname, line))
            i = j
    return toks, comments


def parse_md_text(text, fname):
    toks, comments = tokenize_md(text, fname)
    top, stack = [], []
    for t in toks:
        if t.kind in '([':
            stack.append(Node('list' if t.kind == '(' else 'vec', fname, t.line))
        elif t.kind in ')]':
            if not stack:
                raise MdError('%s:%d: unbalanced %s' % (fname, t.line, t.kind))
            nd = stack.pop()
            if (nd.kind == 'list') != (t.kind == ')'):
                raise MdError('%s:%d: mismatched %s (opened at line %d)'
                              % (fname, t.line, t.kind, nd.line))
            nd.end = t.line
            (stack[-1].items if stack else top).append(nd)
        else:
            (stack[-1].items if stack else top).append(t)
    if stack:
        raise MdError('%s:%d: unclosed form' % (fname, stack[-1].line))
    return top, comments


def load_md_tree(main):
    """Parse MAIN and everything it includes.  Returns (forms, comments)."""
    forms, comments, seen = [], {}, set()

    def load(path):
        path = os.path.normpath(path)
        if path in seen:
            return
        seen.add(path)
        with open(path, encoding='utf-8', errors='replace') as f:
            text = f.read()
        top, com = parse_md_text(text, os.path.basename(path))
        comments[os.path.basename(path)] = com
        for nd in top:
            if isinstance(nd, Node) and nd.head() == 'include':
                inc = nd.items[1].val
                load(os.path.join(os.path.dirname(path), inc))
            else:
                forms.append(nd)

    load(main)
    return forms, comments, sorted(seen)


# ---------------------------------------------------------------------------
# Target header (.h) facts: register classes, names, ABI register sets
# ---------------------------------------------------------------------------

def c_strip_comments(text):
    out, i, n = [], 0, len(text)
    while i < n:
        if text.startswith('/*', i):
            j = text.find('*/', i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r'[^\n]', ' ', text[i:j]))
            i = j
        elif text.startswith('//', i):
            j = text.find('\n', i)
            j = n if j < 0 else j
            out.append(' ' * (j - i))
            i = j
        elif text[i] in '"\'':
            j = skip_c_quoted(text, i)
            out.append(text[i:j])
            i = j
        else:
            out.append(text[i])
            i += 1
    return ''.join(out)


def c_macros(text):
    """name -> body of every #define (continuation lines joined)."""
    text = c_strip_comments(text)
    macros = {}
    lines = text.split('\n')
    i = 0
    while i < len(lines):
        m = re.match(r'\s*#\s*define\s+(\w+)(\([^)]*\))?(.*)', lines[i])
        if m:
            body = m.group(3)
            while body.rstrip().endswith('\\') and i + 1 < len(lines):
                body = body.rstrip()[:-1] + ' ' + lines[i + 1]
                i += 1
            macros[m.group(1)] = body.strip()
        i += 1
    return macros


class Target:
    def __init__(self):
        self.reg_names = {}         # regno -> name
        self.reg_by_name = {}       # name -> regno
        self.class_regs = {}        # class name -> set of regnos
        self.call_used = set()
        self.fixed = set()
        self.cc_regno = 33
        self.consts = {}


def load_target_header(paths, tgt):
    for p in paths:
        with open(p, encoding='utf-8', errors='replace') as f:
            mac = c_macros(f.read())
        if 'REGISTER_NAMES' in mac:
            names = re.findall(r'"([^"]*)"', mac['REGISTER_NAMES'])
            for i, nm in enumerate(names):
                tgt.reg_names[i] = nm
                tgt.reg_by_name.setdefault(nm, i)
        if 'ADDITIONAL_REGISTER_NAMES' in mac:
            for nm, num in re.findall(r'\{\s*"([^"]+)"\s*,\s*(\d+)\s*\}',
                                      mac['ADDITIONAL_REGISTER_NAMES']):
                tgt.reg_by_name.setdefault(nm, int(num))
        for key, dst in (('CALL_USED_REGISTERS', tgt.call_used),
                         ('FIXED_REGISTERS', tgt.fixed)):
            if key in mac:
                vals = re.findall(r'\b([01])\b', mac[key])
                for i, v in enumerate(vals):
                    if v == '1':
                        dst.add(i)
        if 'REG_CLASS_CONTENTS' in mac:
            text = open(p, encoding='utf-8', errors='replace').read()
            m = re.search(r'enum\s+reg_class\s*\{([^}]*)\}', c_strip_comments(text))
            if m:
                classes = [c.strip() for c in m.group(1).split(',') if c.strip()]
                rows = re.findall(r'\{\s*(0x[0-9a-fA-F]+(?:\s*,\s*0x[0-9a-fA-F]+)*)\s*\}',
                                  mac['REG_CLASS_CONTENTS'])
                for cname, row in zip(classes, rows):
                    words = [int(w, 16) for w in re.split(r'\s*,\s*', row)]
                    regs = set()
                    for wi, w in enumerate(words):
                        for b in range(32):
                            if w >> b & 1:
                                regs.add(wi * 32 + b)
                    tgt.class_regs[cname] = regs
        for k, v in mac.items():
            if re.fullmatch(r'-?\d+', v.split('/*')[0].strip() or 'x'):
                tgt.consts.setdefault(k, int(v.split('/*')[0].strip()))


def regname(tgt, r):
    if r is None:
        return '?'
    nm = tgt.reg_names.get(r)
    if r == tgt.cc_regno:
        return 'c(%d)' % r
    if nm in (None, '') or nm == 'sp':
        return 'r%d' % r if r < 32 else (nm or 'reg%d' % r)
    return nm


def fmt_regs(tgt, regs):
    """Register list with runs of same-prefix names compressed (fr0-fr31)."""
    if not regs:
        return 'none'
    names = [regname(tgt, r) for r in sorted(regs)]
    out, run = [], []

    def split(nm):
        m = re.fullmatch(r'([a-z]+)(\d+)', nm)
        return (m.group(1), int(m.group(2))) if m else (None, None)

    def flush():
        if len(run) >= 3:
            out.append('%s-%s' % (run[0], run[-1]))
        else:
            out.extend(run)

    for nm in names:
        if run:
            p0, n0 = split(run[-1])
            p1, n1 = split(nm)
            if p0 is not None and p0 == p1 and n1 == n0 + 1:
                run.append(nm)
                continue
            flush()
        run = [nm]
    flush()
    return ', '.join(out)


# ---------------------------------------------------------------------------
# Constraints
# ---------------------------------------------------------------------------

BUILTIN_REG_CONSTRAINTS = {'r': 'GENERAL_REGS', 'g': 'GENERAL_REGS'}
MODIFIERS = set('=+&%?!*#^$ \t')


class Constraints:
    def __init__(self, forms, tgt):
        self.reg = dict(BUILTIN_REG_CONSTRAINTS)
        self.names = set('rgmionpsEFVXI<>')
        for f in forms:
            if not isinstance(f, Node):
                continue
            h = f.head()
            if h in ('define_register_constraint', 'define_constraint',
                     'define_memory_constraint', 'define_address_constraint',
                     'define_special_memory_constraint',
                     'define_relaxed_memory_constraint'):
                nm = f.items[1].val
                self.names.add(nm)
                if h == 'define_register_constraint':
                    self.reg[nm] = f.items[2].val
        self.tgt = tgt

    def alt_classes(self, s):
        """List (per alternative) of the register classes a constraint
        string allows."""
        res = []
        for alt in s.split(','):
            cls, i = [], 0
            while i < len(alt):
                c = alt[i]
                if c in MODIFIERS or c.isdigit():
                    i += 1
                    continue
                best = None
                for nm in self.names:
                    if alt.startswith(nm, i) and (best is None or len(nm) > len(best)):
                        best = nm
                if best is None:
                    best = c
                if best in self.reg:
                    cls.append(self.reg[best])
                i += len(best)
            res.append(cls)
        return res

    def cc_alts(self, s):
        """Alternative indexes whose constraint allows the CC register."""
        cc = self.tgt.cc_regno
        out = []
        for k, cls in enumerate(self.alt_classes(s)):
            if any(cc in self.tgt.class_regs.get(c, set()) for c in cls):
                out.append(k)
        return out

    def n_alts(self, s):
        return len(s.split(',')) if s else 1


# ---------------------------------------------------------------------------
# RTL analysis
# ---------------------------------------------------------------------------

class RtlInfo:
    def __init__(self):
        self.sets_cc = False          # (set (reg:CC 33) ...)
        self.sets_cc_alts = []        # via an operand whose constraint allows CC
        self.clob_cc = False
        self.clob_cc_alts = []
        self.ref_cc = False           # CC read as (reg 33) / (use (reg 33))
        self.ref_cc_alts = []         # operand constraint allowing CC (input)
        self.sets = set()             # hard regs set
        self.clobbers = set()         # hard regs clobbered
        self.uses = set()             # hard regs referenced
        self.scratches = []           # (operand number, constraint)
        self.is_call = False
        self.has_return = False
        self.n_alts = 1
        self.unresolved = []

    def declares(self):
        return self.sets | self.clobbers


def resolve_regno(leaf, consts):
    if not isinstance(leaf, Leaf):
        return None
    v = leaf.val
    if re.fullmatch(r'-?\d+', v):
        return int(v)
    return consts.get(v)


def analyze_rtl(vec, consts, cons, tgt):
    info = RtlInfo()
    cc = tgt.cc_regno

    def operand_constraint(nd):
        code = nd.code()
        if code == 'match_operand' and len(nd.items) > 3 and \
                isinstance(nd.items[3], Leaf) and nd.items[3].kind == 'str':
            return nd.items[3].val
        if code == 'match_scratch' and len(nd.items) > 2 and \
                isinstance(nd.items[2], Leaf) and nd.items[2].kind == 'str':
            return nd.items[2].val
        return None

    def visit(x, role):
        if isinstance(x, Leaf):
            return
        if x.kind == 'vec':
            for it in x.items:
                visit(it, role)
            return
        code = x.code()
        args = x.items[1:]
        if code == 'set' and len(args) >= 2:
            visit(args[0], 'dest')
            visit(args[1], 'src')
            return
        if code == 'clobber' and args:
            visit(args[0], 'clobber')
            return
        if code == 'use' and args:
            visit(args[0], 'use')
            return
        if code == 'reg' and args:
            r = resolve_regno(args[0], consts)
            if r is None:
                info.unresolved.append(args[0].val if isinstance(args[0], Leaf) else '?')
                return
            if role == 'dest':
                info.sets.add(r)
                if r == cc:
                    info.sets_cc = True
            elif role == 'clobber':
                info.clobbers.add(r)
                if r == cc:
                    info.clob_cc = True
            else:
                info.uses.add(r)
                if r == cc:
                    info.ref_cc = True
            return
        if code in ('match_operand', 'match_scratch'):
            s = operand_constraint(x)
            if s:
                info.n_alts = max(info.n_alts, cons.n_alts(s))
                alts = cons.cc_alts(s)
                if alts:
                    if role == 'dest' and s.lstrip().startswith('+'):
                        info.sets_cc_alts += alts
                        info.ref_cc_alts += alts
                    elif role == 'dest':
                        info.sets_cc_alts += alts
                    elif role == 'clobber':
                        info.clob_cc_alts += alts
                    else:
                        info.ref_cc_alts += alts
            if code == 'match_scratch' and role == 'clobber':
                num = x.items[1].val if len(x.items) > 1 else '?'
                info.scratches.append((num, s or ''))
            return
        if code in ('call',):
            info.is_call = True
        if code in ('return', 'simple_return'):
            info.has_return = True
        if code in ('subreg', 'strict_low_part', 'zero_extract',
                    'sign_extract') and role == 'dest':
            visit(args[0], 'dest')
            for a in args[1:]:
                visit(a, 'src')
            return
        if code == 'mem' and role in ('dest', 'clobber'):
            for a in args:
                visit(a, 'src')
            return
        if code in ('parallel', 'match_parallel', 'match_par_dup'):
            for a in args:
                visit(a, role)
            return
        sub = 'src' if role in ('dest', 'clobber') else role
        for a in args:
            visit(a, sub)

    visit(vec, 'top')
    return info


# ---------------------------------------------------------------------------
# C code: functions of the backend .cc, string literals, calls
# ---------------------------------------------------------------------------

def blank_c(text):
    """Return (blanked, literals): comments and literal contents replaced by
    spaces (same length), literals = [(start, end, raw_content)]."""
    out, lits = [], []
    i, n = 0, len(text)
    while i < n:
        if text.startswith('/*', i):
            j = text.find('*/', i + 2)
            j = n if j < 0 else j + 2
            out.append(re.sub(r'[^\n]', ' ', text[i:j]))
            i = j
        elif text.startswith('//', i):
            j = text.find('\n', i)
            j = n if j < 0 else j
            out.append(' ' * (j - i))
            i = j
        elif text[i] == '"':
            j = skip_c_quoted(text, i)
            lits.append((i, j, text[i + 1:j - 1]))
            out.append('"' + ' ' * (j - i - 2) + '"')
            i = j
        elif text[i] == "'":
            j = skip_c_quoted(text, i)
            out.append(' ' * (j - i))
            i = j
        else:
            out.append(text[i])
            i += 1
    return ''.join(out), lits


def c_unescape(s):
    out, i = [], 0
    while i < len(s):
        c = s[i]
        if c == '\\' and i + 1 < len(s):
            d = s[i + 1]
            out.append({'n': '\n', 't': '\t', '"': '"', '\\': '\\', "'": "'",
                        'r': '', 'f': '', 'v': '', 'a': '', 'b': ''}.get(d, d))
            i += 2
        else:
            out.append(c)
            i += 1
    return ''.join(out)


C_KEYWORDS = set('if for while switch return sizeof case do else'.split())


class CFunc:
    def __init__(self, name, file, line, body, body_line):
        self.name, self.file, self.line = name, file, line
        self.body, self.body_line = body, body_line


def load_c_functions(paths):
    funcs = {}
    for p in paths:
        with open(p, encoding='utf-8', errors='replace') as f:
            text = f.read()
        blanked, _ = blank_c(text)
        for m in re.finditer(r'^([A-Za-z_]\w*)\s*\(', blanked, re.M):
            name = m.group(1)
            if name in C_KEYWORDS:
                continue
            # parameter list end
            depth, i = 0, m.end() - 1
            while i < len(blanked):
                if blanked[i] == '(':
                    depth += 1
                elif blanked[i] == ')':
                    depth -= 1
                    if depth == 0:
                        break
                i += 1
            mm = re.compile(r'\s*\{').match(blanked, i + 1)
            if not mm:
                continue
            b0 = mm.end() - 1
            depth, j = 0, b0
            while j < len(blanked):
                if blanked[j] == '{':
                    depth += 1
                elif blanked[j] == '}':
                    depth -= 1
                    if depth == 0:
                        break
                j += 1
            line = text.count('\n', 0, m.start()) + 1
            funcs.setdefault(name, CFunc(name, os.path.basename(p), line,
                                         text[b0:j + 1],
                                         text.count('\n', 0, b0) + 1))
    return funcs


class Frag:
    """One string of assembly a pattern can emit."""

    def __init__(self, text, alt, origin, file, line, guard=''):
        self.text, self.alt, self.origin = text, alt, origin
        self.file, self.line, self.guard = file, line, guard


def literal_is_asm(s):
    t = s.strip()
    if not t:
        return False
    first = re.match(r'[A-Za-z_.][\w.]*', t)
    if first and first.group(0).lower() in ORACLE:
        return True
    return '\t' in s or '%' in s or t.startswith('.')


def frags_from_c(code, file, line0, alt0, origin, cfuncs, visited, depth):
    """String literals of C template code and, recursively, of the backend
    functions it calls."""
    out = []
    blanked, lits = blank_c(code)
    sw = [m.start() for m in re.finditer(r'switch\s*\(\s*which_alternative\s*\)', blanked)]
    cases = [(m.start(), m.group(1)) for m in re.finditer(r'\b(?:case\s+(\d+)|default)\s*:', blanked)]

    def alt_at(pos):
        if alt0 is not None or not sw or pos < sw[0]:
            return alt0
        a = None
        for p, v in cases:
            if p < pos:
                a = int(v) if v is not None else 'default'
        return a

    # merge adjacent literals ("abc" "def")
    merged = []
    for st, en, raw in lits:
        if merged and blanked[merged[-1][1]:st].strip() == '':
            merged[-1] = (merged[-1][0], en, merged[-1][2] + raw)
        else:
            merged.append((st, en, raw))
    for st, en, raw in merged:
        s = c_unescape(raw)
        if not literal_is_asm(s):
            continue
        # a literal whose statement is followed by gcc_unreachable () is a
        # diagnostic placeholder, not output
        k1 = blanked.find(';', en)
        k2 = blanked.find(';', k1 + 1) if k1 >= 0 else -1
        if k1 >= 0 and re.search(r'\b(gcc_unreachable|abort|gcc_assert)\s*\(',
                                 blanked[k1:k2 if k2 > 0 else None]):
            continue
        # guard: text since the previous statement boundary
        k = max(blanked.rfind(';', 0, st), blanked.rfind('{', 0, st),
                blanked.rfind('}', 0, st))
        guard = ' '.join(blanked[k + 1:st].split())
        out.append(Frag(s, alt_at(st), origin, file,
                        line0 + code.count('\n', 0, st), guard))
    if depth >= 6:
        return out
    for m in re.finditer(r'\b([A-Za-z_]\w*)\s*\(', blanked):
        nm = m.group(1)
        if nm in cfuncs and nm not in visited:
            fn = cfuncs[nm]
            out += frags_from_c(fn.body, fn.file, fn.body_line, alt_at(m.start()),
                                'fn ' + nm + '()', cfuncs, visited | {nm},
                                depth + 1)
    return out


def callees_in_c(code, cfuncs):
    blanked, _ = blank_c(code)
    return sorted({m.group(1) for m in re.finditer(r'\b([A-Za-z_]\w*)\s*\(', blanked)
                   if m.group(1) in cfuncs})


# ---------------------------------------------------------------------------
# Assembly text -> instructions
# ---------------------------------------------------------------------------

LABEL_RE = re.compile(r'^\s*(?:[A-Za-z_.$][\w.$]*|\d+|%[\w%]+)\s*:(?!:)')


def split_ops(s):
    ops, depth, cur = [], 0, []
    for c in s:
        if c in '([':
            depth += 1
        elif c in ')]':
            depth -= 1
        if c == ',' and depth == 0:
            ops.append(''.join(cur).strip())
            cur = []
        else:
            cur.append(c)
    if ''.join(cur).strip():
        ops.append(''.join(cur).strip())
    return ops


def parse_insns(text):
    """-> list of (mnemonic, [operands], raw) ; directives/placeholders are
    returned with mnemonic '' / '%'."""
    res = []
    for raw in re.split(r'[\n;]', text):
        s = raw.split('//')[0].strip()
        while True:
            m = LABEL_RE.match(s)
            if not m:
                break
            s = s[m.end():].strip()
        if not s:
            continue
        if s.startswith('.'):
            res.append(('', [], s))
            continue
        if s.startswith('%'):
            res.append(('%', [], s))
            continue
        m = re.match(r'([A-Za-z_][\w.]*)\s*(.*)', s)
        if not m:
            res.append(('?', [], s))
            continue
        res.append((m.group(1).lower(), split_ops(m.group(2)), s))
    return res


def dedupe(frags):
    seen, out = set(), []
    for fr in frags:
        key = (fr.file, fr.line, fr.text, fr.alt)
        if key not in seen:
            seen.add(key)
            out.append(fr)
    return out


def template_frags(tleaf, cfuncs):
    frags, kind, callees = _template_frags(tleaf, cfuncs)
    return dedupe(frags), kind, callees


def _template_frags(tleaf, cfuncs):
    """Assembly fragments of an output template leaf (str or brace)."""
    if tleaf is None:
        return [], 'none', []
    if tleaf.kind == 'brace':
        code = tleaf.val
        return (frags_from_c(code, tleaf.file, tleaf.line, None, 'template',
                             cfuncs, set(), 0), 'c', callees_in_c(code, cfuncs))
    s = tleaf.val
    st = s.lstrip()
    if st.startswith('*'):
        code = st[1:]
        return (frags_from_c(code, tleaf.file, tleaf.line, None, 'template',
                             cfuncs, set(), 0), 'c', callees_in_c(code, cfuncs))
    if st.startswith('@'):
        out, k = [], 0
        lines = st[1:].split('\n')
        off = 0
        for ln in lines:
            if ln.strip():
                out.append(Frag(c_unescape(ln.strip()), k, 'template',
                                tleaf.file, tleaf.line + off))
                k += 1
            off += 1
        return out, '@', []
    if st == '#':
        return [], 'split', []
    if st == '':
        return [], 'empty', []
    return [Frag(c_unescape(s), None, 'template', tleaf.file, tleaf.line)], 'plain', []


class FragEffect:
    def __init__(self):
        self.writes = []       # mnemonics writing C
        self.ext_reads = []    # mnemonics reading C before any write
        self.r1 = []           # (mnemonic, why)
        self.pic_r1 = []
        self.calls = []        # (mnemonic, ops, raw, frag)
        self.unknown = []


def frag_effect(fr):
    eff = FragEffect()
    wrote = False
    insns = parse_insns(fr.text)
    for mn, ops, raw in insns:
        if mn in ('', '%'):
            continue
        ce = cc_effect(mn, ops)
        if ce is None:
            eff.unknown.append(raw)
            continue
        w, r = ce
        if r and not wrote:
            eff.ext_reads.append(mn)
        if w:
            eff.writes.append(mn)
            wrote = True
        flags = ORACLE[mn][2]
        if flags == 'r1':
            eff.r1.append((mn, 'expands through r1'))
        elif flags == 'r1src':
            src = ops[-1].strip().lower() if ops else ''
            if src != 'r1':
                eff.r1.append((mn, 'gas inserts "mov r1, %s"' % (ops[-1] if ops else '?')))
        elif flags == 'piclong':
            eff.pic_r1.append(mn)
        if flags in ('call', 'trap'):
            eff.calls.append((mn, ops, raw, insns))
    return eff


# ---------------------------------------------------------------------------
# Helper assembly sources (--helper-src): what does each function write?
# ---------------------------------------------------------------------------

NO_DEST = set("""st st.w stw st.b stb st.h sth stm stq cmphs cmplt cmpne cmpnei
cmplti cmplei tst tstnbz btsti tstne tstlt tstle mtsti setc clrc bt bf br jbt
jbf jbr jmp jmpi rts rte rfe rfi sync bkpt nop idly idly4 wait doze stop mtcr
cpwgr cpwcr cpwir cpwsr cprc mvtc psrset psrclr cpseti fmts fmtd""".split())
HI_LO = {m for m, v in ORACLE.items() if v[2] == 'hilo'}


class HelperFunc:
    def __init__(self, name, file, line):
        self.names = [name]
        self.file, self.line = file, line
        self.insns = []        # (line, mn, ops, raw)

    def analyze(self, tgt):
        regs = tgt.reg_by_name
        hi, lo = regs.get('hi'), regs.get('lo')

        def r(o):
            o = o.strip().lower()
            return regs.get(o)

        self.writes, self.writes_c, self.reads_c = set(), [], []
        self.saved, self.restored, self.calls, self.notes = set(), set(), [], []
        for ln, mn, ops, raw in self.insns:
            ce = cc_effect(mn, ops)
            if ce:
                if ce[0]:
                    self.writes_c.append((ln, mn))
                if ce[1]:
                    self.reads_c.append((ln, mn))
            if mn in NO_DEST:
                if mn in ('st', 'st.w', 'stw') and ops and r(ops[0]) is not None:
                    self.saved.add(r(ops[0]))
                if mn in ('stm',) and ops:
                    self.saved |= reg_range(ops[0], regs)
                if mn in BRANCH_PIC:
                    self.notes.append('%s:%d %s: clobbers r1 if relaxed to the '
                                      'long form under -pic' % (self.file, ln, mn))
                continue
            if mn in ('ldm', 'ldq'):
                rr = reg_range(ops[0], regs) if mn == 'ldm' and ops else {4, 5, 6, 7}
                self.writes |= rr
                self.restored |= rr
            elif mn.startswith('xtrb') or mn.startswith('sxtrb'):
                self.writes.add(1)
                if ops and r(ops[0]) is not None:
                    self.writes.add(r(ops[0]))
            elif mn in ('divs', 'divu'):
                if ops and r(ops[0]) is not None:
                    self.writes.add(r(ops[0]))
                if len(ops) > 1 and r(ops[-1]) != 1:
                    self.writes.add(1)
            elif mn in CALL_MNEMS:
                self.writes.add(15)
                if ops:
                    self.calls.append((ln, mn, ops[0]))
            elif mn == 'trap':
                n = ops[0].strip() if ops else '?'
                if n == '3':
                    self.writes.add(regs.get('a0', 2))
                    self.notes.append('%s:%d trap 3: Linux csky_get_tls writes '
                                      'a0 only; rte restores PSR (C) from EPSR'
                                      % (self.file, ln))
                else:
                    self.notes.append('%s:%d trap %s: effect defined by the '
                                      'kernel handler - not modelled'
                                      % (self.file, ln, n))
            elif mn in HI_LO:
                if mn == 'mthi' and hi is not None:
                    self.writes.add(hi)
                elif mn == 'mtlo' and lo is not None:
                    self.writes.add(lo)
                else:
                    self.writes |= {x for x in (hi, lo) if x is not None}
            elif mn in FPU_FO:
                if ops and r(ops[-1]) is not None:
                    self.writes.add(r(ops[-1]))
            elif mn in ('fmfd', 'addc64', 'subc64', 'or64', 'xor64'):
                if ops and r(ops[0]) is not None:
                    self.writes |= {r(ops[0]), r(ops[0]) + 1}
            elif ops:
                d = r(ops[0])
                if d is not None:
                    self.writes.add(d)
                    if mn in ('ld', 'ld.w', 'ldw'):
                        self.restored.add(d)
                elif mn not in ORACLE:
                    self.notes.append('%s:%d unknown instruction %r'
                                      % (self.file, ln, raw))


def reg_range(s, regs):
    m = re.match(r'\s*(\w+)\s*-\s*(\w+)', s)
    if not m:
        r = regs.get(s.strip().lower())
        return {r} if r is not None else set()
    a, b = regs.get(m.group(1).lower()), regs.get(m.group(2).lower())
    if a is None or b is None:
        return set()
    return set(range(a, b + 1))


def preprocess_asm(text, defines):
    """Strip comments, evaluate simple #if/#ifdef (unknown conditions keep
    both branches), expand gas .macro definitions."""
    text = re.sub(r'/\*.*?\*/', lambda m: '\n' * m.group(0).count('\n'), text,
                  flags=re.S)
    out = []
    stack = []   # (parent_active, branch_active, known)
    active = True
    for ln, line in enumerate(text.split('\n'), 1):
        s = line.strip()
        m = re.match(r'#\s*(ifdef|ifndef|if|elif|else|endif)\b(.*)', s)
        if m:
            kw, arg = m.group(1), m.group(2).strip()
            if kw in ('ifdef', 'ifndef', 'if'):
                known, val = True, True
                # libgcc assembles lib1 once per routine with -DL_<routine>
                isdef = (lambda nm: nm in defines or nm.startswith('L_'))
                if kw == 'ifdef':
                    val = isdef(arg)
                elif kw == 'ifndef':
                    val = not isdef(arg)
                else:
                    mm = re.fullmatch(r'(!?)\s*(?:defined\s*\(?\s*(\w+)\s*\)?|(\w+))', arg)
                    if mm:
                        nm = mm.group(2) or mm.group(3)
                        val = isdef(nm) != bool(mm.group(1))
                    else:
                        known = False
                stack.append((active, val, known))
                active = active and (val or not known)
            elif kw == 'elif':
                if stack:
                    pa, val, known = stack[-1]
                    stack[-1] = (pa, True, False)
                    active = pa
            elif kw == 'else':
                if stack:
                    pa, val, known = stack[-1]
                    active = pa and ((not val) or not known)
            elif kw == 'endif':
                if stack:
                    active = stack.pop()[0]
            out.append((ln, ''))
            continue
        if s.startswith('#'):
            out.append((ln, ''))
            continue
        out.append((ln, line if active else ''))
    # gas macros
    macros, res, cur = {}, [], None
    for ln, line in out:
        s = line.split('//')[0].strip()
        m = re.match(r'\.macro\s+(\w+)\s*(.*)', s)
        if m:
            cur = (m.group(1), [a.strip().split('=')[0] for a in
                                re.split(r'[,\s]+', m.group(2)) if a.strip()], [])
            continue
        if cur is not None:
            if s.startswith('.endm'):
                macros[cur[0]] = (cur[1], cur[2])
                cur = None
            else:
                cur[2].append(s)
            continue
        res.append((ln, s))
    final = []

    def expand(ln, s, depth):
        m = re.match(r'(\w+)\b\s*(.*)', s)
        if m and m.group(1) in macros and depth < 8:
            params, body = macros[m.group(1)]
            args = [a.strip() for a in re.split(r',|\s+', m.group(2)) if a.strip()]
            for b in body:
                for p, a in zip(params, args):
                    b = b.replace('\\' + p, a)
                expand(ln, b, depth + 1)
        else:
            final.append((ln, s))

    for ln, s in res:
        expand(ln, s, 0)
    return final


def load_helpers(paths, defines, tgt):
    funcs = {}
    order = []
    for p in paths:
        with open(p, encoding='utf-8', errors='replace') as f:
            lines = preprocess_asm(f.read(), defines)
        fname = os.path.basename(p)
        cur = None
        for ln, s in lines:
            if not s:
                continue
            s = re.sub(r'\bSYM\s*\(\s*(\w+)\s*\)', r'__\1', s)
            m = re.match(r'(?:ENTRY|FUNC_START)\s*\(?\s*(\w+)\s*\)?', s)
            if m:
                s = m.group(1) + ':'
            if re.match(r'(?:END|FUNC_END)\b', s):
                cur = None
                continue
            m = re.match(r'([A-Za-z_][\w$]*)\s*:(.*)', s)
            if m and not m.group(1).startswith('.L'):
                nm = m.group(1)
                if cur is not None and not cur.insns:
                    cur.names.append(nm)
                else:
                    cur = HelperFunc(nm, fname, ln)
                    order.append(cur)
                funcs.setdefault(nm, []).append(cur)
                s = m.group(2).strip()
                if not s:
                    continue
            if re.match(r'[A-Z_][A-Z0-9_]*\s*\(', s):
                continue        # leftover cpp macro call such as TYPE (x)
            for mn, ops, raw in parse_insns(s):
                if mn in ('', '%', '?') or cur is None:
                    continue
                cur.insns.append((ln, mn, ops, raw))
    for h in order:
        h.analyze(tgt)
    return funcs, order


# ---------------------------------------------------------------------------
# Patterns
# ---------------------------------------------------------------------------

class Pattern:
    def __init__(self, kind, node):
        self.kind, self.node = kind, node
        self.name = ''
        self.rtl = self.cond = self.tmpl = None
        self.attrs = {}
        self.file, self.line, self.end = node.file, node.line, node.end

    def label(self):
        nm = self.name if self.name else '<unnamed>'
        return '%s %s' % (self.kind, nm)

    def where(self):
        return '%s:%d' % (self.file, self.line)


def collect_patterns(forms):
    pats, consts = [], {}
    for f in forms:
        if not isinstance(f, Node):
            continue
        h = f.head()
        if h == 'define_constants':
            for c in f.items[1].items:
                if isinstance(c, Node) and len(c.items) >= 2:
                    v = c.items[1].val
                    if re.fullmatch(r'-?\d+', v):
                        consts[c.items[0].val] = int(v)
            continue
        if h not in ('define_insn', 'define_insn_and_split', 'define_expand',
                     'define_split', 'define_peephole2', 'define_peephole',
                     'define_insn_and_rewrite'):
            continue
        p = Pattern(h, f)
        it = f.items[1:]
        try:
            if h in ('define_insn', 'define_insn_and_split', 'define_insn_and_rewrite'):
                p.name = it[0].val
                p.rtl, p.cond, p.tmpl = it[1], it[2].val, it[3]
                if h == 'define_insn_and_split':
                    p.split_cond, p.split_rtl, p.prep = it[4].val, it[5], it[6]
                rest = it[4:] if h == 'define_insn' else it[7:]
                for a in rest:
                    if isinstance(a, Node) and a.kind == 'vec':
                        for sa in a.items:
                            if isinstance(sa, Node) and sa.code() == 'set_attr' and \
                                    len(sa.items) >= 3:
                                p.attrs[sa.items[1].val] = sa.items[2].val
            elif h == 'define_expand':
                p.name = it[0].val
                p.rtl, p.cond = it[1], it[2].val
                p.prep = it[3] if len(it) > 3 else None
            elif h in ('define_split', 'define_peephole2'):
                p.rtl, p.cond, p.split_rtl = it[0], it[1].val, it[2]
                p.prep = it[3] if len(it) > 3 else None
            elif h == 'define_peephole':
                p.rtl, p.cond, p.tmpl = it[0], it[1].val, it[2]
        except (IndexError, AttributeError) as e:
            raise MdError('%s: cannot parse %s (%s)' % (p.where(), h, e))
        pats.append(p)
    return pats, consts


def waivers_for(p, comments):
    out = []
    for ln, txt in comments.get(p.file, []):
        m = re.search(r'cc-check:\s*(ok|ignore)\b\s*(.*)', txt)
        if m and p.line - 3 <= ln <= p.end:
            out.append('%s:%d %s' % (p.file, ln, m.group(2).strip() or '(no reason)'))
    return out


def rtl_shape(vec):
    """Coarse shape of a pattern: top-level codes, SET_SRC codes, and the
    resolved hard registers in clobbers; used to link "*" insns to the
    expanders whose template RTL they match."""
    items = vec.items if isinstance(vec, Node) else []
    if len(items) == 1 and isinstance(items[0], Node) and items[0].code() == 'parallel':
        items = items[0].items[1].items if len(items[0].items) > 1 and \
            isinstance(items[0].items[1], Node) else []
    shape = []
    for it in items:
        if not isinstance(it, Node):
            continue
        c = it.code()
        if c == 'set' and len(it.items) > 2 and isinstance(it.items[2], Node):
            src = it.items[2]
            shape.append(('set', src.head() if src.code() not in (
                'match_operand', 'match_operator') else src.code()))
        elif c == 'clobber' and len(it.items) > 1 and isinstance(it.items[1], Node):
            x = it.items[1]
            shape.append(('clobber', x.head(), x.items[1].val if x.code() == 'reg'
                          and len(x.items) > 1 else ''))
        else:
            shape.append((c,))
    return tuple(shape)


def gen_callers(name, cfuncs, pats):
    """Where gen_NAME is called (C files and md C blocks)."""
    if not name or name.startswith('*'):
        return []
    pat = re.compile(r'\bgen_%s\s*\(' % re.escape(name))
    out = []
    for fn in cfuncs.values():
        if pat.search(fn.body):
            out.append('%s() %s:%d' % (fn.name, fn.file, fn.line))
    for q in pats:
        for leaf in (getattr(q, 'prep', None), q.tmpl):
            if isinstance(leaf, Leaf) and pat.search(leaf.val):
                out.append('%s %s' % (q.label(), q.where()))
    return out


# ---------------------------------------------------------------------------
# Main audit
# ---------------------------------------------------------------------------

class Finding:
    def __init__(self, cat, pat, mnems, msg, ctx, waived=None):
        self.cat, self.pat, self.mnems, self.msg = cat, pat, mnems, msg
        self.ctx, self.waived = ctx, waived


def alt_str(alts):
    alts = sorted({a for a in alts if a is not None}, key=str)
    return ','.join(str(a) for a in alts)


def audit(args):
    mddir = args.dir
    tgt = Target()
    hdrs = args.header or sorted(glob.glob(os.path.join(mddir, '*.h')))
    load_target_header(hdrs, tgt)
    main = args.md or None
    if main is None:
        cands = [c for c in ('abiv1_csky.md', 'csky.md')
                 if os.path.exists(os.path.join(mddir, c))]
        main = os.path.join(mddir, cands[0]) if cands else None
    if main:
        forms, comments, mdfiles = load_md_tree(main)
    else:
        forms, comments, mdfiles = [], {}, []
        for f in sorted(glob.glob(os.path.join(mddir, '*.md'))):
            fo, co, _ = load_md_tree(f)
            forms += fo
            comments.update(co)
            mdfiles.append(f)
    pats, consts = collect_patterns(forms)
    consts = dict(tgt.consts, **consts)
    tgt.cc_regno = args.cc_regno if args.cc_regno is not None else \
        consts.get('CC_REGNUM', consts.get('CC_REG', 33))
    cons = Constraints(forms, tgt)
    cfiles = args.c_src or sorted(glob.glob(os.path.join(mddir, '*.cc')) +
                                  glob.glob(os.path.join(mddir, '*.c')))
    cfuncs = load_c_functions(cfiles)
    r1 = 1

    defines = set(args.define or []) | {'__CSKYABIV1__', '__csky__', '__ckcore__',
                                         '__ELF__', '__linux__'}
    hfuncs, horder = load_helpers(args.helper_src or [], defines, tgt) \
        if args.helper_src else ({}, [])

    findings, calls, pic_branches, unknown, infos = [], [], [], [], []
    stats = {}
    for p in pats:
        stats[p.kind] = stats.get(p.kind, 0) + 1
    per_pattern = []

    for p in pats:
        if p.kind not in ('define_insn', 'define_insn_and_split',
                          'define_insn_and_rewrite', 'define_peephole'):
            continue
        info = analyze_rtl(p.rtl, consts, cons, tgt)
        frags, tkind, tcallees = template_frags(p.tmpl, cfuncs)
        wv = waivers_for(p, comments)
        ctx = []
        if 'reload_completed' in (p.cond or ''):
            ctx.append('condition requires reload_completed (post-reload only)')
        if not p.name or p.name.startswith('*'):
            shp = rtl_shape(p.rtl)
            exp = ['%s %s' % (q.label(), q.where()) for q in pats
                   if q.kind == 'define_expand' and shp and rtl_shape(q.rtl) == shp]
            ctx.append('no gen_ function; RTL reaches it through recog%s' % (
                ' - same shape as ' + '; '.join(exp) if exp else
                ' (combine, splitters, peepholes, or another pattern\'s RTL)'))
        else:
            callers = gen_callers(p.name, cfuncs, pats)
            ctx.append('gen_%s used by: %s' % (p.name, '; '.join(callers) if callers
                                               else 'optab / generic code only'))
        if info.unresolved:
            ctx.append('unresolved register numbers: %s' % ', '.join(info.unresolved))
        if tcallees:
            ctx.append('template calls: %s' % ', '.join(tcallees))

        eff_by = [(fr, frag_effect(fr)) for fr in frags]
        w_frags = [(fr, e) for fr, e in eff_by if e.writes]
        r_frags = [(fr, e) for fr, e in eff_by if e.ext_reads]
        any_write = bool(w_frags)
        declares_cc = info.sets_cc or info.clob_cc
        refs_cc = info.sets_cc or info.clob_cc or info.ref_cc

        per_pattern.append((p, info, eff_by, tkind))

        for fr, e in eff_by:
            unknown += ['%s %s (%s:%d, %s): %r' % (p.label(), p.where(), fr.file,
                                                   fr.line, fr.origin, u)
                        for u in e.unknown]

        def describe(lst, attr):
            parts = []
            for fr, e in lst:
                ms = getattr(e, attr)
                a = 'alt %s' % fr.alt if fr.alt is not None else 'all alts'
                src = '' if fr.origin == 'template' else ' via %s' % fr.origin
                parts.append('%s [%s%s, %s:%d]' % ('/'.join(dict.fromkeys(ms)), a, src,
                                                   fr.file, fr.line))
            return '; '.join(parts)

        rtl_decl = 'RTL   : hard regs set %s; clobbered %s%s%s' % (
            fmt_regs(tgt, info.sets), fmt_regs(tgt, info.clobbers),
            '; CC via operand constraint in alt %s' % alt_str(
                info.sets_cc_alts + info.clob_cc_alts + info.ref_cc_alts)
            if (info.sets_cc_alts or info.clob_cc_alts or info.ref_cc_alts) else '',
            '; scratch %s' % ', '.join('op%s "%s"' % s for s in info.scratches)
            if info.scratches else '')

        # (a) writes C, nothing declared
        if w_frags and not declares_cc:
            altctx = list(ctx)
            if info.sets_cc_alts or info.clob_cc_alts:
                altctx.append('CC appears only as an operand constraint (alts %s)'
                              % alt_str(info.sets_cc_alts + info.clob_cc_alts))
            walts = {fr.alt for fr, _ in w_frags}
            allalts = {fr.alt for fr, _ in eff_by}
            if None not in walts and len(walts) < max(info.n_alts, len(allalts)):
                altctx.append('alternative-dependent: only alt %s writes C '
                              '(the RTL, and so the missing clobber, is shared by '
                              'all alternatives)' % alt_str(walts))
            if all(fr.origin != 'template' for fr, _ in w_frags):
                altctx.append('the C-writing text comes only from called output '
                              'functions; check that the path is reachable for '
                              'this pattern')
            findings.append(Finding('a', p, describe(w_frags, 'writes'),
                                    rtl_decl, altctx, wv or None))
        # (d) sets CC, nothing writes C
        if info.sets_cc and not any_write:
            dctx = list(ctx)
            if tkind == 'split':
                dctx.append('template is "#": the split result must set C')
            emitted = sorted({m for fr, _ in eff_by for m, _, _ in parse_insns(fr.text)
                              if m not in ('', '%')})
            findings.append(Finding('d', p, 'template kind %s; emitted: %s' % (
                tkind, ', '.join(emitted) or 'nothing'), rtl_decl, dctx, wv or None))
        # (b) reads C, never mentioned
        if r_frags and not refs_cc:
            real, guarded = [], []
            for fr, e in r_frags:
                g = fr.guard
                if fr.origin != 'template' and re.search(r'\bCC_REG(NUM)?\b', g) \
                        and not info.ref_cc_alts:
                    guarded.append((fr, e))
                else:
                    real.append((fr, e))
            if guarded:
                infos.append('%s %s: %s is emitted by %s only under "%s"; the '
                             'pattern has no operand whose constraint allows CC, '
                             'so the path is unreachable here' % (
                                 p.label(), p.where(),
                                 '/'.join(dict.fromkeys(m for _, e in guarded
                                                        for m in e.ext_reads)),
                                 guarded[0][0].origin, guarded[0][0].guard))
            if real and info.ref_cc_alts:
                # read only through an operand that may be the CC register
                pass
            elif real:
                findings.append(Finding('b', p, describe(real, 'ext_reads'),
                                        rtl_decl, ctx, wv or None))
        # (e) r1
        r1_frags = [(fr, e) for fr, e in eff_by if e.r1]
        if r1_frags and r1 not in info.declares():
            findings.append(Finding('e', p, '; '.join(
                '%s (%s) [alt %s, %s:%d]' % (m, why, fr.alt if fr.alt is not None
                                            else 'all', fr.file, fr.line)
                for fr, e in r1_frags for m, why in e.r1), rtl_decl, ctx, wv or None))
        for fr, e in eff_by:
            if e.pic_r1:
                pic_branches.append((p, fr, e.pic_r1, r1 in info.declares()))
            for mn, ops, raw, insns in e.calls:
                calls.append((p, info, fr, mn, ops, raw, insns))

    cc_cons = {k: v for k, v in cons.reg.items()
               if tgt.cc_regno in tgt.class_regs.get(v, set())}
    return dict(tgt=tgt, pats=pats, stats=stats, findings=findings, calls=calls,
                pic=pic_branches, unknown=unknown, infos=infos, mdfiles=mdfiles,
                cfiles=cfiles, hdrs=hdrs, hfuncs=hfuncs, horder=horder,
                per_pattern=per_pattern, consts=consts, cc_cons=cc_cons)


def call_target(mn, ops, insns):
    if mn == 'trap':
        return 'kernel trap %s' % (ops[0] if ops else '?'), 'trap'
    if not ops:
        return '?', 'unknown'
    t = ops[0].strip()
    if t.startswith('%l') or t.startswith('.L'):
        return t, 'local'
    if re.fullmatch(r'%+(\d+|d)', t):
        # "%0" in a template, "%%%d" in a sprintf format
        return 'the call address operand (%s)' % t, 'operand'
    if re.fullmatch(r'r\d+|a[0-5]|l[0-5]|lr|gb', t):
        for mn2, ops2, _ in insns:
            if mn2 == 'lrw' and ops2 and ops2[0].strip() == t and len(ops2) > 1:
                sym = re.sub(r'@\w+', '', ops2[1]).strip()
                via = re.search(r'@(\w+)', ops2[1])
                return sym + (' (through GOT/%s)' % via.group(1) if via else ''), 'symbol'
        return 'indirect through %s' % t, 'indirect'
    return t, 'symbol'


def report(res, args):
    tgt = res['tgt']
    out = []
    w = out.append
    w('check-cc-clobbers: %s' % args.dir)
    w('  md files : %s' % ', '.join(os.path.basename(f) for f in res['mdfiles']))
    w('  C files  : %s' % (', '.join(os.path.basename(f) for f in res['cfiles']) or 'none'))
    w('  headers  : %s' % (', '.join(os.path.basename(f) for f in res['hdrs']) or 'none'))
    w('  patterns : %s' % ', '.join('%d %s' % (v, k) for k, v in sorted(res['stats'].items())))
    w('  CC register %d (%s); constraints whose class contains it: %s' % (
        tgt.cc_regno, regname(tgt, tgt.cc_regno),
        ', '.join('"%s" (%s)' % kv for kv in sorted(res['cc_cons'].items())) or 'none'))
    fails = 0
    titles = {
        'a': '(a) emits an instruction that writes C; RTL neither sets nor clobbers CC',
        'b': '(b) reads C (before writing it) without referencing CC in the RTL',
        'd': '(d) RTL sets CC but no emitted instruction writes C',
        'e': '(e) emits a pseudo-op that clobbers r1; RTL does not declare r1',
    }
    for cat in 'abde':
        lst = [f for f in res['findings'] if f.cat == cat]
        w('')
        w('== %s ==' % titles[cat])
        if not lst:
            w('  none')
        for k, f in enumerate(lst, 1):
            tag = '%s%d' % (cat.upper(), k)
            if f.waived:
                tag += ' WAIVED'
            else:
                fails += 1
            w('  [%s] %s  %s' % (tag, f.pat.label(), f.pat.where()))
            w('      emits : %s' % f.mnems)
            w('      %s' % f.msg)
            for c in f.ctx:
                w('      note  : %s' % c)
            if f.waived:
                for x in f.waived:
                    w('      waiver: %s' % x)

    # (c) calls
    w('')
    w('== (c) subroutine calls / traps emitted by patterns (review against the '
      'callee) ==')
    if not res['calls']:
        w('  none')
    callused = tgt.call_used
    ign = parse_regset(args.ignore_regs)
    for k, (p, info, fr, mn, ops, raw, insns) in enumerate(res['calls'], 1):
        tgtname, tkind = call_target(mn, ops, insns)
        w('  [C%d] %s  %s' % (k, p.label(), p.where()))
        w('      emits : %s   (%s, %s:%d%s)' % (raw, 'alt %s' % fr.alt if fr.alt is not None
                                                 else 'all alts', fr.file, fr.line,
                                                 '' if fr.origin == 'template'
                                                 else ', via ' + fr.origin))
        w('      target: %s [%s]' % (tgtname, tkind))
        decl = info.declares() | ({15} if mn in CALL_MNEMS else set())
        w('      declares: sets %s; clobbers %s%s' % (
            fmt_regs(tgt, info.sets), fmt_regs(tgt, info.clobbers),
            '; scratch ' + ', '.join('op%s "%s"' % s for s in info.scratches)
            if info.scratches else ''))
        if info.is_call:
            w('      kind  : CALL_INSN - callee may clobber every call-used register '
              '(CALL_USED_REGISTERS: %s)' % fmt_regs(tgt, callused - ign - {0}))
        elif tkind == 'local':
            w('      kind  : bsr to a local label = pc capture into r15 (not a call)')
        else:
            w('      kind  : ordinary insn - the helper may clobber ONLY the registers '
              'declared above')
        sym = tgtname.split()[0]
        if tkind == 'symbol' and res['hfuncs'].get(sym):
            for h in res['hfuncs'][sym]:
                extra = h.writes - decl - ign - {0}
                w('      helper %s (%s:%d): writes %s; C %s' % (
                    sym, h.file, h.line, fmt_regs(tgt, h.writes),
                    'written' if h.writes_c else 'not written'))
                for n in h.notes:
                    w('        note: %s' % n)
                if h.calls:
                    w('        calls: %s' % ', '.join('%s %s (line %d)' % (m, t, ln)
                                                      for ln, m, t in h.calls))
                if not info.is_call:
                    bad = sorted(extra)
                    if h.writes_c and not (info.sets_cc or info.clob_cc):
                        bad.append(tgt.cc_regno)
                    w('        => %s' % ('MISSING in pattern: ' + fmt_regs(tgt, set(bad))
                                         if bad else 'declared set covers the helper'
                                         + (' (extra, conservative: %s)' % fmt_regs(
                                             tgt, decl - h.writes - {15} - ign)
                                            if decl - h.writes - {15} - ign else '')))
        elif tkind == 'symbol' and args.helper_src:
            w('      helper %s: not found in --helper-src files' % sym)
        if tkind == 'symbol' and not info.is_call:
            res_names = [n for n in (args.lazy_resolver or '').split(',') if n]
            for rn in res_names:
                for h in res['hfuncs'].get(rn, []):
                    eff = set(h.writes)
                    if h.calls:
                        eff |= callused
                    eff -= h.restored
                    eff -= ign
                    eff -= {0}
                    if h.writes_c or h.calls:
                        eff.add(tgt.cc_regno)
                    miss = eff - decl
                    w('      lazy binding via %s (%s:%d): may clobber %s' % (
                        rn, h.file, h.line, fmt_regs(tgt, eff)))
                    w('        => %s' % ('not declared by the pattern: ' +
                                         fmt_regs(tgt, miss) + abi_cond(tgt, miss)
                                         if miss else 'covered'))

    # helper ABI check (libcalls)
    if res['horder']:
        w('')
        w('== helper sources: registers written vs. the call ABI ==')
        callee_saved = set(range(0, 16)) - callused - {0}
        for h in res['horder']:
            bad = (h.writes & callee_saved) - h.restored
            w('  %s (%s:%d): writes %s; C %s%s' % (
                '/'.join(h.names), h.file, h.line, fmt_regs(tgt, h.writes),
                'written' if h.writes_c else 'not written',
                '; calls ' + ', '.join(t for _, _, t in h.calls) if h.calls else ''))
            if bad:
                w('      => writes call-saved %s without restoring it' % fmt_regs(tgt, bad))
            sv = (h.writes & callee_saved) & h.restored
            if sv:
                w('      => call-saved %s written but reloaded before return '
                  '(verify)' % fmt_regs(tgt, sv))
            for n in h.notes:
                w('      note: %s' % n)

    # notes
    w('')
    w('== notes ==')
    if res['pic']:
        w('  * Long-branch relaxation under gas -pic (GCC passes -pic for '
          '-fpic/-fPIC/-fpie/-fPIE) turns jbt/jbf/jbr with a target beyond '
          '+-2 KB into a sequence that clobbers r1 (tc-csky.c md_convert_frag '
          'COND_JUMP_PIC / UNCD_JUMP_PIC).  None of these patterns says so:')
        seen = set()
        for p, fr, ms, decl in res['pic']:
            key = (p.label(), p.where())
            if key in seen:
                continue
            seen.add(key)
            w('      %s %s: %s%s' % (p.label(), p.where(), '/'.join(dict.fromkeys(ms)),
                                     ' (r1 declared)' if decl else ''))
        w('    Safe only while r1 is never live across a branch (r1 is fixed; '
          'GCC uses it for the static chain, large stack adjustments and as '
          'the divs/xtrb temporary).')
    for i in res['infos']:
        w('  * info: %s' % i)
    if res['unknown']:
        w('  * mnemonics not in the oracle table (extend ORACLE if they are real):')
        for u in res['unknown']:
            w('      %s' % u)
    w('')
    nb = {c: len([f for f in res['findings'] if f.cat == c and not f.waived]) for c in 'abde'}
    nw = len([f for f in res['findings'] if f.waived])
    w('summary: a=%d b=%d d=%d e=%d (waived %d), calls listed %d -> exit %d' % (
        nb['a'], nb['b'], nb['d'], nb['e'], nw, len(res['calls']), 1 if fails else 0))
    return '\n'.join(out), (1 if fails else 0)


def abi_cond(tgt, regs):
    parts = []
    hi, lo = tgt.reg_by_name.get('hi'), tgt.reg_by_name.get('lo')
    if regs & {hi, lo}:
        parts.append('hi/lo matter only with -mdsp')
    if any(38 <= r <= 69 for r in regs):
        parts.append('fr* only with hard float')
    return ' (%s)' % '; '.join(parts) if parts else ''


def parse_regset(s):
    out = set()
    for part in (s or '').split(','):
        part = part.strip()
        if not part:
            continue
        if '-' in part:
            a, b = part.split('-')
            out |= set(range(int(a), int(b) + 1))
        else:
            out.add(int(part))
    return out


def verbose_dump(res):
    tgt = res['tgt']
    lines = ['', '== per-pattern detail (--verbose) ==']
    for p, info, eff_by, tkind in res['per_pattern']:
        cc = []
        if info.sets_cc:
            cc.append('sets CC')
        if info.clob_cc:
            cc.append('clobbers CC')
        if info.ref_cc:
            cc.append('reads CC')
        if info.sets_cc_alts or info.clob_cc_alts or info.ref_cc_alts:
            cc.append('CC operand alts %s' % alt_str(info.sets_cc_alts +
                                                      info.clob_cc_alts +
                                                      info.ref_cc_alts))
        lines.append('%-46s %-22s %s | sets %s | clobbers %s' % (
            p.label(), p.where(), ', '.join(cc) or 'no CC',
            fmt_regs(tgt, info.sets), fmt_regs(tgt, info.clobbers)))
        for fr, e in eff_by:
            ms = [m for m, _, _ in parse_insns(fr.text) if m not in ('', '%')]
            lines.append('    alt %-7s %-28s %s%s%s' % (
                fr.alt if fr.alt is not None else '*',
                fr.origin, ' '.join(ms) or '-',
                '  [W:%s]' % ','.join(e.writes) if e.writes else '',
                '  [R:%s]' % ','.join(e.ext_reads) if e.ext_reads else ''))
    return '\n'.join(lines)


def print_table():
    print('%-10s %-6s %-5s %-8s %s' % ('mnemonic', 'writeC', 'readC', 'flags', 'verified in'))
    order = sorted(ORACLE, key=lambda m: (not (ORACLE[m][0] or ORACLE[m][1] or ORACLE[m][2]), m))
    for m in order:
        wc, rc, fl, ref = ORACLE[m]
        print('%-10s %-6s %-5s %-8s %s' % (m, wc, rc, fl or '-', ref))


def main(argv):
    ap = argparse.ArgumentParser(
        description='Check C-SKY ABIv1 GCC patterns for undeclared C (CC_REGNUM) '
                    'and r1 effects.')
    ap.add_argument('dir', nargs='?', help='gcc/config/csky directory')
    ap.add_argument('--md', help='main .md file (default: abiv1_csky.md in DIR)')
    ap.add_argument('--c-src', nargs='+', help='backend C files (default: DIR/*.cc)')
    ap.add_argument('--header', nargs='+', help='target headers (default: DIR/*.h)')
    ap.add_argument('--cc-regno', type=int, help='CC register number (default: '
                    'CC_REGNUM from define_constants)')
    ap.add_argument('--helper-src', nargs='+', help='assembly sources of helpers '
                    '(libgcc lib1 .S, __read_tp, PLT resolver) to analyse')
    ap.add_argument('--define', action='append', help='macro defined for #ifdef in '
                    'helper sources (default: __CSKYABIV1__ __ELF__ __linux__ ...)')
    ap.add_argument('--lazy-resolver', default='_dl_linux_resolve,_dl_runtime_resolve',
                    help='helper-src function(s) to treat as the PLT lazy-binding '
                         'resolver when checking non-call insns that call a symbol')
    ap.add_argument('--ignore-regs', default='16-31,32,34,35',
                    help='register numbers left out of helper/ABI comparisons '
                         '(default: r16-r31, absent on ABIv1, and the virtual '
                         'ap/fp/epc)')
    ap.add_argument('--table', action='store_true', help='print the oracle table')
    ap.add_argument('--verbose', '-v', action='store_true',
                    help='also dump every pattern with its mnemonics')
    args = ap.parse_args(argv)
    if args.table:
        print_table()
        return 0
    if not args.dir or not os.path.isdir(args.dir):
        ap.print_usage(sys.stderr)
        print('error: need the gcc/config/csky directory', file=sys.stderr)
        return 2
    try:
        res = audit(args)
    except (MdError, OSError) as e:
        print('error: %s' % e, file=sys.stderr)
        return 2
    text, rc = report(res, args)
    print(text)
    if args.verbose:
        print(verbose_dump(res))
    return rc


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
