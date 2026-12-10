"""Assembler v0 for the protocol emulator ISA.

Syntax, one instruction per line, ';' or '#' comments, 'label:' definitions:
  nop | halt | sev f | cev f | wev f | trig n | jr rs | gett rd | waitt rs
  send rs, t | sendnb rs, t | recv rd | recvnb rd | match rd, rs
  add|sub|and|or|xor|sll|srl|sra rd, rs, rt
  addi rd, rs, imm6           ldi rd, imm8          ldih rd, imm8
  cmpi|andi|slli|srli|srai|bset|bclr|btst rd, imm6
  mov|not rd, rs              cmp rd, rs            par rs
  bz|bnz|bc|bnc target        jmp|call target       djnz rd, target
  ld rd, [rs+imm6]            st rt, [rs+imm6]
  csrr rd, csr                csrw rs, csr          (csr: number or name, e.g. TID)
  getts rd | setpt rs | push rs | pushnb rs | pull rd | pullnb rd        (ports, docs/ports.md)
  setp imm8 | outp rs | setoe imm8 | inp rd    (append .t for timed: setp.t 1)
  start_tx n | start_rx n | start_txrx n       (append .t for a timed/triggered start)
  stop | flush | setmode imm8 | clrflags imm8 | pctl act, imm8
  wait low|high|rise|fall, pin | waitp       (append .to and/or .ts: wait.to.ts rise, 3)
  crc u, rs, n | crc.msb u, rs, n | crcclr u  (CRC units, docs/crc.md; n = 1..16)
  .org addr                   .word value
Registers r0..r7. Numbers: decimal, 0x hex, 0b binary, negative allowed where signed.
"""
import re
import sys

import pe_consts as K


class AsmError(Exception):
    pass


def _num(tok, labels=None):
    tok = tok.strip()
    if labels is not None and tok in labels:
        return labels[tok]
    if hasattr(K, "CSR_" + tok):
        return getattr(K, "CSR_" + tok)
    try:
        return int(tok, 0)
    except ValueError:
        raise AsmError(f"bad number or unknown label '{tok}'")


def _reg(tok):
    m = re.fullmatch(r"r([0-7])", tok.strip().lower())
    if not m:
        raise AsmError(f"bad register '{tok}'")
    return int(m.group(1))


def _chk(v, lo, hi, what):
    if not lo <= v <= hi:
        raise AsmError(f"{what} {v} out of range [{lo}, {hi}]")
    return v


ALU = {"add": K.ALU_ADD, "sub": K.ALU_SUB, "and": K.ALU_AND, "or": K.ALU_OR,
       "xor": K.ALU_XOR, "sll": K.ALU_SLL, "srl": K.ALU_SRL, "sra": K.ALU_SRA}
ALUI = {"cmpi": K.ALUI_CMPI, "andi": K.ALUI_ANDI, "slli": K.ALUI_SLLI, "srli": K.ALUI_SRLI,
        "srai": K.ALUI_SRAI, "bset": K.ALUI_BSET, "bclr": K.ALUI_BCLR, "btst": K.ALUI_BTST}
BCC = {"bz": K.BCC_Z, "bnz": K.BCC_NZ, "bc": K.BCC_C, "bnc": K.BCC_NC}
SYS0 = {"nop": K.SYS_NOP, "halt": K.SYS_HALT}
SYSF = {"sev": K.SYS_SEV, "cev": K.SYS_CEV, "wev": K.SYS_WEV, "trig": K.SYS_TRIG}
SYSR = {"jr": K.SYS_JR, "gett": K.SYS_GETT, "waitt": K.SYS_WAITT, "recv": K.SYS_RECV,
        "getts": K.SYS_GETTS, "setpt": K.SYS_SETPT, "push": K.SYS_PUSH,
        "pull": K.SYS_PULL}
PINS = {"setp": K.PINS_SETP, "outp": K.PINS_OUTP, "inp": K.PINS_INP, "setoe": K.PINS_SETOE}
PCTL = {"start_tx": K.PCTL_START_TX, "start_rx": K.PCTL_START_RX, "start_txrx": K.PCTL_START_TXRX,
        "stop": K.PCTL_STOP, "flush": K.PCTL_FLUSH, "setmode": K.PCTL_SETMODE, "clrflags": K.PCTL_CLRFLAGS,
        "crcclr": K.PCTL_CRCCLR, "la_arm": K.PCTL_LA_ARM, "la_stop": K.PCTL_LA_STOP}


def encode(mn, ops, pc, labels):
    sys_ = lambda sub, arg: (K.OP_SYS << 12) | (sub << 8) | (arg & 0xFF)
    if mn in SYS0:
        return sys_(SYS0[mn], 0)
    if mn in SYSF:
        return sys_(SYSF[mn], _chk(_num(ops[0]), 0, 255 if mn == "trig" else 7, "arg"))
    if mn in SYSR:
        return sys_(SYSR[mn], _reg(ops[0]))
    if mn == "match":                         # match rd, rs (rs defaults to rd)
        rd = _reg(ops[0])
        rs = _reg(ops[1]) if len(ops) > 1 else rd
        return sys_(K.SYS_MATCH, rs << 3 | rd)
    if mn in ("recvnb", "pushnb", "pullnb"):
        sub = {"recvnb": K.SYS_RECV, "pushnb": K.SYS_PUSH, "pullnb": K.SYS_PULL}[mn]
        return sys_(sub, 0x80 | _reg(ops[0]))
    timed = mn.endswith(".t")
    base_mn = mn[:-2] if timed else mn
    if base_mn in PINS:
        k = PINS[base_mn]
        arg = _reg(ops[0]) if k in (K.PINS_OUTP, K.PINS_INP) else _chk(_num(ops[0], labels), 0, 255, "imm8")
        return K.OP_PINS << 12 | k << 10 | timed << 9 | arg
    if base_mn in PCTL:
        act = PCTL[base_mn]
        imm = _chk(_num(ops[0], labels), 0, 255, "imm8") if ops else 0
        if act in (K.PCTL_START_TX, K.PCTL_START_RX, K.PCTL_START_TXRX):
            imm = _chk(imm, 1, 16, "bits") & 31 | timed << 5
        return K.OP_PCTL << 12 | act << 8 | imm
    if mn.split(".")[0] in ("wait", "waitp"):
        base_mn = mn.split(".")[0]
        # wait low|high|rise|fall, pin  /  waitp ; suffixes .to (timeout at PT) and .ts (timestamp)
        sfx = mn.split(".")[1:]
        bad = [x for x in sfx if x not in ("to", "ts")]
        if bad:
            raise AsmError(f"bad wait suffix {bad}")
        w = K.OP_WAIT << 12 | ("to" in sfx) << 9 | ("ts" in sfx) << 8
        if base_mn == "waitp":
            return w | 1 << 7
        cond = {"low": K.WC_LOW, "high": K.WC_HIGH, "rise": K.WC_RISE, "fall": K.WC_FALL}[ops[0]]
        return w | cond << 10 | _chk(_num(ops[1]), 0, 15, "pin")
    if mn in ("crc", "crc.msb"):
        u = _chk(_num(ops[0]), 0, 1, "unit")
        n = _chk(_num(ops[2]), 1, 16, "bits")
        return K.OP_CRC << 12 | u << 11 | _reg(ops[1]) << 8 | (n - 1) << 4 | (mn == "crc.msb") << 3
    if mn == "pctl":
        return K.OP_PCTL << 12 | _chk(_num(ops[0]), 0, 15, "action") << 8 | _chk(_num(ops[1], labels), 0, 255, "imm8")
    if mn in ("send", "sendnb"):
        t = _chk(_num(ops[1]), 0, 3, "thread")
        return sys_(K.SYS_SEND, (0x80 if mn == "sendnb" else 0) | t << 4 | _reg(ops[0]))
    if mn in ALU:
        return K.OP_ALU << 12 | _reg(ops[0]) << 9 | _reg(ops[1]) << 6 | _reg(ops[2]) << 3 | ALU[mn]
    if mn == "addi":
        imm = _chk(_num(ops[2], labels), -32, 31, "imm6")
        return K.OP_ADDI << 12 | _reg(ops[0]) << 9 | _reg(ops[1]) << 6 | (imm & 63)
    if mn in ("ldi", "ldih"):
        imm = _num(ops[1], labels)
        imm = (imm >> 8 if mn == "ldih" and imm > 255 else imm) & 0xFF
        return K.OP_LDI << 12 | _reg(ops[0]) << 9 | (mn == "ldih") << 8 | imm
    if mn in ALUI:
        return K.OP_ALUI << 12 | _reg(ops[0]) << 9 | ALUI[mn] << 6 | _chk(_num(ops[1]), 0, 63, "imm6")
    if mn in ("mov", "not", "cmp"):
        fn = {"mov": K.MOVG_MOV, "not": K.MOVG_NOT, "cmp": K.MOVG_CMP}[mn]
        return K.OP_MOVG << 12 | _reg(ops[0]) << 9 | _reg(ops[1]) << 6 | fn
    if mn == "par":
        return K.OP_MOVG << 12 | _reg(ops[0]) << 6 | K.MOVG_PAR
    if mn in BCC:
        return K.OP_BCC << 12 | BCC[mn] << 10 | _chk(_num(ops[0], labels), 0, 1023, "target")
    if mn in ("jmp", "call"):
        return K.OP_JMP << 12 | (mn == "call") << 10 | _chk(_num(ops[0], labels), 0, 1023, "target")
    if mn == "djnz":
        off = _chk(_num(ops[1], labels) - pc, -256, 255, "djnz offset")
        return K.OP_DJNZ << 12 | _reg(ops[0]) << 9 | (off & 0x1FF)
    if mn in ("ld", "st"):
        m = re.fullmatch(r"\[\s*(r[0-7])\s*(?:\+\s*(.+))?\]", ops[1].strip())
        if not m:
            raise AsmError("memory operand must be [rs+imm]")
        imm = _chk(_num(m.group(2) or "0", labels), 0, 63, "uimm6")
        op = K.OP_LD if mn == "ld" else K.OP_ST
        return op << 12 | _reg(ops[0]) << 9 | _reg(m.group(1)) << 6 | imm
    if mn in ("csrr", "csrw"):
        return K.OP_CSR << 12 | (mn == "csrw") << 11 | _reg(ops[0]) << 8 | _chk(_num(ops[1]), 0, 255, "csr")
    raise AsmError(f"unknown mnemonic '{mn}'")


def _split_ops(s):
    out, depth, cur = [], 0, ""
    for ch in s:
        if ch == "[":
            depth += 1
        elif ch == "]":
            depth -= 1
        if ch == "," and depth == 0:
            out.append(cur)
            cur = ""
        else:
            cur += ch
    if cur.strip():
        out.append(cur)
    return [o.strip() for o in out]


def assemble(src, base=0):
    """Return {address: word} for the source text."""
    lines = []
    for ln, raw in enumerate(src.splitlines(), 1):
        line = re.split(r"[;#]", raw, maxsplit=1)[0].strip()
        while True:
            m = re.match(r"([A-Za-z_]\w*):\s*(.*)", line)
            if not m:
                break
            lines.append((ln, "label", m.group(1)))
            line = m.group(2)
        if line:
            lines.append((ln, "insn", line))
    labels, pc = {}, base
    for ln, kind, text in lines:                    # pass 1: addresses
        if kind == "label":
            labels[text] = pc
        elif text.startswith(".org"):
            pc = _num(text.split()[1])
        else:
            pc += 1
    out, pc = {}, base
    for ln, kind, text in lines:                    # pass 2: encode
        if kind == "label":
            continue
        try:
            if text.startswith(".org"):
                pc = _num(text.split()[1])
                continue
            if text.startswith(".word"):
                out[pc] = _num(text.split(None, 1)[1], labels) & 0xFFFF
            else:
                mn, _, rest = text.partition(" ")
                out[pc] = encode(mn.lower(), _split_ops(rest), pc, labels)
        except AsmError as e:
            raise AsmError(f"line {ln}: {e}") from None
        pc += 1
    return out


if __name__ == "__main__":
    prog = assemble(open(sys.argv[1]).read())
    for a in sorted(prog):
        print(f"{a:03x}: {prog[a]:04x}")
