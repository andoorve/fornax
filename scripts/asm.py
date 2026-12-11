#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Assembler for the Fornax 4-core RV32I + Scratchpad + Collective + Zfinx FP cluster.

Outputs $readmemh-compatible hex files (one 32-bit word per line).
Usage:
  python3 scripts/asm.py input.s -o output.hex
  python3 scripts/asm.py --self-test
"""

import argparse
import re
import sys

REG_MAP = {f"x{i}": i for i in range(32)}
REG_MAP.update({
    "zero": 0, "ra": 1, "sp": 2, "gp": 3, "tp": 4,
    "t0": 5, "t1": 6, "t2": 7,
    "s0": 8, "fp": 8, "s1": 9,
    "a0": 10, "a1": 11, "a2": 12, "a3": 13, "a4": 14, "a5": 15, "a6": 16, "a7": 17,
    "s2": 18, "s3": 19, "s4": 20, "s5": 21, "s6": 22, "s7": 23,
    "s8": 24, "s9": 25, "s10": 26, "s11": 27,
    "t3": 28, "t4": 29, "t5": 30, "t6": 31,
})

R_OPS = {
    "add":  (0x00, 0x0), "sub":  (0x20, 0x0), "sll":  (0x00, 0x1),
    "slt":  (0x00, 0x2), "sltu": (0x00, 0x3), "xor":  (0x00, 0x4),
    "srl":  (0x00, 0x5), "sra":  (0x20, 0x5), "or":   (0x00, 0x6),
    "and":  (0x00, 0x7),
}

I_OPS = {
    "addi": 0x0, "slti": 0x2, "sltiu": 0x3,
    "xori": 0x4, "ori":  0x6, "andi":  0x7,
}

SHIFT_I_OPS = {
    "slli": (0x00, 0x1), "srli": (0x00, 0x5), "srai": (0x20, 0x5),
}

LOAD_OPS = {
    "lb":   (0x03, 0x0), "lh":   (0x03, 0x1), "lw":   (0x03, 0x2),
    "lbu":  (0x03, 0x4), "lhu":  (0x03, 0x5),
    "lbs":  (0x0B, 0x0), "lhs":  (0x0B, 0x1), "lws":  (0x0B, 0x2),
    "lbus": (0x0B, 0x4), "lhus": (0x0B, 0x5),
}

STORE_OPS = {
    "sb":  (0x23, 0x0), "sh":  (0x23, 0x1), "sw":  (0x23, 0x2),
    "sbs": (0x2B, 0x0), "shs": (0x2B, 0x1), "sws": (0x2B, 0x2),
}

BRANCH_OPS = {
    "beq": 0x0, "bne": 0x1, "blt": 0x4,
    "bge": 0x5, "bltu": 0x6, "bgeu": 0x7,
}

COLL_OPS = {
    "barrier":     0x0, "add":     0x1, "max":         0x2, "min":       0x3,
    "xor":         0x4, "or":      0x5, "and":         0x6, "shuffle":   0x7,
    "core_id":     0x8, "ballot":  0x9, "maxu":        0xA, "minu":      0xB,
    "allgather_b": 0xC, "scatter_b": 0xD,
    "fadd": 0x10, "fmax": 0x12, "fmin": 0x13,
}

# Zfinx FP: mnemonic -> (funct7, funct3, forced rs2 field)
FPU_OPS = {
    "fadd.s":   (0x00, 0x0, 0),
    "fsub.s":   (0x04, 0x0, 0),
    "fmul.s":   (0x08, 0x0, 0),
    "fsgnj.s":  (0x10, 0x0, 0),
    "fsgnjn.s": (0x10, 0x1, 0),
    "fsgnjx.s": (0x10, 0x2, 0),
    "fmin.s":   (0x14, 0x0, 0),
    "fmax.s":   (0x14, 0x1, 0),
    "fle.s":    (0x50, 0x0, 0),
    "flt.s":    (0x50, 0x1, 0),
    "feq.s":    (0x50, 0x2, 0),
    "fcvt.w.s":  (0x60, 0x0, 0),
    "fcvt.wu.s": (0x60, 0x0, 1),
    "fcvt.s.w":  (0x68, 0x0, 0),
    "fcvt.s.wu": (0x68, 0x0, 1),
}


def parse_reg(tok, lineno):
    key = tok.strip().lower()
    if key not in REG_MAP:
        raise ValueError(f"line {lineno}: unknown register '{tok}'")
    return REG_MAP[key]


def parse_int(tok, labels, pc, lineno, relative=False):
    s = tok.strip()
    if s in labels:
        return labels[s] - pc if relative else labels[s]
    m = re.match(r"^%(pcrel_hi|pcrel_lo)\((.+)\)$", s)
    if m and not relative:
        val = labels[m.group(2)] if m.group(2) in labels else int(m.group(2), 0)
        if m.group(1) == "pcrel_hi":
            # masked to the raw 20-bit U-field; U-type imm is sign-extended in hw
            return ((val - pc + 0x800) >> 12) & 0xFFFFF
        # %pcrel_lo must sit in the addi directly following the %pcrel_hi auipc
        delta = val - (pc - 4)
        lo = delta & 0xFFF
        return lo - 0x1000 if lo >= 0x800 else lo
    m = re.match(r"^%(hi|lo)\((.+)\)$", s)
    if m and not relative:  # la-style %hi/%lo split; absolute only
        val = labels[m.group(2)] if m.group(2) in labels else int(m.group(2), 0)
        if m.group(1) == "hi":
            return ((val + 0x800) >> 12) & 0xFFFFF
        lo = val & 0xFFF
        return lo - 0x1000 if lo >= 0x800 else lo
    try:
        return int(s, 0)
    except ValueError:
        raise ValueError(f"line {lineno}: invalid immediate or undefined label '{tok}'")


def parse_mem_operand(ops, labels, pc, lineno):
    """Parse either (rd/rs2, imm(rs1)) or (rd/rs2, rs1, imm)."""
    if len(ops) == 2:
        m = re.match(r"^([^()]+)\(\s*([^()]+)\s*\)$", ops[1].strip())
        if not m:
            raise ValueError(f"line {lineno}: expected offset(rs1), got '{ops[1]}'")
        imm = parse_int(m.group(1), labels, pc, lineno)
        rs1 = parse_reg(m.group(2), lineno)
        return parse_reg(ops[0], lineno), rs1, imm
    if len(ops) == 3:
        return parse_reg(ops[0], lineno), parse_reg(ops[1], lineno), parse_int(ops[2], labels, pc, lineno)
    raise ValueError(f"line {lineno}: bad memory operand count")


def check_signed(val, bits, lineno):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    if not (lo <= val <= hi):
        raise ValueError(f"line {lineno}: immediate {val} out of {bits}-bit signed range [{lo}, {hi}]")
    return val & ((1 << bits) - 1)


def enc_r(funct7, rs2, rs1, funct3, rd, opcode=0x33):
    return ((funct7 & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_i(imm, rs1, funct3, rd, opcode):
    imm12 = imm & 0xFFF
    return (imm12 << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_s(imm, rs2, rs1, funct3, opcode):
    imm12 = imm & 0xFFF
    return ((imm12 >> 5) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((imm12 & 0x1F) << 7) | (opcode & 0x7F)


def enc_b(imm, rs2, rs1, funct3, lineno, opcode=0x63):
    if imm & 1:
        raise ValueError(f"line {lineno}: branch offset {imm} must be 2-byte aligned")
    u = check_signed(imm, 13, lineno)
    b12 = (u >> 12) & 1
    b11 = (u >> 11) & 1
    b10_5 = (u >> 5) & 0x3F
    b4_1 = (u >> 1) & 0xF
    return (b12 << 31) | (b10_5 << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | (b4_1 << 8) | (b11 << 7) | opcode


def enc_u(imm20, rd, opcode):
    return ((imm20 & 0xFFFFF) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_j(imm, rd, lineno, opcode=0x6F):
    if imm & 1:
        raise ValueError(f"line {lineno}: jal offset {imm} must be 2-byte aligned")
    u = check_signed(imm, 21, lineno)
    b20 = (u >> 20) & 1
    b19_12 = (u >> 12) & 0xFF
    b11 = (u >> 11) & 1
    b10_1 = (u >> 1) & 0x3FF
    return (b20 << 31) | (b10_1 << 21) | (b11 << 20) | (b19_12 << 12) | ((rd & 0x1F) << 7) | opcode


def expand_pseudo(mnem, ops, lineno):
    """Expand pseudo-instructions into base instruction tuples (mnem, ops)."""
    if mnem == "nop":
        return [("addi", ["x0", "x0", "0"])]
    if mnem == "halt":
        # Dedicated halt encoding (custom-3): decodes in hardware, stops the
        # lane until the next RUN; STATUS.DONE = AND of all lanes halted.
        return [("halt", [])]
    if mnem == "mv":
        return [("addi", [ops[0], ops[1], "0"])]
    if mnem == "not":
        return [("xori", [ops[0], ops[1], "-1"])]
    if mnem == "neg":
        return [("sub", [ops[0], "x0", ops[1]])]
    if mnem == "seqz":
        return [("sltiu", [ops[0], ops[1], "1"])]
    if mnem == "snez":
        return [("sltu", [ops[0], "x0", ops[1]])]
    if mnem == "sltz":
        return [("slt", [ops[0], ops[1], "x0"])]
    if mnem == "sgtz":
        return [("slt", [ops[0], "x0", ops[1]])]
    if mnem == "j":
        return [("jal", ["x0", ops[0]])]
    if mnem == "jr":
        return [("jalr", ["x0", f"0({ops[0]})"])]
    if mnem == "ret":
        return [("jalr", ["x0", "0(ra)"])]
    if mnem == "call":
        return [("jal", ["ra", ops[0]])]
    if mnem == "tail":
        return [("jal", ["x0", ops[0]])]
    if mnem == "la":
        return [("auipc", [ops[0], f"%pcrel_hi({ops[1]})"]),
                ("addi", [ops[0], ops[0], f"%pcrel_lo({ops[1]})"])]
    if mnem == "beqz":
        return [("beq", [ops[0], "x0", ops[1]])]
    if mnem == "bnez":
        return [("bne", [ops[0], "x0", ops[1]])]
    if mnem == "bltz":
        return [("blt", [ops[0], "x0", ops[1]])]
    if mnem == "bgez":
        return [("bge", [ops[0], "x0", ops[1]])]
    if mnem == "blez":
        return [("bge", ["x0", ops[0], ops[1]])]
    if mnem == "bgtz":
        return [("blt", ["x0", ops[0], ops[1]])]
    if mnem == "bgt":
        return [("blt", [ops[1], ops[0], ops[2]])]
    if mnem == "ble":
        return [("bge", [ops[1], ops[0], ops[2]])]
    if mnem == "bgtu":
        return [("bltu", [ops[1], ops[0], ops[2]])]
    if mnem == "bleu":
        return [("bgeu", [ops[1], ops[0], ops[2]])]
    if mnem == "li":
        rd = ops[0]
        val = int(ops[1], 0) & 0xFFFFFFFF
        sval = val - 0x100000000 if val & 0x80000000 else val
        if -2048 <= sval <= 2047:
            return [("addi", [rd, "x0", str(sval)])]
        hi = (val + 0x800) >> 12 & 0xFFFFF
        lo = val & 0xFFF
        if lo >= 0x800:
            lo -= 0x1000
        res = [("lui", [rd, str(hi)])]
        if lo != 0:
            res.append(("addi", [rd, rd, str(lo)]))
        return res
    return [(mnem, ops)]


def assemble(text):
    """Assemble source string into (dict {word_addr: u32_word}, listing lines)."""
    items = []  # (pc, lineno, mnem, ops)
    labels = {}
    label_at = {}  # pc -> first label defined there
    pc = 0

    for lineno, raw in enumerate(text.splitlines(), 1):
        line = re.split(r"#|//|;", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        while ":" in line:
            lbl, line = line.split(":", 1)
            lbl = lbl.strip()
            if not lbl:
                raise ValueError(f"line {lineno}: empty label")
            if lbl in labels:
                raise ValueError(f"line {lineno}: duplicate label '{lbl}'")
            labels[lbl] = pc
            label_at.setdefault(pc, lbl)
            line = line.strip()
        if not line:
            continue

        parts = line.split(None, 1)
        mnem = parts[0].lower()
        ops = [o.strip() for o in parts[1].split(",") if o.strip()] if len(parts) > 1 else []

        if mnem == ".org":
            target = int(ops[0], 0)
            if target & 3:
                raise ValueError(f"line {lineno}: .org {target} must be 4-byte aligned")
            pc = target
            continue
        if mnem == ".word":
            for op in ops:
                items.append((pc, lineno, ".word", [op]))
                pc += 4
            continue

        for sub_mnem, sub_ops in expand_pseudo(mnem, ops, lineno):
            items.append((pc, lineno, sub_mnem, sub_ops))
            pc += 4

    mem = {}
    src_items = {}  # word_addr -> (mnem, ops) as written, for --lst
    for pc, lineno, mnem, ops in items:
        if mnem == ".word":
            val = parse_int(ops[0], labels, pc, lineno) & 0xFFFFFFFF
        elif mnem in R_OPS:
            f7, f3 = R_OPS[mnem]
            rd, rs1, rs2 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno), parse_reg(ops[2], lineno)
            val = enc_r(f7, rs2, rs1, f3, rd)
        elif mnem in I_OPS:
            rd, rs1 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno)
            imm = check_signed(parse_int(ops[2], labels, pc, lineno), 12, lineno)
            val = enc_i(imm, rs1, I_OPS[mnem], rd, 0x13)
        elif mnem in SHIFT_I_OPS:
            f7, f3 = SHIFT_I_OPS[mnem]
            rd, rs1 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno)
            shamt = parse_int(ops[2], labels, pc, lineno)
            if not (0 <= shamt < 32):
                raise ValueError(f"line {lineno}: shift amount {shamt} out of range 0..31")
            val = enc_r(f7, shamt, rs1, f3, rd, 0x13)
        elif mnem in LOAD_OPS:
            opcode, f3 = LOAD_OPS[mnem]
            rd, rs1, imm = parse_mem_operand(ops, labels, pc, lineno)
            val = enc_i(check_signed(imm, 12, lineno), rs1, f3, rd, opcode)
        elif mnem in STORE_OPS:
            opcode, f3 = STORE_OPS[mnem]
            rs2, rs1, imm = parse_mem_operand(ops, labels, pc, lineno)
            val = enc_s(check_signed(imm, 12, lineno), rs2, rs1, f3, opcode)
        elif mnem in BRANCH_OPS:
            rs1, rs2 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno)
            off = parse_int(ops[2], labels, pc, lineno, relative=True)
            val = enc_b(off, rs2, rs1, BRANCH_OPS[mnem], lineno)
        elif mnem == "jal":
            if len(ops) == 1:
                rd, target = 1, ops[0]
            else:
                rd, target = parse_reg(ops[0], lineno), ops[1]
            off = parse_int(target, labels, pc, lineno, relative=True)
            val = enc_j(off, rd, lineno)
        elif mnem == "jalr":
            if len(ops) == 1:
                rd, rs1, imm = 1, parse_reg(ops[0], lineno), 0
            else:
                rd, rs1, imm = parse_mem_operand(ops, labels, pc, lineno)
            val = enc_i(check_signed(imm, 12, lineno), rs1, 0x0, rd, 0x67)
        elif mnem in ("lui", "auipc"):
            rd = parse_reg(ops[0], lineno)
            imm20 = parse_int(ops[1], labels, pc, lineno)
            if not (0 <= imm20 <= 0xFFFFF):
                raise ValueError(f"line {lineno}: upper immediate {imm20} out of 20-bit range")
            val = enc_u(imm20, rd, 0x37 if mnem == "lui" else 0x17)
        elif mnem == "fence":
            val = enc_i(0, 0, 0x0, 0, 0x0F)
        elif mnem in ("fence.i", "fence_i"):
            val = enc_i(0, 0, 0x1, 0, 0x0F)
        elif mnem == "halt":
            if ops:
                raise ValueError(f"line {lineno}: 'halt' takes no operands")
            val = 0x0000007B
        elif mnem.startswith("coll.") or mnem.startswith("coll_"):
            op_name = mnem[5:]
            if op_name not in COLL_OPS:
                raise ValueError(f"line {lineno}: unknown collective op '{mnem}'")
            cop = COLL_OPS[op_name]
            if len(ops) == 0 and op_name == "barrier":
                rd, rs1, rs2 = 0, 0, 0
            elif len(ops) == 1 and op_name in ("core_id", "barrier"):
                rd, rs1, rs2 = parse_reg(ops[0], lineno), 0, 0
            elif len(ops) == 2:
                rd, rs1, rs2 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno), 0
            elif len(ops) == 3:
                rd, rs1, rs2 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno), parse_reg(ops[2], lineno)
            else:
                raise ValueError(f"line {lineno}: bad operand count for '{mnem}'")
            val = enc_r((cop >> 3) & 0x3, rs2, rs1, cop & 0x7, rd, 0x5B)
        elif mnem in FPU_OPS:
            f7, f3, frs2 = FPU_OPS[mnem]
            if mnem.startswith("fcvt."):
                if len(ops) != 2:
                    raise ValueError(f"line {lineno}: '{mnem}' needs rd, rs1")
                rd, rs1 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno)
                val = enc_r(f7, frs2, rs1, f3, rd, 0x53)
            else:
                if len(ops) != 3:
                    raise ValueError(f"line {lineno}: '{mnem}' needs rd, rs1, rs2")
                rd, rs1, rs2 = parse_reg(ops[0], lineno), parse_reg(ops[1], lineno), parse_reg(
                    ops[2], lineno)
                val = enc_r(f7, rs2, rs1, f3, rd, 0x53)
        else:
            raise ValueError(f"line {lineno}: unknown instruction '{mnem}'")

        mem[pc >> 2] = val
        src_items[pc >> 2] = (mnem, ops)

    listing = []
    for pc in sorted(mem):
        word = mem[pc]
        src_mnem, src_ops = src_items[pc]
        lbl = label_at.get(pc << 2, "")
        prefix = f"{lbl}:\n" if lbl else ""
        listing.append(f"{prefix}{pc << 2:08x}:  {word:08x}  {src_mnem} {', '.join(src_ops)}".rstrip())
    return mem, listing


def format_hex(mem, pad_nop=True):
    if not mem:
        return ""
    max_word = max(mem.keys())
    lines = []
    for w in range(max_word + 1):
        lines.append(f"{mem.get(w, 0x00000013 if pad_nop else 0):08x}")
    return "\n".join(lines) + "\n"


def self_test():
    src = """
        coll_core_id x1, x0, x0
        addi x2, x1, 1
        slli x3, x2, 3
        slli x4, x2, 1
        add  x3, x3, x4
        sws  x3, 32(x0)
        lws  x5, 32(x0)
    loop:
        addi x2, x2, -1
        bne  x2, x0, loop
        coll_add x6, x5, x0
        sw   x26, 256(x0)
        lw   x30, 256(x0)
        sbs  x20, 33(x0)
        lhus x12, 32(x0)
        jalr x0, 512(x0)
        la   x7, data
        call fn
        tail fn
        .org 0x200
        lw   x15, 264(x0)
        fence.i
        halt
        .org 0x210
data:   .word 0xdeadbeef
fn:     ret
        la   x9, data
        sltz x10, x5
        sgtz x11, x5
        blez x5, skip
        bgtz x5, skip
skip:   nop
        fadd.s x5, x3, x4
        fmul.s x5, x3, x4
        fcvt.wu.s x5, x3
        fcvt.s.w x5, x3
        coll_fadd x6, x5, x0
        coll.fmax x6, x5, x0
        lui  x1, %hi(0xFFFFF800)
        addi x1, x1, %lo(0xFFFFF800)
    """
    mem, listing = assemble(src)
    assert any(word == 0x0000007B for word in mem.values()), "listing missing halt"
    expected = {
        0:   0x020000db,  # coll_core_id x1, x0, x0 (funct7=1, rd=1, op=0x5b)
        1:   0x00108113,  # addi x2, x1, 1
        2:   0x00311193,  # slli x3, x2, 3
        3:   0x00111213,  # slli x4, x2, 1
        4:   0x004181b3,  # add x3, x3, x4
        5:   0x0230202b,  # sws x3, 32(x0)
        6:   0x0200228b,  # lws x5, 32(x0)
        7:   0xfff10113,  # addi x2, x2, -1
        8:   0xfe011ee3,  # bne x2, x0, -4
        9:   0x0002935b,  # coll_add x6, x5, x0
        10:  0x10002023 | (26 << 20),  # sw x26, 256(x0)
        11:  0x10002f03,  # lw x30, 256(x0)
        12:  0x020000ab | (20 << 20),  # sbs x20, 33(x0)
        13:  0x0200560b,  # lhus x12, 32(x0)
        14:  0x20000067,  # jalr x0, 512(x0)
        15:  0x00000397,  # la x7, data -> auipc x7, %pcrel_hi(data)
        16:  0x1d438393,  #             addi x7, x7, %pcrel_lo(data)
        17:  0x1d0000ef,  # call fn -> jal ra, fn
        18:  0x1cc0006f,  # tail fn -> jal x0, fn
        128: 0x10802783,  # lw x15, 264(x0)
        129: 0x0000100f,  # fence.i
        130: 0x0000007B,  # halt (dedicated custom-3)
        132: 0xdeadbeef,  # data: .word
        133: 0x00008067,  # fn: ret (jalr x0, 0(ra))
        134: 0x00000497,  # la x9, data -> auipc x9, %pcrel_hi(data)
        135: 0xff848493,  #             addi x9, x9, %pcrel_lo(data) (backward, -8)
        136: 0x0002a533,  # sltz x10, x5 (slt x10, x5, x0)
        137: 0x005025b3,  # sgtz x11, x5 (slt x11, x0, x5)
        138: 0x00505463,  # blez x5, skip (bge x0, x5, 8)
        139: 0x00504263,  # bgtz x5, skip (blt x0, x5, 8)
        140: 0x00000013,  # skip: nop
        141: 0x004182d3,  # fadd.s x5, x3, x4
        142: 0x104182d3,  # fmul.s x5, x3, x4
        143: 0xc01182d3,  # fcvt.wu.s x5, x3
        144: 0xd00182d3,  # fcvt.s.w x5, x3
        145: 0x0402835b,  # coll_fadd x6, x5, x0 (funct7[1:0]=2, f3=0)
        146: 0x0402a35b,  # coll.fmax x6, x5, x0 (f3=2)
        147: 0x000000b7,  # lui x1, %hi(0xFFFFF800) -> 0
        148: 0x80008093,  # addi x1, x1, %lo(0xFFFFF800) -> -2048
    }
    for k, exp in expected.items():
        got = mem.get(k)
        assert got == exp, f"word {k}: got {got:#010x}, expected {exp:#010x}"
    print("asm.py self-test: PASS")


def main():
    ap = argparse.ArgumentParser(description="Fornax RV32I + Scratchpad + Collective + Zfinx FP Assembler")
    ap.add_argument("input", nargs="?", help="Input assembly file (.s)")
    ap.add_argument("-o", "--output", help="Output hex file (.hex), default stdout")
    ap.add_argument("--lst", nargs="?", const="", metavar="FILE",
                    help="Write listing (addr: word  source). Default: output path with .lst")
    ap.add_argument("--self-test", action="store_true", help="Run encoding self-test")
    args = ap.parse_args()

    if args.self_test:
        self_test()
        return

    if not args.input:
        ap.error("input file required (or use --self-test)")

    with open(args.input, "r", encoding="utf-8") as f:
        mem, listing = assemble(f.read())

    out = format_hex(mem)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as f:
            f.write(out)
    else:
        sys.stdout.write(out)

    if args.lst is not None:
        lst_path = args.lst or (re.sub(r"\.hex$", "", args.output or "") + ".lst")
        with open(lst_path, "w", encoding="utf-8") as f:
            f.write("\n".join(listing) + "\n")
        print(f"listing: {lst_path}", file=sys.stderr)


if __name__ == "__main__":
    main()
