// SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
// SPDX-License-Identifier: Apache-2.0

use extism_pdk::{plugin_fn, FnResult};
use surfer_translation_types::plugin_types::TranslateParams;
use surfer_translation_types::{
    TranslationPreference, TranslationResult, ValueKind, ValueRepr, VariableInfo, VariableMeta,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SignalKind {
    Insn,
    Opcode,
    AluCtrl,
    ImmSrc,
    WbSel,
    RegIdx,
    FpuOp,
    CollOp,
    LsuLoadType,
    SdramState,
    SdramCmd4,
    SdramModelCmd3,
    LsuState,
    FpuState,
    FpuKind,
    CollFpState,
    IcacheState,
    ArbGrant,
    CohortMask,
    MailboxState,
    MailboxRegAddr,
    MailboxErr,
    HostSpiCmd,
    NetLinkOp,
    NetCoreAddr,
    SwitchPortState,
}

fn scope_has(meta: &VariableMeta<(), ()>, needle: &str) -> bool {
    meta.var.path.strs.iter().any(|s| s.contains(needle))
}

fn classify(meta: &VariableMeta<(), ()>) -> Option<(SignalKind, TranslationPreference)> {
    let name = meta.var.name.as_str();
    let bits = meta.num_bits.unwrap_or(0);

    // Scope-specific FSMs & protocol signals first (avoid name collisions like "state")
    if scope_has(meta, "sdram_ctrl") {
        if bits == 5
            && matches!(
                name,
                "state"
                    | "state_nxt"
                    | "ret_state"
                    | "ret_state_nxt"
                    | "f_mon_state"
                    | "f_mon_ret_state"
            )
        {
            return Some((SignalKind::SdramState, TranslationPreference::Prefer));
        }
        if bits == 4 && matches!(name, "command" | "command_nxt") {
            return Some((SignalKind::SdramCmd4, TranslationPreference::Prefer));
        }
    }

    if scope_has(meta, "u_sdram") && !scope_has(meta, "sdram_ctrl") && bits == 3 && name == "cmd" {
        return Some((SignalKind::SdramModelCmd3, TranslationPreference::Prefer));
    }

    if scope_has(meta, "lsu") {
        if bits == 2 && name == "state" {
            return Some((SignalKind::LsuState, TranslationPreference::Prefer));
        }
        if bits == 3 && name == "op_ldtype" {
            return Some((SignalKind::LsuLoadType, TranslationPreference::Prefer));
        }
    }

    if scope_has(meta, "fpu") {
        if bits == 3 && name == "state_q" {
            return Some((SignalKind::FpuState, TranslationPreference::Prefer));
        }
        if bits == 2 && matches!(name, "add_kind_q" | "i2f_kind_q" | "mul_kind_q") {
            return Some((SignalKind::FpuKind, TranslationPreference::Prefer));
        }
    }

    if scope_has(meta, "collective") && bits == 3 && name == "fp_state_q" {
        return Some((SignalKind::CollFpState, TranslationPreference::Prefer));
    }

    if scope_has(meta, "icache") && bits == 1 && matches!(name, "state" | "next_state") {
        return Some((SignalKind::IcacheState, TranslationPreference::Prefer));
    }

    if scope_has(meta, "datapath") {
        if bits == 3 && name == "arb_grant_q" {
            return Some((SignalKind::ArbGrant, TranslationPreference::Prefer));
        }
        if bits == 16 && matches!(name, "cohort_mask_q" | "next_mask") {
            return Some((SignalKind::CohortMask, TranslationPreference::Prefer));
        }
    }

    if scope_has(meta, "mailbox") {
        if bits == 2 && name == "state" {
            return Some((SignalKind::MailboxState, TranslationPreference::Prefer));
        }
        if bits == 8 && matches!(name, "err" | "err_q") {
            return Some((SignalKind::MailboxErr, TranslationPreference::Prefer));
        }
    }

    if scope_has(meta, "host_spi") && bits == 8 && matches!(name, "cmd_r" | "s_cmd_sr") {
        return Some((SignalKind::HostSpiCmd, TranslationPreference::Prefer));
    }

    if (scope_has(meta, "net_ni") || scope_has(meta, "mport")) && bits == 2 && name == "op" {
        return Some((SignalKind::NetLinkOp, TranslationPreference::Prefer));
    }

    if scope_has(meta, "switch") && bits == 3 && name == "st" {
        return Some((SignalKind::SwitchPortState, TranslationPreference::Prefer));
    }

    // Name + width matches across scopes
    match (name, bits) {
        ("cmd_addr_i" | "cmd_addr_o" | "mb_cmd_addr", 7) => {
            Some((SignalKind::MailboxRegAddr, TranslationPreference::Prefer))
        }
        ("core_addr" | "net_req_addr" | "dp_net_req_addr" | "net_req_addr_2x", 3) => {
            Some((SignalKind::NetCoreAddr, TranslationPreference::Prefer))
        }
        ("opcode", 7) => Some((SignalKind::Opcode, TranslationPreference::Prefer)),
        ("alu_ctrl" | "alucontrol", 4) => Some((SignalKind::AluCtrl, TranslationPreference::Prefer)),
        ("imm_src" | "immsrc", 3) => Some((SignalKind::ImmSrc, TranslationPreference::Prefer)),
        ("wb_sel", 3) => Some((SignalKind::WbSel, TranslationPreference::Prefer)),
        ("reg_d" | "reg_s1" | "reg_s2", 5) => {
            Some((SignalKind::RegIdx, TranslationPreference::Prefer))
        }
        ("fpu_op", 11) => Some((SignalKind::FpuOp, TranslationPreference::Prefer)),
        ("coll_op" | "coll_active_op" | "coll_op_q", 5) => {
            Some((SignalKind::CollOp, TranslationPreference::Prefer))
        }
        // Instruction buses: auto-decode by default
        ("instr" | "inst" | "inst_r" | "imem_rdata" | "ic_rdata" | "cache_rdata", 32) => {
            Some((SignalKind::Insn, TranslationPreference::Prefer))
        }
        ("ram_rdata_i", 32) if scope_has(meta, "icache") => {
            Some((SignalKind::Insn, TranslationPreference::Prefer))
        }
        // Any other 32-bit signal can be decoded as a Fornax instruction on demand
        (_, 32) => Some((SignalKind::Insn, TranslationPreference::Yes)),
        _ => None,
    }
}

fn reg_name(r: u32) -> &'static str {
    const ABI: [&str; 32] = [
        "zero", "ra", "sp", "gp", "tp", "t0", "t1", "t2", "s0", "s1", "a0", "a1", "a2", "a3",
        "a4", "a5", "a6", "a7", "s2", "s3", "s4", "s5", "s6", "s7", "s8", "s9", "s10", "s11",
        "t3", "t4", "t5", "t6",
    ];
    ABI[(r & 0x1F) as usize]
}

fn sext(val: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    ((val << shift) as i32) >> shift
}

fn decode_coll_op(op: u32) -> Option<&'static str> {
    Some(match op {
        0x00 => "barrier",
        0x01 => "add",
        0x02 => "max",
        0x03 => "min",
        0x04 => "xor",
        0x05 => "or",
        0x06 => "and",
        0x07 => "shuffle",
        0x08 => "core_id",
        0x09 => "ballot",
        0x0A => "maxu",
        0x0B => "minu",
        0x0C => "allgather_b",
        0x0D => "scatter_b",
        0x10 => "fadd",
        0x12 => "fmax",
        0x13 => "fmin",
        _ => return None,
    })
}

fn decode_fpu_op(op: u32) -> Option<&'static str> {
    Some(match op {
        0x000 => "fadd.s",
        0x040 => "fsub.s",
        0x080 => "fmul.s",
        0x100 => "fsgnj.s",
        0x102 => "fsgnjn.s",
        0x104 => "fsgnjx.s",
        0x140 => "fmin.s",
        0x142 => "fmax.s",
        0x500 => "fle.s",
        0x502 => "flt.s",
        0x504 => "feq.s",
        0x600 => "fcvt.w.s",
        0x601 => "fcvt.wu.s",
        0x680 => "fcvt.s.w",
        0x681 => "fcvt.s.wu",
        _ => return None,
    })
}

fn decode_insn(w: u32) -> (String, ValueKind) {
    if w == 0x0000_0013 {
        return ("nop".to_string(), ValueKind::Normal);
    }
    let op = w & 0x7F;
    let rd = (w >> 7) & 0x1F;
    let f3 = (w >> 12) & 0x7;
    let rs1 = (w >> 15) & 0x1F;
    let rs2 = (w >> 20) & 0x1F;
    let f7 = (w >> 25) & 0x7F;

    let imm_i = sext(w >> 20, 12);
    let imm_s = sext(((w >> 25) << 5) | ((w >> 7) & 0x1F), 12);
    let imm_b = sext(
        (((w >> 31) & 1) << 12)
            | (((w >> 7) & 1) << 11)
            | (((w >> 25) & 0x3F) << 5)
            | (((w >> 8) & 0xF) << 1),
        13,
    );
    let imm_u = w >> 12;
    let imm_j = sext(
        (((w >> 31) & 1) << 20)
            | (((w >> 12) & 0xFF) << 12)
            | (((w >> 20) & 1) << 11)
            | (((w >> 21) & 0x3FF) << 1),
        21,
    );

    let r_d = reg_name(rd);
    let r_1 = reg_name(rs1);
    let r_2 = reg_name(rs2);

    let s = match op {
        0x33 => {
            let m = match (f3, f7) {
                (0, 0x00) => "add",
                (0, 0x20) => "sub",
                (1, 0x00) => "sll",
                (2, 0x00) => "slt",
                (3, 0x00) => "sltu",
                (4, 0x00) => "xor",
                (5, 0x00) => "srl",
                (5, 0x20) => "sra",
                (6, 0x00) => "or",
                (7, 0x00) => "and",
                _ => return (format!("?op33(0x{w:08x})"), ValueKind::Warn),
            };
            format!("{m} {r_d}, {r_1}, {r_2}")
        }
        0x13 => match f3 {
            0 => format!("addi {r_d}, {r_1}, {imm_i}"),
            2 => format!("slti {r_d}, {r_1}, {imm_i}"),
            3 => format!("sltiu {r_d}, {r_1}, {imm_i}"),
            4 => format!("xori {r_d}, {r_1}, {imm_i}"),
            6 => format!("ori {r_d}, {r_1}, {imm_i}"),
            7 => format!("andi {r_d}, {r_1}, {imm_i}"),
            1 if f7 == 0x00 => format!("slli {r_d}, {r_1}, {rs2}"),
            5 if f7 == 0x00 => format!("srli {r_d}, {r_1}, {rs2}"),
            5 if f7 == 0x20 => format!("srai {r_d}, {r_1}, {rs2}"),
            _ => return (format!("?op13(0x{w:08x})"), ValueKind::Warn),
        },
        0x03 | 0x0B => {
            let suf = if op == 0x0B { "s" } else { "" };
            let m = match f3 {
                0 => "lb",
                1 => "lh",
                2 => "lw",
                4 => "lbu",
                5 => "lhu",
                _ => return (format!("?ld(0x{w:08x})"), ValueKind::Warn),
            };
            format!("{m}{suf} {r_d}, {imm_i}({r_1})")
        }
        0x23 | 0x2B => {
            let suf = if op == 0x2B { "s" } else { "" };
            let m = match f3 {
                0 => "sb",
                1 => "sh",
                2 => "sw",
                _ => return (format!("?st(0x{w:08x})"), ValueKind::Warn),
            };
            format!("{m}{suf} {r_2}, {imm_s}({r_1})")
        }
        0x63 => {
            let m = match f3 {
                0 => "beq",
                1 => "bne",
                4 => "blt",
                5 => "bge",
                6 => "bltu",
                7 => "bgeu",
                _ => return (format!("?br(0x{w:08x})"), ValueKind::Warn),
            };
            format!("{m} {r_1}, {r_2}, {imm_b:+}")
        }
        0x37 => format!("lui {r_d}, 0x{imm_u:x}"),
        0x17 => format!("auipc {r_d}, 0x{imm_u:x}"),
        0x6F => format!("jal {r_d}, {imm_j:+}"),
        0x67 if f3 == 0 => format!("jalr {r_d}, {imm_i}({r_1})"),
        0x0F => match f3 {
            0 => "fence".to_string(),
            1 => "fence.i".to_string(),
            _ => return (format!("?fence(0x{w:08x})"), ValueKind::Warn),
        },
        0x53 => {
            let is_cvt = f7 == 0x60 || f7 == 0x68;
            let key = (f7 << 4) | (f3 << 1) | if is_cvt { rs2 & 1 } else { 0 };
            let Some(m) = decode_fpu_op(key) else {
                return (format!("?fp(0x{w:08x})"), ValueKind::Warn);
            };
            if is_cvt {
                format!("{m} {r_d}, {r_1}")
            } else {
                format!("{m} {r_d}, {r_1}, {r_2}")
            }
        }
        0x5B => {
            let coll_key = ((f7 & 0x3) << 3) | f3;
            let Some(m) = decode_coll_op(coll_key) else {
                return (format!("?coll(0x{w:08x})"), ValueKind::Warn);
            };
            match coll_key {
                0x08 => format!("coll.{m} {r_d}"),
                0x00 => format!("coll.{m} {r_d}, {r_2}"),
                _ => format!("coll.{m} {r_d}, {r_1}, {r_2}"),
            }
        }
        0x73 => match w {
            0x0000_0073 => "ecall".to_string(),
            0x0010_0073 => "ebreak".to_string(),
            _ => return (format!("?sys(0x{w:08x})"), ValueKind::Warn),
        },
        0x7B => "halt".to_string(),
        _ => return (format!("?0x{w:08x}"), ValueKind::Warn),
    };
    (s, ValueKind::Normal)
}

fn mailbox_reg_name(addr: u32) -> Option<&'static str> {
    Some(match addr {
        0x00 => "REG_ID",
        0x04 => "REG_STATUS",
        0x08 => "REG_CMD",
        0x0C => "REG_ARG0",
        0x10 => "REG_ARG1",
        0x14 => "REG_DATA",
        0x20 => "REG_NETCFG",
        0x24 => "REG_NETCTL",
        _ => return None,
    })
}

fn decode_cohort_mask(v: u32) -> String {
    if v == 0xFFFF {
        return "ALL(0123)".to_string();
    }
    let mut parts = Vec::with_capacity(4);
    for c in 0..4u32 {
        let m = (v >> (c * 4)) & 0xF;
        let mut s = String::with_capacity(4);
        for p in 0..4u32 {
            if (m & (1 << p)) != 0 {
                s.push(char::from(b'0' + p as u8));
            }
        }
        parts.push(format!("{c}:{{{s}}}"));
    }
    parts.join(" ")
}

fn decode_value(kind: SignalKind, v: u32) -> (String, ValueKind) {
    let ok = |s: &str| (s.to_string(), ValueKind::Normal);
    let unk = |v: u32| (format!("?0x{v:x}"), ValueKind::Warn);

    match kind {
        SignalKind::Insn => decode_insn(v),
        SignalKind::Opcode => match v {
            0x33 => ok("OP"),
            0x13 => ok("OP-IMM"),
            0x03 => ok("LOAD"),
            0x0B => ok("LOAD_S"),
            0x23 => ok("STORE"),
            0x2B => ok("STORE_S"),
            0x63 => ok("BRANCH"),
            0x6F => ok("JAL"),
            0x67 => ok("JALR"),
            0x37 => ok("LUI"),
            0x17 => ok("AUIPC"),
            0x0F => ok("FENCE"),
            0x5B => ok("COLL"),
            0x53 => ok("FP"),
            0x73 => ok("SYSTEM"),
            0x7B => ok("HALT"),
            _ => unk(v),
        },
        SignalKind::AluCtrl => match v {
            0x0 => ok("AUIPC"),
            0x1 => ok("ADD"),
            0x2 => ok("SUB"),
            0x3 => ok("XOR"),
            0x4 => ok("OR"),
            0x5 => ok("AND"),
            0x6 => ok("SLL"),
            0x7 => ok("SRL"),
            0x8 => ok("SRA"),
            0x9 => ok("SLT"),
            0xA => ok("SLTU"),
            0xB => ok("LUI"),
            _ => unk(v),
        },
        SignalKind::ImmSrc => match v {
            0 => ok("I-TYPE"),
            1 => ok("S-TYPE"),
            2 => ok("B-TYPE"),
            3 => ok("J-TYPE"),
            4 => ok("U-TYPE"),
            _ => unk(v),
        },
        SignalKind::WbSel => match v {
            0 => ok("ALU"),
            1 => ok("MEM"),
            2 => ok("PC+4"),
            3 => ok("COLL"),
            4 => ok("FPU"),
            _ => unk(v),
        },
        SignalKind::RegIdx => (format!("x{v}/{}", reg_name(v)), ValueKind::Normal),
        SignalKind::FpuOp => decode_fpu_op(v).map_or_else(|| unk(v), ok),
        SignalKind::CollOp => decode_coll_op(v).map_or_else(|| unk(v), ok),
        SignalKind::LsuLoadType => match v {
            0 => ok("LB"),
            1 => ok("LH"),
            2 => ok("LW"),
            4 => ok("LBU"),
            5 => ok("LHU"),
            _ => unk(v),
        },
        SignalKind::SdramState => match v {
            0 => ok("RESET"),
            1 => ok("ASSERT_CKE"),
            2 => ok("INIT_PRE_ALL"),
            3 => ok("INIT_REF0"),
            4 => ok("INIT_REF1"),
            5 => ok("INIT_MRS"),
            6 => ok("IDLE"),
            7 => ok("ACTIVATE"),
            8 => ok("PRE_BANK"),
            9 => ok("PRE_ALL"),
            10 => ok("REFRESH"),
            11 => ok("READ_CMD"),
            12 => ok("READ_L"),
            13 => ok("READ_H"),
            14 => ok("WRITE_L"),
            15 => ok("WRITE_H"),
            16 => ok("WAIT_STATE"),
            _ => unk(v),
        },
        SignalKind::SdramCmd4 => match v {
            0b0000 => ok("MRS"),
            0b0001 => ok("REF"),
            0b0010 => ok("PRE"),
            0b0011 => ok("ACT"),
            0b0100 => ok("WRITE"),
            0b0101 => ok("READ"),
            0b0111 => ok("NOP"),
            _ => unk(v),
        },
        SignalKind::SdramModelCmd3 => match v {
            0 => ok("LMR"),
            1 => ok("REF"),
            2 => ok("PRE"),
            3 => ok("ACT"),
            4 => ok("WRITE"),
            5 => ok("READ"),
            7 => ok("NOP"),
            _ => unk(v),
        },
        SignalKind::LsuState => match v {
            0 => ok("IDLE"),
            1 => ok("MEM"),
            2 => ok("RESP"),
            3 => ok("SPWAIT"),
            _ => unk(v),
        },
        SignalKind::FpuState => match v {
            0 => ok("IDLE"),
            1 => ok("M1"),
            2 => ok("M2"),
            3 => ok("S_A"),
            4 => ok("S_B"),
            _ => unk(v),
        },
        SignalKind::FpuKind => match v {
            0 => ok("NORM"),
            1 => ok("NAN"),
            2 => ok("INF"),
            3 => ok("ZERO"),
            _ => unk(v),
        },
        SignalKind::CollFpState => match v {
            0 => ok("FP_IDLE"),
            1 => ok("FP_W01"),
            2 => ok("FP_W23"),
            3 => ok("FP_WFIN"),
            4 => ok("FP_DONE"),
            _ => unk(v),
        },
        SignalKind::IcacheState => match v {
            0 => ok("STREAM"),
            1 => ok("MREQ"),
            _ => unk(v),
        },
        SignalKind::ArbGrant => match v {
            0 => ok("CORE0"),
            1 => ok("CORE1"),
            2 => ok("CORE2"),
            3 => ok("CORE3"),
            4 => ok("ICACHE"),
            _ => unk(v),
        },
        SignalKind::CohortMask => (decode_cohort_mask(v), ValueKind::Normal),
        SignalKind::MailboxState => match v {
            0 => ok("IDLE"),
            1 => ok("W_WAIT"),
            2 => ok("R_PRIME"),
            3 => ok("R_WAITDATA"),
            _ => unk(v),
        },
        SignalKind::MailboxRegAddr => mailbox_reg_name(v).map_or_else(|| unk(v), ok),
        SignalKind::MailboxErr => match v {
            0x00 => ok("OK"),
            0x01 => ("ERR_ILLEGAL".to_string(), ValueKind::Warn),
            0x02 => ("ERR_CMD_BUSY".to_string(), ValueKind::Warn),
            0x03 => ("ERR_DIR".to_string(), ValueKind::Warn),
            0x04 => ("ERR_ARG".to_string(), ValueKind::Warn),
            0x05 => ("ERR_FIFO".to_string(), ValueKind::Warn),
            0x06 => ("ERR_RUN".to_string(), ValueKind::Warn),
            0x10 => ("ERR_NO_XFER".to_string(), ValueKind::Warn),
            _ => unk(v),
        },
        SignalKind::HostSpiCmd => {
            let rw = if (v & 0x80) != 0 { "R" } else { "W" };
            let addr = v & 0x7F;
            match mailbox_reg_name(addr) {
                Some(r) => (format!("{rw}:{r}"), ValueKind::Normal),
                None => (format!("{rw}:0x{addr:02x}"), ValueKind::Warn),
            }
        }
        SignalKind::NetLinkOp => match v {
            0 => ok("OP_POLL"),
            1 => ok("OP_READ"),
            2 => ok("OP_WRITE"),
            3 => ok("OP_CFG"),
            _ => unk(v),
        },
        SignalKind::NetCoreAddr => match v {
            0 => ok("NET_ID"),
            1 => ok("NET_STATUS"),
            2 => ok("NET_TX_DATA"),
            3 => ok("NET_RX_DATA"),
            4 => ok("GPIO"),
            6 => ok("NET_CTRL"),
            _ => unk(v),
        },
        SignalKind::SwitchPortState => match v {
            0 => ok("IDLE"),
            1 => ok("CFG_WAIT"),
            2 => ok("POLL_WAIT"),
            3 => ok("READ_WAIT"),
            4 => ok("WRITE_WAIT"),
            _ => unk(v),
        },
    }
}

#[plugin_fn]
pub fn name() -> FnResult<String> {
    Ok("Fornax".to_string())
}

#[plugin_fn]
pub fn translates(variable: VariableMeta<(), ()>) -> FnResult<TranslationPreference> {
    Ok(classify(&variable)
        .map(|(_, pref)| pref)
        .unwrap_or(TranslationPreference::No))
}

#[plugin_fn]
pub fn variable_info(_variable: VariableMeta<(), ()>) -> FnResult<VariableInfo> {
    Ok(VariableInfo::String)
}

#[plugin_fn]
pub fn translate(
    TranslateParams { variable, value }: TranslateParams,
) -> FnResult<TranslationResult> {
    let Some((kind, _)) = classify(&variable) else {
        return Ok(TranslationResult {
            val: ValueRepr::String("?".to_string()),
            subfields: vec![],
            kind: ValueKind::Warn,
        });
    };

    value.handle_bits(|bits| {
        let v = u32::from_str_radix(&bits, 2).unwrap_or(0);
        let (s, k) = decode_value(kind, v);
        Ok(TranslationResult {
            val: ValueRepr::String(s),
            subfields: vec![],
            kind: k,
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_fornax_instructions() {
        assert_eq!(decode_insn(0x0000_0013).0, "nop");
        assert_eq!(decode_insn(0x0000_007B).0, "halt");
        // lws s0, 32(zero) -> rd=8, f3=2, rs1=0, imm=32, op=0x0B
        assert_eq!(decode_insn((32 << 20) | (2 << 12) | (8 << 7) | 0x0B).0, "lws s0, 32(zero)");
        // sbs s1, 34(zero) -> rs2=9, f3=0, rs1=0, imm=34 (hi=1, lo=2), op=0x2B
        assert_eq!(decode_insn((1 << 25) | (9 << 20) | (2 << 7) | 0x2B).0, "sbs s1, 34(zero)");
        // fmul.s a0, a1, a2 -> f7=0x08, rs2=12, rs1=11, f3=0, rd=10, op=0x53
        assert_eq!(decode_insn((0x08 << 25) | (12 << 20) | (11 << 15) | (10 << 7) | 0x53).0, "fmul.s a0, a1, a2");
        // fcvt.wu.s a0, a1 -> f7=0x60, rs2=1, rs1=11, f3=0, rd=10, op=0x53
        assert_eq!(decode_insn((0x60 << 25) | (1 << 20) | (11 << 15) | (10 << 7) | 0x53).0, "fcvt.wu.s a0, a1");
        // coll.fadd a0, a1, a2 -> f7=2, f3=0, op=0x5B
        assert_eq!(decode_insn((2 << 25) | (12 << 20) | (11 << 15) | (10 << 7) | 0x5B).0, "coll.fadd a0, a1, a2");
        // coll.core_id t0 -> f7=1, f3=0, rd=5, op=0x5B
        assert_eq!(decode_insn((1 << 25) | (5 << 7) | 0x5B).0, "coll.core_id t0");
        // fence.i
        assert_eq!(decode_insn((1 << 12) | 0x0F).0, "fence.i");
    }

    #[test]
    fn decodes_fsms_and_protocols() {
        assert_eq!(decode_value(SignalKind::SdramState, 7).0, "ACTIVATE");
        assert_eq!(decode_value(SignalKind::SdramCmd4, 0b0101).0, "READ");
        assert_eq!(decode_value(SignalKind::LsuState, 3).0, "SPWAIT");
        assert_eq!(decode_value(SignalKind::FpuState, 4).0, "S_B");
        assert_eq!(decode_value(SignalKind::CollFpState, 3).0, "FP_WFIN");
        assert_eq!(decode_value(SignalKind::ArbGrant, 4).0, "ICACHE");
        assert_eq!(decode_value(SignalKind::CohortMask, 0xFFFF).0, "ALL(0123)");
        assert_eq!(decode_value(SignalKind::CohortMask, 0xEEE1).0, "0:{0} 1:{123} 2:{123} 3:{123}");
        assert_eq!(decode_value(SignalKind::HostSpiCmd, 0x84).0, "R:REG_STATUS");
        assert_eq!(decode_value(SignalKind::HostSpiCmd, 0x08).0, "W:REG_CMD");
        assert_eq!(decode_value(SignalKind::NetLinkOp, 2).0, "OP_WRITE");
        assert_eq!(decode_value(SignalKind::NetCoreAddr, 2).0, "NET_TX_DATA");
    }
}
