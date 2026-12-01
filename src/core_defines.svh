//-----------------------------------------------------------------------------
// core_defines.svh
//
// RV32I opcode / funct3 / funct7 encodings and per-instruction match
// constants. SystemVerilog-compatible (`include from .sv files).
//
// Instruction field layout (RV32, all instructions 32 bits):
//   bits  [6:0]   opcode
//   bits  [14:12] funct3
//   bits  [31:25] funct7
//   R-type:  funct7 | rs2 | rs1 | funct3 | rd | opcode
//   I-type:  imm[11:0] | rs1 | funct3 | rd | opcode
//   S-type:  imm[11:5] | rs2 | rs1 | funct3 | imm[4:0] | opcode
//   B-type:  imm[12].. | rs2 | rs1 | funct3 | imm[10:5] | opcode
//   U-type:  imm[31:12] | rd | opcode
//   J-type:  imm[20].. | rd | opcode
//-----------------------------------------------------------------------------
`ifndef CORE_DEFINES_SVH
`define CORE_DEFINES_SVH

//-----------------------------------------------------------------------------
// Word width (RV32)
//-----------------------------------------------------------------------------
`define DATA_WIDTH 32

//-----------------------------------------------------------------------------
// Immediate extender sources (extend.sv)
//-----------------------------------------------------------------------------
`define IMMSRC_ITYPE 3'h0
`define IMMSRC_STYPE 3'h1
`define IMMSRC_BTYPE 3'h2
`define IMMSRC_JTYPE 3'h3
`define IMMSRC_UTYPE 3'h4

//-----------------------------------------------------------------------------
// Opcode field [6:0]
//-----------------------------------------------------------------------------
`define OP_OP            7'h33
`define OP_OPIMM         7'h13
`define OP_LOAD          7'h03
`define OP_LOAD_S        7'h0B    // Scratchpad load  (custom-0: LBS, LHS, LWS, LBUS, LHUS)
`define OP_STORE         7'h23
`define OP_STORE_S       7'h2B    // Scratchpad store (custom-1: SBS, SHS, SWS)
`define OP_BRANCH        7'h63
`define OP_JAL           7'h6F
`define OP_JALR          7'h67
`define OP_LUI           7'h37
`define OP_AUIPC         7'h17
`define OP_FENCE         7'h0F
`define OP_COLL          7'h5B    // Fast interconnect collectives (custom-2)
`define OP_FP            7'h53    // Zfinx single-precision FP (operands in x0-x31)
`define OP_SYSTEM        7'h73
`define OP_HALT          7'h7B    // dedicated halt (custom-3): 0x0000007B

//-----------------------------------------------------------------------------
// funct3 field [14:12]  (per opcode where applicable)
//
// LOAD (OP_LOAD) / SCRATCHPAD LOAD (OP_LOAD_S):
`define F3_LOAD_B        3'h0    // LB  / LBS
`define F3_LOAD_H        3'h1    // LH  / LHS
`define F3_LOAD_W        3'h2    // LW  / LWS
`define F3_LOAD_BU       3'h4    // LBU / LBUS
`define F3_LOAD_HU       3'h5    // LHU / LHUS
`define F3_LOAD_BS       3'h0    // LBS
`define F3_LOAD_HS       3'h1    // LHS
`define F3_LOAD_WS       3'h2    // LWS
`define F3_LOAD_BUS      3'h4    // LBUS
`define F3_LOAD_HUS      3'h5    // LHUS
//
// OP-IMM:
`define F3_IMM_ADD       3'h0    // ADDI
`define F3_IMM_SLL       3'h1    // SLLI
`define F3_IMM_SLT       3'h2    // SLTI
`define F3_IMM_SLTU      3'h3    // SLTIU
`define F3_IMM_XOR       3'h4    // XORI
`define F3_IMM_SR        3'h5    // SRLI / SRAI (see F7)
`define F3_IMM_OR        3'h6    // ORI
`define F3_IMM_AND       3'h7    // ANDI
//
// STORE (OP_STORE) / SCRATCHPAD STORE (OP_STORE_S):
`define F3_STORE_B        3'h0    // SB / SBS
`define F3_STORE_H        3'h1    // SH / SHS
`define F3_STORE_W        3'h2    // SW / SWS
`define F3_STORE_BS       3'h0    // SBS
`define F3_STORE_HS       3'h1    // SHS
`define F3_STORE_WS       3'h2    // SWS
//
// BRANCH:
`define F3_BRANCH_BEQ     3'h0
`define F3_BRANCH_BNE     3'h1
`define F3_BRANCH_BLT     3'h4
`define F3_BRANCH_BGE     3'h5
`define F3_BRANCH_BLTU    3'h6
`define F3_BRANCH_BGEU    3'h7
//
// OP:
`define F3_OP_ADD        3'h0    // ADD / SUB (see F7)
`define F3_OP_SLL        3'h1
`define F3_OP_SLT        3'h2
`define F3_OP_SLTU       3'h3
`define F3_OP_XOR        3'h4
`define F3_OP_SR         3'h5    // SRL / SRA (see F7)
`define F3_OP_OR         3'h6
`define F3_OP_AND        3'h7
//
// FP (OP_FP = 7'h53, Zfinx):
`define F7_FP_ADD        7'h00    // FADD.S
`define F7_FP_SUB        7'h04    // FSUB.S
`define F7_FP_MUL        7'h08    // FMUL.S
`define F7_FP_SGNJ       7'h10    // FSGNJ / FSGNJN / FSGNJX (funct3 selects)
`define F7_FP_MIN        7'h14    // FMIN.S / FMAX.S (funct3 selects)
`define F7_FP_CMP        7'h50    // FLE.S / FLT.S / FEQ.S (funct3 selects)
`define F7_FP_F2I        7'h60    // FCVT.W.S / FCVT.WU.S (rs2[0] selects)
`define F7_FP_I2F        7'h68    // FCVT.S.W / FCVT.S.WU (rs2[0] selects)
//
// SYSTEM:
`define F3_SYS_ECALL     3'h0    // ECALL / EBREAK (see imm)
`define F3_SYS_CSRR       3'h2    // CSRRW / CSRRS / CSRRC
`define F3_SYS_CSRI       3'h2    // CSRRWI / CSRRSI / CSRRCI
//
// FENCE (OP_FENCE):
`define F3_FENCE         3'h0    // FENCE
`define F3_FENCE_I       3'h1    // FENCE.I

//-----------------------------------------------------------------------------
// funct7 field [31:25]
//-----------------------------------------------------------------------------
`define F7_ZERO          7'h00
`define F7_SUB_SRA       7'h20    // SUB (with F3_OP_ADD), SRA (with F3_OP_SR)
`define F7_SRAI          7'h20    // SRAI
`define F7_SLLI_RV32     7'h00    // SLLI in RV32 (imm[5] must be 0)
`define F7_SRLI          7'h00

//-----------------------------------------------------------------------------
// SYSTEM: imm[31:20] — csr select (all 0 => ECALL/EBREAK)
//-----------------------------------------------------------------------------
`define SYS_IMM_NONE     12'h000  // ECALL / EBREAK
`define SYS_IMM_ECALL    12'h000
`define SYS_IMM_EBREAK   12'h000
`define SYS_IMM_CSRRW    12'h001  // csr[1:0] select CSRRW vs CSRRWI
`define SYS_IMM_CSRRS    12'h002
`define SYS_IMM_CSRRC    12'h003
`define SYS_IMM_CSRRWI   12'h005
`define SYS_IMM_CSRRSI   12'h006
`define SYS_IMM_CSRRCI   12'h007

//-----------------------------------------------------------------------------
// Convenience: {funct7, funct3} pair for R-type decode (10 bits)
//-----------------------------------------------------------------------------
`define RTYPE_ADD      {`F7_ZERO,    `F3_OP_ADD}
`define RTYPE_SUB      {`F7_SUB_SRA, `F3_OP_ADD}
`define RTYPE_SLL      {`F7_ZERO,    `F3_OP_SLL}
`define RTYPE_SLT      {`F7_ZERO,    `F3_OP_SLT}
`define RTYPE_SLTU     {`F7_ZERO,    `F3_OP_SLTU}
`define RTYPE_XOR      {`F7_ZERO,    `F3_OP_XOR}
`define RTYPE_SRL      {`F7_ZERO,    `F3_OP_SR}
`define RTYPE_SRA      {`F7_SUB_SRA, `F3_OP_SR}
`define RTYPE_OR       {`F7_ZERO,    `F3_OP_OR}
`define RTYPE_AND      {`F7_ZERO,    `F3_OP_AND}

//-----------------------------------------------------------------------------
// ALU CTRL: ALU Control
//-----------------------------------------------------------------------------
`define ALU_CTRL_WIDTH            4
`define ALU_CTRL_AUIPC            4'h0
`define ALU_CTRL_ADD_ADDI         4'h1
`define ALU_CTRL_SUB              4'h2
`define ALU_CTRL_XOR_XORI         4'h3
`define ALU_CTRL_OR_ORI           4'h4
`define ALU_CTRL_AND_ANDI         4'h5
`define ALU_CTRL_SLL_SLLI         4'h6
`define ALU_CTRL_SRL_SRLI         4'h7
`define ALU_CTRL_SRA_SRAI         4'h8
`define ALU_CTRL_SLT_SLTI         4'h9
`define ALU_CTRL_SLTU_SLTIU       4'hA
`define ALU_CTRL_LUI              4'hB

//-----------------------------------------------------------------------------
// FP control: fpu_op = {funct7[5:0], funct3, rs2[0]} (rs2[0] picks W vs WU in fcvt;
// funct7[5] needed to separate FMIN 0x14 from FCMP 0x50)
//-----------------------------------------------------------------------------
`define FP_OP_WIDTH          11
`define FP_ADD               11'h000
`define FP_SUB               11'h040
`define FP_MUL               11'h080
`define FP_SGNJ              11'h100
`define FP_SGNJN             11'h102
`define FP_SGNJX             11'h104
`define FP_MIN               11'h140
`define FP_MAX               11'h142
`define FP_FLE               11'h500
`define FP_FLT               11'h502
`define FP_FEQ               11'h504
`define FP_F2IW              11'h600
`define FP_F2IWU             11'h601
`define FP_I2FW              11'h680
`define FP_I2FWU             11'h681
`define FP_CANON_NAN         32'h7FC00000

// FMUL.S hardware policy: define FPU_HW_MUL to build the chunked 24x24
// multiplier into each core's FPU (fmul = 5-cycle HW op). If undefined,
// FMUL.S decodes as an illegal no-op and all FPU instances are built
// without a multiplier (ENABLE_MUL=0, ~50k um2/core smaller).
`define FPU_HW_MUL

// Net hardware policy: define NET_RING_EN to instantiate the v3 off-chip-
// switch NI (net_ni.sv, NET_SWITCH_PLAN.md, link pads 43-46). NET_RING.md
// remains the forwarding-semantics reference. If undefined, the NI is not
// built (NET-window accesses complete immediately with 0, same contract as
// legacy no-hostif slots; HALT quiescence is instant) and the link pads
// become dead inputs.
`define NET_RING_EN
`ifdef FPU_HW_MUL
  `define FPU_ENABLE_MUL 1
`else
  `define FPU_ENABLE_MUL 0
`endif

//-----------------------------------------------------------------------------
// Writeback mux select (ctlpath.sv / backend.sv)
//-----------------------------------------------------------------------------
`define WB_SEL_ALU  3'd0
`define WB_SEL_MEM  3'd1
`define WB_SEL_PC4  3'd2
`define WB_SEL_COLL 3'd3
`define WB_SEL_FPU  3'd4

//-----------------------------------------------------------------------------
// Fast Interconnect Collective Operations (OP_COLL = 7'h5B, custom-2)
//   coll_op = {funct7[0], funct3[2:0]}
//   rs1     = 32-bit input operand contributed by this core
//   rs2[3:0]= 4-bit participating core mask (4'b0000 => 4'b1111 all 4 cores)
//   rs2[5:4]= 2-bit source/root core index (for SHUFFLE / SCATTER_B)
//-----------------------------------------------------------------------------
// coll_op = {funct7[1:0], funct3}; funct7[1] = 0 keeps all legacy ops unchanged
`define COLL_OP_WIDTH     5
`define COLL_BARRIER      5'h00
`define COLL_ADD          5'h01
`define COLL_MAX          5'h02
`define COLL_MIN          5'h03
`define COLL_XOR          5'h04
`define COLL_OR           5'h05
`define COLL_AND          5'h06
`define COLL_SHUFFLE      5'h07
`define COLL_CORE_ID      5'h08
`define COLL_BALLOT       5'h09
`define COLL_MAXU         5'h0A
`define COLL_MINU         5'h0B
`define COLL_ALLGATHER_B  5'h0C
`define COLL_SCATTER_B    5'h0D
`define COLL_FADD         5'h10  // FP sum over mask (funct7[1:0] = 2'b10)
`define COLL_FMAX         5'h12  // FP max over mask
`define COLL_FMIN         5'h13  // FP min over mask

//-----------------------------------------------------------------------------
// Instruction list (complete RV32I base ISA, 40 instructions)
//-----------------------------------------------------------------------------
// Register-register ALU (R-type)
//   ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND
// Immediate arithmetic/shift (I-type)
//   ADDI, SLTI, SLTIU, XORI, ORI, ANDI, SLLI, SRLI, SRAI
// Load (I-type)
//   LB, LH, LW, LBU, LHU
// Scratchpad Load (I-type, OP_LOAD_S)
//   LBS, LHS, LWS, LBUS, LHUS
// Store (S-type)
//   SB, SH, SW
// Scratchpad Store (S-type, OP_STORE_S)
//   SBS, SHS, SWS
// Branch (B-type)
//   BEQ, BNE, BLT, BGE, BLTU, BGEU
// Jump (J / I-type)
//   JAL, JALR
// Upper immediate
//   LUI, AUIPC
// Synchronization / control (I-type)
//   FENCE, ECALL, EBREAK
// Zfinx FP (OP_FP)
//   FADD.S, FSUB.S, FMUL.S, FSGNJ.S/N/X, FMIN.S, FMAX.S, FLE.S, FLT.S, FEQ.S,
//   FCVT.W.S, FCVT.WU.S, FCVT.S.W, FCVT.S.WU
// FP collectives (OP_COLL, funct7[1]=1)
//   COLL.FADD, COLL.FMAX, COLL.FMIN
`endif // CORE_DEFINES_SVH
