MASK32 = 0xFFFF_FFFF


def update(
    vld_r_prev: bool,
    inflight_vld_r_prev: bool,
    addr_ahead_r_prev: bool,
    imem_addr_r_prev: int,
    pc_r_prev: int,
    inst_r_prev: int,
    rst_n: bool,
    stall: bool,
    branch_taken: bool,
    branch_target: int,
    imem_rdata: int,
    imem_ready: bool,
    reset_vector: int = 0x0000_0000,
):
    """Single-cycle state update matching src/fetch.sv."""
    if not rst_n:
        return (
            False,                      # vld_r
            False,                      # inflight_vld_r
            False,                      # addr_ahead_r
            reset_vector & MASK32,      # imem_addr_r
            reset_vector & MASK32,      # pc_r
            0x0000_0013,                # inst_r
        )

    can_accept = not (vld_r_prev and stall)
    inst_latch_en = bool(imem_ready and can_accept and inflight_vld_r_prev)

    if not imem_ready:
        imem_addr_nobr = imem_addr_r_prev & MASK32
    elif can_accept:
        imem_addr_nobr = (imem_addr_r_prev + 4) & MASK32
    else:
        imem_addr_nobr = (pc_r_prev + 4) & MASK32

    pc_nobr = ((pc_r_prev + 4) & MASK32) if (vld_r_prev and not stall) else (pc_r_prev & MASK32)

    inst_r = (imem_rdata & MASK32) if inst_latch_en else (inst_r_prev & MASK32)
    imem_addr_r = (branch_target & MASK32) if branch_taken else imem_addr_nobr
    pc_r = (branch_target & MASK32) if branch_taken else pc_nobr
    vld_r = (not branch_taken) and (inst_latch_en or not can_accept)

    if branch_taken:
        inflight_vld_r = False
        addr_ahead_r = False
    elif imem_ready:
        if not can_accept:
            inflight_vld_r = not addr_ahead_r_prev
            addr_ahead_r = False
        else:
            inflight_vld_r = addr_ahead_r_prev == inflight_vld_r_prev
            addr_ahead_r = (not inflight_vld_r_prev) or addr_ahead_r_prev
    else:
        inflight_vld_r = bool(inflight_vld_r_prev)
        addr_ahead_r = bool(addr_ahead_r_prev)

    return vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r

if __name__ == "__main__":
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 0, 0, 0, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 0, 0, 0, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 5, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 7, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 11, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 13, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 0, 0, 5, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 17, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 1, 0, 15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 0, 0, 5, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 19, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 22, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, 24, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, 25, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 0, 0, -6, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, 22, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 0, 0, -6, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, -9, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 1, -6, 0x4c
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, -12, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 0, 0, -13, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 0, 1, -13, 0x1c
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, -13, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, -13, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, -13, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 1, 0, -18, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 1, 0, -15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 1, 1, 0, -15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, -15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, -15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, -15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
    imem_ready, stall, branch_taken, imem_rdata, branch_target = 0, 1, 0, -15, 0
    vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r = update(vld_r, inflight_vld_r, addr_ahead_r, imem_addr_r, pc_r, inst_r,
                                                                            1, stall, branch_taken, branch_target, imem_rdata, imem_ready)
    print(int(inflight_vld_r), int(addr_ahead_r), int(vld_r), hex(imem_addr_r), hex(pc_r), hex(inst_r))
