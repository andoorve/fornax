# Stress Test 3: Self-modifying code + FENCE.I across 4 cores.
# Pass 1: all 4 cores execute patch_site (addi x10, x0, 1) so the cache line
#         is guaranteed warm in the shared I$.
# Core 0 overwrites patch_site in SDRAM bank 0 with `addi x10, x0, 99`
# (0x0630_0513) and executes `fence.i`; all 4 cores sync at coll.barrier and
# re-execute patch_site.
# Expected: x10 == 0x63 (99) and SDRAM 0x400 == 0x63 on ALL 4 cores (0x404 == 1
# recording pass-1 value).

        coll.core_id x1
        addi    x11, x0, 0              # pass counter (0 -> 1)

run_patch:
        auipc   x5, 0                   # x5 = PC of this auipc
        addi    x5, x5, 8               # x5 = byte address of patch_site (+8)
patch_site:
        addi    x10, x0, 1              # pass 1: x10=1; overwritten -> addi x10, x0, 99
        bne     x11, x0, done_smc

        # End of pass 1: save pass-1 value in x12, Core 0 patches bank 0 + fence.i
        addi    x12, x10, 0
        addi    x11, x0, 1
        bne     x1, x0, wait_patch
        lui     x6, 0x06300
        addi    x6, x6, 0x513           # 0x0630_0513 = addi x10, x0, 99
        sw      x6, 0(x5)               # overwrite patch_site in SDRAM bank 0
        fence.i                         # flush shared I$
wait_patch:
        coll.barrier x7                 # ensure patch + fence.i complete before pass 2
        beq     x0, x0, run_patch

done_smc:
        sw      x10, 0x400(x0)          # must be 0x63 (99) on all 4 cores!
        sw      x12, 0x404(x0)          # must be 0x01 (pass 1) on all 4 cores!
        halt
