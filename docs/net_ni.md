# `net_ni.sv` — Off-Chip Switch Network Interface

**Source file:** `src/net_ni.sv` (paired with [`net_spi_slave.sv`](net_spi_slave.md) for the async SPI Mode-0 front-end & CDC)
**Clock domain:** `clk` (pure single-clock 2× chip clock)

---

## 1. The Big Idea

Fornax connects to an off-chip SPI switch (`switch/spi_mport.sv` + `switch/switch_top.sv`) for multi-chip message passing. The die stores **zero routing tables** — instead, the switch acts as the **SPI master** (via [`net_spi_slave.sv`](net_spi_slave.md)) and polls/drains/fills 4 per-core TX buffers and 4 per-core RX queues inside `net_ni.sv`:
1. **Core TX:** A core checks `NET_STATUS.tx_free == 1`, writes `2 + LEN` words (header + source + `0..6` payload words) to `NET_TX_DATA` (`0xF000_0008`), and stops (`tx_free` immediately drops to `0` until the switch finishes draining the packet).
2. **Switch Drain (`OP_READ`):** The switch polls (`OP_POLL`) or watches `bidir[44]` (`net_tx_rdy`), drains the queued buffer with `OP_READ` while `net_ni` computes and appends a trailing **CRC-16/CCITT-FALSE** word on the fly, then routes the packet off-chip.
3. **Switch Delivery (`OP_WRITE`) & Core RX:** The switch writes incoming packets to destination chips with `OP_WRITE` (supporting 4-core multicast via `w_msk[3:0]`); receiving cores poll `NET_STATUS.rx_avail` and pop words from `NET_RX_DATA` (`0xF000_000C`).

---

## 2. Parameters & Port Interface (`MAX_PAYLOAD_WORDS = 6` → `BUF_WORDS = 8`)

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk` | — | Pure single-clock 2× domain |
| `cs_active_i`, `fr_*`, `wd_*`, `lat_*`, `rx_word_i`, `tx_word_o` | in/out | — | `clk` | `0` | Connected directly to [`net_spi_slave`](net_spi_slave.md) |
| `core_req/id/we/addr/wdata`, `core_rdata/ready` | in/out | 1/2/1/3/32 / 32/1 | `clk` | `0` | Core MMIO port from `chip_core` 1:2 NET bridge |
| `quiesce_i`, `quiescent_o` | in / out | 1 each | `clk` | `0` | Post-HALT cleanup trigger (`net_cleanup_q`) and drained status |
| `host_we/sel/wdata`, `cfg_rdata`, `ctrl_rdata` | in/out | 1/1/32 / 32/32 | `clk` | `0` | Sideband from `mailbox` (`host_sel=1` writes `net_enable`; `0→1` clears `link_errs`) |
| `gpio_in_i`, `gpio_out_o`, `gpio_oe_o`, `tx_rdy_o` | in/out | 1 each | `clk` | `0` | West pads: `bidir[43]` GPIO (2-FF synced input) and `bidir[44]` `\|tx_elig` |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/net_ni.sv`)

### 3.1 Eligibility (`tx_elig`), Round-Robin Picker & `OP_POLL` Status Word

```systemverilog
  assign tx_elig[gi] = net_enable && link_ok && t_queued[gi] && (t_age[gi] >= ARB_AGE_W);
  ...
  wire [10:0] pick_pending = tx_pick_v ? (11'd3 + 11'(t_len[tx_pick])) : 11'd0;
  wire [31:0] status_word  = {13'b0, net_enable, link_ok, ~q_full, tx_pick, pick_pending};
```
- **Why `t_age[gi] >= 16` (`LOC_ARB_AGE`)?** Gives software a 16-`clk` push-quiet window after completing a packet to deliberately overwrite/restart it by re-pushing a MAGIC word 0 before `OP_READ` can claim the buffer.
- `tx_rdy_q <= |tx_elig` drives `bidir[44]` (`net_tx_rdy`) as a registered switch wake hint.
- `status_word` reports `~q_full[3:0]` (which cores have **free** RX slots — switch backpressure!) plus the RR-selected `tx_pick` and its wire word count `3 + t_len` (HDR + SRC + `LEN` payload + CRC).

### 3.2 Frame Edges, `wd_evt_i` Dispatch & `fr_valid` Late-Word Protection

```systemverilog
  if (fr_start_i) fr_valid <= 1'b0;
  if (fr_end_i || (fr_start_i && op_active)) begin
    if (op == OP_READ && op_active && !s_null && !rd_done) begin
      t_sending[s_core] <= 1'b0;
      t_cnt[s_core]     <= '0;
    end
    op_active <= 1'b0; xc_word <= 32'd0; lat_p1 <= 1'b0; lat_p2 <= 1'b0;
  end
```
- **Aborted `OP_READ` cleanup:** If the switch raises `cs_n_i` mid-`OP_READ` before `rd_done`, `t_sending[s_core]` and `t_cnt[s_core]` clear cleanly so Core `s_core` is never permanently stuck with `tx_free == 0`!
- **Word 0 (`wd_idx_i == 0`):** Only starts an op if `cs_active_i == 1`. On `OP_READ`, if `tx_pick_v == 1`, claims `tx_pick` (`t_queued <= 0, t_sending <= 1, rr_ptr <= tx_pick + 1, s_total_q <= pick_pending, tx_crc <= 16'hFFFF`) and stages word 0 with **forced `MAGIC = 2'b10`** (`{2'b10, t_buf[tx_pick][0][29:0]}`) into both `xc_word` and `sent_word`! If `!tx_pick_v`, sets `s_null <= 1` and streams `0` (switch MAGIC check rejects cleanly).
- **Words `2+` keyed on `fr_valid` (NOT `op_active`):** Because `fr_valid` stays `1` across `fr_end_i` until the next `fr_start_i`, a final `wd_evt_i` emerging from `net_spi_slave`'s 2-FF `wd_sync` 1 `clk` after `fr_end_i` still commits `OP_WRITE` or `OP_CFG`!

### 3.3 `OP_WRITE` Multicast Assembly & `w_committed` Guard

```systemverilog
  if (w_dcnt == 11'd0) begin
    w_bad <= (rx_word_i[31:30] != 2'b10) || (rx_word_i[9:0] > MAXP_W);
    w_len <= rx_word_i[9:0];
    w_msk <= rx_word_i[13:10];
    ... // store word 0 into every q_buf[c][0] where rx_word_i[10+c] && net_enable && link_ok && !quiesce_i && !q_full[c]
  end else if (!w_bad && !w_committed && (w_dcnt <= 11'(w_len) + 11'd1)) begin
    ... // store words 1..LEN+1
    if (w_dcnt == 11'(w_len) + 11'd1) begin
      w_committed <= 1'b1;
      for (int c = 0; c < NUM_CORES; c++)
        if (w_msk[c] && net_enable && link_ok && !quiesce_i && !q_full[c]) begin
          q_full[c] <= 1'b1;
          q_len[c]  <= BUF_CNT_W'(11'(w_len) + 11'd2);
          if (q_rem[c] == '0) q_rem[c] <= BUF_CNT_W'(11'(w_len) + 11'd2);
        end
    end
  end
```
- **Why `w_committed` matters:** On slow `sclk` (e.g., 10 MHz), a fast core can see `q_full[c] == 1` right after word `LEN + 1` and pop all words *while the trailing CRC word is still shifting in*. `w_committed == 1` guarantees the packet can never be committed a second time!
- **Why `if (q_rem[c] == '0)`:** Per `NET_RING.md §6`, an over-read desync persists until software resyncs; normal cores always have `q_rem == 0` when `q_full == 0`.

### 3.4 2-Stage `lat_evt_i` Pipeline for `OP_READ` + CRC-16/CCITT-FALSE

```systemverilog
  if (lat_evt_i && op_active && (op == OP_READ) && !rd_done) begin
    lat_p1 <= 1'b1; lat_idx_p1 <= lat_idx_i;             // Stage 1: register CDC index
  end
  if (lat_p1 && ... && (lat_idx_p1 >= 8'd2)) begin        // Stage 2: mux t_buf + fold CRC-16
    lat_p2 <= 1'b1;
    if (s_null)                               lat_act_p2 <= LA_NULL;
    else if ({3'b0, lat_idx_p1} < s_total_q)  begin lat_act_p2 <= LA_WORD; lat_word_p2 <= t_buf[s_core][lat_idx_p1-1]; lat_crc_p2 <= crc_step32(tx_crc, sent_word); end
    else if ({3'b0, lat_idx_p1} == s_total_q) begin lat_act_p2 <= LA_CRC;  lat_crc_p2 <= crc_step32(tx_crc, sent_word); end
    else                                      lat_act_p2 <= LA_DONE;
  end
  if (lat_p2 && ...) begin                                // Publish: update xc_word / tx_crc / rd_done
    case (lat_act_p2)
      LA_WORD: begin xc_word <= lat_word_p2; tx_crc <= lat_crc_p2; sent_word <= lat_word_p2; end
      LA_CRC:  xc_word <= {lat_crc_p2, 16'h0};
      LA_DONE: begin xc_word <= 32'h0; t_sending[s_core] <= 1'b0; t_cnt[s_core] <= '0; rd_done <= 1'b1; end
    endcase
  end
```
- **Why 2 pipeline stages?** Combining CDC `lat_idx_i`, 4×8×32-bit `t_buf` muxing, and a 32-bit unrolled `crc_step32` (poly `0x1021`) in one 25 ns `clk` cycle would violate 40 MHz setup. Splitting into `lat_p1 → lat_p2 → publish` takes just **3 `clk` cycles** — well inside the 32-`sclk` word window!

### 3.5 Core TX Push State Machine & Overwrite Protection (`NET_TX_DATA`, offset 2)

```systemverilog
  if (cp_accept && core_we && (core_addr == 3'd2) &&
      !t_sending[core_id] && !(rd_start_now && (tx_pick == core_id))) begin
    if (!t_queued[core_id]) begin
      if (t_cnt[core_id] == '0) begin
        if (core_wdata[9:0] <= MAXP_W) begin
          t_len[core_id] <= core_wdata[9:0]; t_buf[core_id][0] <= core_wdata;
          t_cnt[core_id] <= CNT_ONE;         t_age[core_id]    <= 5'd0;
        end
      end else if (t_cnt[core_id] <= BUF_CNT_W'(BUF_LAST)) begin
        t_buf[core_id][t_cnt[core_id][BUF_IDX_W-1:0]] <= core_wdata;
        t_cnt[core_id] <= t_cnt[core_id] + 1'b1;
        t_age[core_id] <= 5'd0;
        if (t_cnt[core_id] == BUF_CNT_W'(t_len[core_id]) + CNT_ONE)
          t_queued[core_id] <= 1'b1;
      end
    end else if ((core_wdata[31:30] == 2'b10) && (core_wdata[9:0] <= MAXP_W)) begin
      t_queued[core_id] <= 1'b0; t_len[core_id] <= core_wdata[9:0];
      t_buf[core_id][0] <= core_wdata; t_cnt[core_id] <= CNT_ONE; t_age[core_id] <= 5'd0;
    end
  end
```
Walk through **every single branch** — this explains exactly how a core writes a full packet and stops before overwriting it:
1. **Normal push (`!t_queued && !t_sending`):**
   - `t_cnt == 0`: word 0 (`HDR`) latches `t_len = core_wdata[9:0]` (ignored if `> 6`), stores `t_buf[0]`, sets `t_cnt <= 1`.
   - `t_cnt == 1 .. t_len`: stores `SRC` and payload words `0 .. LEN-2`, incrementing `t_cnt`.
   - `t_cnt == t_len + 1` (final payload word!): stores `t_buf[t_len + 1]` and **sets `t_queued[c] <= 1`**!
2. **How software knows to stop:** `NET_STATUS[1]` (`tx_free = ~(t_queued[c] | t_sending[c])`) drops **`1 → 0`** immediately on that final word, and stays `0` until `OP_READ` reaches `LA_DONE` (`t_sending <= 0, t_cnt <= 0`).
3. **What happens if software writes `NET_TX_DATA` while `tx_free == 0`:**
   - While `t_queued == 1 && !t_sending`: non-MAGIC writes (`[31:30] != 2'b10`) are **ignored**; a valid MAGIC header (`2'b10` & `LEN <= 6`) intentionally **cancels and restarts** the packet (`t_queued <= 0, t_cnt <= 1, t_age <= 0`).
   - On the exact cycle `OP_READ` claims `core_id` (`rd_start_now && tx_pick == core_id`) or while `t_sending[core_id] == 1`: **every** write is **strictly ignored** so an in-flight packet can never be corrupted!

### 3.6 Core MMIO Map, GPIO & Quiescence

| `core_addr` | Offset | Name | R/W | Contents |
|---|---|---|---|---|
| `3'd0` | `0x00` | `NET_ID` | R | `{id_board[15:0], id_rank[15:0]}` |
| `3'd1` | `0x04` | `NET_STATUS` | R | `{8'b0, link_errs[7:0], 13'b0, link_ok, ~(t_queued\|t_sending), q_full[c]}` |
| `3'd2` / `3'd3` | `0x08` / `0x0C` | `NET_TX_DATA` / `NET_RX_DATA` | W / R | Per-core TX push / RX pop |
| `3'd4` / `3'd6` | `0x10` / `0x18` | `GPIO` / `NET_CTRL` | R/W / R | `bidir[43]` (`W:{OE,OUT}`, `R:{IN,OE,OUT}`, preserved across `CMD_HALT`) / `{31'b0, net_enable}` |

`quiescent_o = quiesce_i && cleanup_done_q && !core_req && !cp_busy && !(|t_queued) && !(|t_sending) && !(op_active && (op == OP_READ) && !s_null)`: ongoing switch `OP_POLL`/`OP_CFG`/`s_null`/discarded `OP_WRITE` frames never flap `quiescent_o` back to `0`.

---

## 4. Deep Cycle-by-Cycle Worked Trace: `OP_READ` (`LEN = 2`, `s_total_q = 5`) Through `lat_p1 / lat_p2` + CRC-16

```
  Switch Word :  w0 (CMD=1)   w1 (bubble)     w2 (HDR)         w3 (SRC)         w4 (P0)          w5 (P1)          w6 (CRC)
  ------------+--------------+---------------+----------------+----------------+----------------+----------------+----------------
  wd_evt_i    :  ▲ idx=0      ▲ idx=1
                 xc<=HDR      (bubble)
                 sent<=HDR
                 tx_crc=FFFF
  lat_evt_i   :               ▲ idx=2         ▲ idx=3          ▲ idx=4          ▲ idx=5          ▲ idx=6
                              (HDR latched!)  (SRC latched!)   (P0 latched!)    (P1 latched!)    (CRC latched!)
  lat_p1      :                 [idx=2]         [idx=3]          [idx=4]          [idx=5]          [idx=6]
  lat_p2      :                   [LA_WORD:       [LA_WORD:        [LA_WORD:        [LA_CRC:         [LA_DONE]
                                   t_buf[1]=SRC,   t_buf[2]=P0,     t_buf[3]=P1,     fold P1 into
                                   fold HDR]       fold SRC]        fold P0]         final CRC!]
  publish     :                     xc<=SRC         xc<=P0           xc<=P1           xc<={CRC,0}      t_sending<=0,
                                    sent<=SRC       sent<=P0         sent<=P1                          t_cnt<=0,
                                    tx_crc<=c0      tx_crc<=c1       tx_crc<=c2                        rd_done<=1!
```

---

## 5. Verification & Waveform Tour

- **`tb/spi_net_engine_tb.sv`**: 18 directed tests covering `OP_CFG`, `ENABLE` gating & error clear, `OP_POLL` + `OP_READ` (`LEN=0,1,2,6`) + CRC-16 known-answer vectors, multicast `OP_WRITE`, RR fairness, `LOC_ARB_AGE`, `s_null`, slow `sclk` (10 MHz) + fast core pop during CRC (`w_committed`), bad MAGIC/LEN, bad-LEN TX word 0 ignored, re-push word 0 restart, mid-frame aborts, and `quiesce_i`.
- **`tb/spi_mport_ni_tb.sv`**: Real `switch/spi_mport.sv` master at detuned (~48.8 MHz) and slow (20 MHz) clocks.
- **`formal/net_ni.sby`**: Unbounded proof of TX/RX buffer invariants, `w_committed`, and quiescence.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.g_hostif.u_net_ni.*` alongside `chip_e2e_tb.u_mport.*`:
- **Link bringup (`202.88 µs`):** `OP_CFG` (`link_ok=1, board=1, rank=5`); cores read `NET_ID` (`382.14 µs`).
- **TX push → `OP_READ` → CRC-16 → `OP_WRITE` → RX pop (`384.59 – 409.00 µs`):** Core 0 pushes 4 words (`384.59–390.84 µs`) → `tx_pick_v = 1` (`391.39 µs`) → `cmd_read` (`394.11 µs`) → `cmd_write` (`403.00 µs`) → Core 3 pops (`408.64 µs`, `x30 = 0xCAFE_3333`).
- **Quiescence (`412.24 – 412.31 µs`):** `quiescent = 1` → `cleanup_done_q = 1`.
