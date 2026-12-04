// m6800sv_mcu.sv -- m6800sv on-chip blocks of the MC6801 / HD6301V family: internal register area ($00-$1F), RAM, RAM
// control, ports 1-4 (+ Port 3 control / strobes), programmable timer, SCI, operating-mode map, IRQ2 + its priority vector;
// HD6301V1 / 6303R / 63701V0 (H6301): the Hitachi memory maps (Handbook Fig. 2-2-1 / 4-section Fig. 2-2-1), 4 K ROM at
// $F000, the 63701V0's 192-byte RAM ($0040-$00FF in modes 2 / 5 / 6 / 7) and the address-error decode for the TRAP.
// Copyright (C) 2026 Rodimus.  Clean-room design from the MC6801 Reference Manual (M6801RM(AD2), Claude/m6800sv/docs):
// chapter 2 (modes, memory maps, Figure 2-17 register area), 3 (ports, RAM control), 5 (IRQ2, priority encoder),
// 6 (SCI), 7 (timer).
//
// Timing (bus cycle = one E cycle; the core latches data at E fall = cyc_end):
//  - reads: rd_q is combinational from the address of the current cycle; read side effects (flag-clear sequences,
//    counter LSB buffer, input-capture inhibit) happen at the cycle's end.  Writes act at the cycle's end.
//  - the free-running counter steps once per E cycle at the start of the cycle (RM 7.1.1: "clocked during each
//    negative half-cycle of E, read during the opposite half"), so a read sees the value of its own cycle.  A write
//    to $09 presets it to $FFF8, seen in the next cycle (RM 7.2.1: STX $09; LDX $09 gives $FFFB).
//  - TOF: set in the cycle the counter holds $FFFF.  OCF: set in the cycle the counter equals OCR; the compare at the
//    start of the cycle after a write to $0B is inhibited, the compare after a low-byte write uses the new value
//    (RM 7.1.2, Figure 7-3: STX $0B with OCR = the counter of the next cycle matches).  OCF / P21 half-cycle within
//    that cycle #unverified.
//  - ICF: an edge sampled at the end of cycle k (the pin is sampled at E fall) transfers the counter of cycle k+2 and
//    sets ICF for reads in cycle k+2 (RM 7.1.3, Figure 7-4: "second negative half-cycle of E following the
//    transition").  A read of $0D in cycle j inhibits the transfer at the start of j+1 (the edge is lost).  An edge in
//    the E-low half of cycle k is treated like one in the E-high half #unverified.
//  - SCI bit-level timing (preamble, sampling phase) follows the RM text; exact phases #unverified.

module m6800sv_mcu #(
    parameter bit HAS_ROM   = 1'b1,     // ROM: MC6801 / 68701 2 K $F800-$FFFF, HD6301V1 / 63701V0 4 K $F000-$FFFF; 0 = none
    parameter bit HAS_RAM   = 1'b1,     // 128 B RAM $0080-$00FF; 0 = MC6803NR
    parameter bit H6301     = 1'b0,     // HD6301V family maps / address error
    parameter bit RAM192    = 1'b0,     // HD63701V0: 192 B RAM $0040-$00FF (modes 2 / 4 / 5 / 6 / 7)
    parameter bit EN_TIMER  = 1'b1,     // OFF only
    parameter bit EN_SCI    = 1'b1,     // OFF only
    parameter bit EN_PORTS  = 1'b1      // OFF only (ports 1-4 data / DDR registers; P2 mode bits always read)
) (
    input  logic        clk,
    input  logic        reset_n,        // synchronised
    input  logic  [2:0] mode,           // latched by the top from P20-P22 at RESET rising
    // CPU bus (from m6800sv_core)
    input  logic        cyc_end,
    input  logic [15:0] a,
    input  logic        rw,
    input  logic  [7:0] wd,             // CPU write data
    output logic        int_sel,        // this cycle addresses an internal register / RAM / ROM location
    output logic        rom_sel,        // ... the internal ROM (rd_q not used: the top takes rom_d)
    output logic  [7:0] rd_q,           // internal register / RAM read data (registered: valid 1 clk after the address)
    // interrupts
    output logic        irq2,           // timer / SCI flags AND enables
    output logic [15:0] irq2_vec,       // priority encoder (RM 5.3.1): FFF6 ICF, FFF4 OCF, FFF2 TOF, else FFF0 SCI
    output logic        is3_irq,        // Port 3 input strobe flag AND enable (modes 4 / 7): ORed into IRQ1 by the top
    output logic        addr_err,       // H6301: this cycle's address is not memory (an op-code fetch here = TRAP)
    // ports
    input  logic  [7:0] p1_in,
    input  logic  [4:0] p2_in,
    input  logic  [7:0] p3_in,
    input  logic  [7:0] p4_in,
    input  logic        is3_n,          // SC1 in single-chip mode: Port 3 input strobe
    output logic  [7:0] p1_out, p1_ddr,
    output logic  [4:0] p2_out, p2_ddr, // P21 = output level register when DDR1; P22 SCI clock; P24 SCI TX
    output logic  [7:0] p3_out, p3_ddr,
    output logic  [7:0] p4_out, p4_ddr,
    output logic        os3_n           // SC2 in single-chip mode: Port 3 output strobe (one E cycle low)
);

    // ------------------------------------------------------------------ memory map by mode
    // MC6801 (RM 2.2, Figure 2-17); HD6301V1 (Handbook Table 2-1-1 / Fig. 2-2-1): mode 1 = non-multiplexed, ROM off,
    // $00 / $02 external; modes 2 / 4 = multiplexed / RAM; mode 5 = non-multiplexed partial decode ($0100-$01FF
    // external); 6 = multiplexed partial decode; 7 = single chip; 0 = test; 3 = not used.  ROM $F000-$FFFF in modes
    // 0 5 6 7 (mode 0: the reset vector is external for 3-4 cycles after RES: not modelled #unverified).
    wire single  = H6301 ? (mode == 3'd7) : ((mode == 3'd7) || (mode == 3'd4));
    wire p34_ext = H6301 ? (mode <= 3'd2 || mode == 3'd4) : (mode <= 3'd3);  // $04 $05 $06 $07 $0F external
    wire p3_ext  = (mode == 3'd5) || (mode == 3'd6);      // $04 $06 $0F external in modes 5 / 6
    wire p1_ext  = H6301 && (mode == 3'd1);               // HD6301V1 mode 1: $00 $02 external
    wire regs_hit = (a[15:5] == 11'h000);
    wire reg_excl = (p34_ext && (a[4:0] == 5'h04 || a[4:0] == 5'h05 || a[4:0] == 5'h06 || a[4:0] == 5'h07 ||
                                 a[4:0] == 5'h0F)) ||
                    (p3_ext && (a[4:0] == 5'h04 || a[4:0] == 5'h06 || a[4:0] == 5'h0F)) ||
                    (p1_ext && (a[4:0] == 5'h00 || a[4:0] == 5'h02));
    wire reg_sel = regs_hit & ~reg_excl & ~(a[4:0] >= 5'h15);   // $15-$1F reserved: treated as external #unverified
    logic rame, stby_pwr;
    // RAM: MC6801 $0080-$00FF (mode 4: $XX80-$XXFF); HD6301V1 / 6303R $0080-$00FF; HD63701V0 $0040-$00FF in modes
    // 2 / 4 / 5 / 6 / 7, $0080-$00FF in modes 0 / 1 (its Fig. 2-2-1)
    wire ram_lo  = RAM192 && (mode >= 3'd2);
    wire ram_sel = HAS_RAM && rame && (mode != 3'd3) &&
                   (H6301 ? (a[15:8] == 8'h00 && (a[7] || (ram_lo && a[6])))
                          : ((mode == 3'd4) ? (a[7] == 1'b1) : (a[15:7] == 9'h001)));
    assign rom_sel = HAS_ROM && (H6301 ? ((a[15:12] == 4'hF) && (mode == 3'd0 || mode == 3'd5 || mode == 3'd6 ||
                                                                mode == 3'd7))
                                       : ((a[15:11] == 5'b11111) &&
                                          (mode == 3'd0 || mode == 3'd5 || mode == 3'd6 || mode == 3'd7 ||
                                           (mode == 3'd1 && a[15:4] != 12'hFFF))));
    assign int_sel = reg_sel | ram_sel | rom_sel;
    // address error (Handbook 2.13, Table 2-13-1): an op-code fetch from the register area ($0000-$001F) in every
    // mode but 3, and in modes 5 / 7 from the "Unusable" ranges of the memory map: $0020 up to the RAM ($007F, 63701V0
    // $003F) and $0100 (mode 7) / $0200 (mode 5) .. $EFFF.  The 63701V0 table prints $007F for mode 7, which would
    // cover its own RAM: the map is followed #unverified.
    wire [15:0] ram_base = (RAM192 && mode >= 3'd2) ? 16'h0040 : 16'h0080;
    wire        unus_lo = (a >= 16'h0020) && (a < ram_base);
    wire        unus_hi = (a < 16'hF000) && (a >= ((mode == 3'd5) ? 16'h0200 : 16'h0100));
    assign addr_err = H6301 && (mode != 3'd3) &&
                      (regs_hit || ((mode == 3'd5 || mode == 3'd7) && (unus_lo || unus_hi)));

    wire rd = cyc_end & rw;
    wire wr = cyc_end & ~rw;

    // ------------------------------------------------------------------ RAM
    localparam int RAMW = RAM192 ? 8 : 7;                 // 63701V0: 256-entry array, $40-$FF used
    logic [7:0] ram [0:(1 << RAMW) - 1];
    logic [7:0] ram_q;
    always_ff @(posedge clk) begin
        if (wr && ram_sel) ram[a[RAMW-1:0]] <= wd;
        ram_q <= ram[a[RAMW-1:0]];                        // address stable for the whole cycle
    end

    // ------------------------------------------------------------------ timer (RM chapter 7)
    logic [15:0] cnt, ocr, icr;
    logic  [7:0] cnt_lsb_buf;
    logic  [7:0] tcsr;                                    // ICF OCF TOF EICI EOCI ETOI IEDG OLVL
    logic  [2:0] pend;                                    // flags seen by a TCSR read: {ICF, OCF, TOF}
    logic        olvl_reg;
    logic        tin_s0, ic_due;
    wire [15:0]  cnt_nx = (wr && reg_sel && a[4:0] == 5'h09) ? 16'hFFF8 : cnt + 16'd1;
    wire         wr_ocrh = wr && reg_sel && a[4:0] == 5'h0B;
    wire         wr_ocrl = wr && reg_sel && a[4:0] == 5'h0C;
    wire [15:0]  ocr_nx = {wr_ocrh ? wd : ocr[15:8], wr_ocrl ? wd : ocr[7:0]};
    wire         rd_icrh = rd && reg_sel && a[4:0] == 5'h0D;
    wire         ic_edge = tcsr[1] ? (p2_in[0] & ~tin_s0) : (~p2_in[0] & tin_s0);
    wire         ic_xfer = ic_due && !rd_icrh;

    // ------------------------------------------------------------------ SCI (RM chapter 6)
    logic  [3:0] rmcr;                                    // CC1 CC0 SS1 SS0
    logic  [7:0] trcsr_ctl;                               // low five bits: RIE RE TIE TE WU
    logic        rdrf, orfe, tdre;
    logic  [1:0] spend;                                   // seen by a TRCSR read: {RDRF|ORFE, TDRE}
    logic  [7:0] rdr, tdr;
    logic        tx_line, tdr_full;
    // bit-rate clock from the free-running counter: E/16, /128, /1024, /4096 (Figure 6-4); 8x sub-clock for the
    // receiver = E/2, /16, /128, /512
    logic  [3:0] sel_bit, sel_sub;
    always_comb begin
        case (rmcr[1:0])
            2'd0: begin sel_bit = 4'd3;  sel_sub = 4'd0; end
            2'd1: begin sel_bit = 4'd6;  sel_sub = 4'd3; end
            2'd2: begin sel_bit = 4'd9;  sel_sub = 4'd6; end
            default: begin sel_bit = 4'd11; sel_sub = 4'd8; end
        endcase
    end
    wire bit_tick = cyc_end && (cnt_nx[sel_bit] && !cnt[sel_bit]);      // once per bit time (rising bit)
    wire sub_tick = cyc_end && (cnt_nx[sel_sub] && !cnt[sel_sub]);
    logic        ext_clk_s0, ext_clk_s1;
    wire         ext_mode = (rmcr[3:2] == 2'b11);
    wire         ext_tick = cyc_end && ext_clk_s0 && !ext_clk_s1;          // external 8x clock on P22
    logic  [2:0] ext_div;
    wire         tx_tick = ext_mode ? (ext_tick && ext_div == 3'd7) : bit_tick;
    wire         rx_tick = ext_mode ? ext_tick : sub_tick;                  // 8x rate
    // transmitter
    logic  [3:0] tx_cnt;                                  // 0 idle, 1 start, 2..9 data, 10 stop; preamble below
    logic  [3:0] tx_pre;                                  // preamble of nine 1s after TE set
    logic  [7:0] tx_sh;
    logic        te_q;
    // receiver (NRZ; bi-phase decoded as NRZ: #unverified)
    logic  [3:0] rx_cnt;
    logic  [2:0] rx_ph;
    logic  [7:0] rx_sh;
    logic        rx_s;

    // ------------------------------------------------------------------ ports (RM chapter 3)
    logic [7:0] p1_data, p3_data, p4_data, p3_latch;
    logic [4:0] p2_data;
    logic [7:0] p3csr;                                    // IS3F IS3E - OSS LE - - -
    logic       p3_pend, is3_s0, is3_s1, os3_due;
    wire        sci_clk_out = (rmcr[3:2] == 2'b10) ? cnt[sel_bit] : 1'b1;
    wire  [4:0] p2_pins = p2_in;
    // P2 DDR forced by the SCI (RM 6.1.1 / 6.1.2): CC1 -> P22 DDR = ~CC0; TE -> P24 DDR = 1; RE -> P23 DDR = 0
    logic [4:0] p2_ddr_r;

    // ------------------------------------------------------------------ reads (registered: the address is stable for
    // the whole bus cycle and the core takes the data at cyc_end, >= 2 clk after the address; RAM is 1 clk too)
    logic [7:0] rd_c, reg_q;
    logic       ram_sel_q;
    always_ff @(posedge clk) begin reg_q <= rd_c; ram_sel_q <= ram_sel; end
    assign rd_q = ram_sel_q ? ram_q : reg_q;                // RAM: its own registered output (1 clk, as the regs)
    always_comb begin
        rd_c = 8'hFF;
        if (reg_sel) begin
            case (a[4:0])
                5'h00, 5'h01, 5'h04, 5'h05: rd_c = 8'hFF;                       // DDRs: write-only
                5'h02: rd_c = EN_PORTS ? ((p1_in & ~p1_ddr) | (p1_data & p1_ddr)) : 8'hFF;
                5'h03: rd_c = {mode, EN_PORTS ? ((p2_pins & ~p2_ddr) | (p2_data & p2_ddr)) : 5'h1F};
                5'h06: rd_c = EN_PORTS ? (((p3csr[3] ? p3_latch : p3_in) & ~p3_ddr) | (p3_data & p3_ddr)) : 8'hFF;
                5'h07: rd_c = EN_PORTS ? ((p4_in & ~p4_ddr) | (p4_data & p4_ddr)) : 8'hFF;
                5'h08: rd_c = EN_TIMER ? tcsr : 8'h00;
                5'h09: rd_c = EN_TIMER ? cnt[15:8] : 8'h00;
                5'h0A: rd_c = EN_TIMER ? cnt_lsb_buf : 8'h00;
                5'h0B: rd_c = EN_TIMER ? ocr[15:8] : 8'hFF;
                5'h0C: rd_c = EN_TIMER ? ocr[7:0] : 8'hFF;
                5'h0D: rd_c = EN_TIMER ? icr[15:8] : 8'h00;
                5'h0E: rd_c = EN_TIMER ? icr[7:0] : 8'h00;
                5'h0F: rd_c = {p3csr[7:6], 1'b1, p3csr[4:3], 3'b111};
                5'h10: rd_c = {4'hF, rmcr};                                     // unused bits read 1 #unverified
                5'h11: rd_c = {rdrf, orfe, tdre, trcsr_ctl[4:0]};
                5'h12: rd_c = rdr;
                5'h13: rd_c = 8'hFF;                                            // TDR write-only #unverified
                5'h14: rd_c = {stby_pwr, rame, 6'h3F};                          // unused bits read 1 #unverified
                default: rd_c = 8'hFF;
            endcase
        end
    end

    // ------------------------------------------------------------------ state
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            rame <= 1'b1;
            cnt <= 16'h0000; ocr <= 16'hFFFF; icr <= 16'h0000; cnt_lsb_buf <= 8'h00;
            tcsr <= 8'h00; pend <= 3'b000; ic_due <= 1'b0;
            olvl_reg <= 1'b0; tin_s0 <= 1'b1;
            rmcr <= 4'h0; trcsr_ctl <= 8'h00; rdrf <= 1'b0; orfe <= 1'b0; tdre <= 1'b1; spend <= 2'b00;
            tdr_full <= 1'b0; tx_line <= 1'b1; tx_cnt <= 4'd0; tx_pre <= 4'd0; te_q <= 1'b0; tx_sh <= 8'hFF;
            rx_cnt <= 4'd0; rx_ph <= 3'd0; rx_s <= 1'b1; ext_clk_s0 <= 1'b0; ext_clk_s1 <= 1'b0; ext_div <= 3'd0;
            p1_data <= 8'h00; p2_data <= 5'h00; p3_data <= 8'h00; p4_data <= 8'h00;
            p1_ddr <= 8'h00; p2_ddr_r <= 5'h00; p3_ddr <= 8'h00; p4_ddr <= 8'h00;
            p3csr <= 8'h00; p3_pend <= 1'b0; is3_s0 <= 1'b1; is3_s1 <= 1'b1; os3_due <= 1'b0; os3_n <= 1'b1;
        end else begin
            // ---------------------------------------------------------- timer
            if (EN_TIMER && cyc_end) begin
                cnt <= cnt_nx;
                tin_s0 <= p2_in[0];
                if (cnt_nx == 16'hFFFF) tcsr[5] <= 1'b1;                                   // TOF
                if (!wr_ocrh && cnt_nx == ocr_nx) begin tcsr[6] <= 1'b1; olvl_reg <= tcsr[0]; end // OCF
                // input capture: edge seen at this E fall, transfer of the next cycle's counter at the next one
                ic_due <= ic_edge;
                if (ic_xfer) begin icr <= cnt_nx; tcsr[7] <= 1'b1; end
                if (reg_sel) begin
                    case (a[4:0])
                        5'h08: if (rd) pend <= tcsr[7:5]; else begin tcsr[4:0] <= wd[4:0]; end
                        5'h09: if (rd) begin cnt_lsb_buf <= cnt[7:0];
                                   if (pend[0] && !(cnt_nx == 16'hFFFF)) tcsr[5] <= 1'b0; pend[0] <= 1'b0; end
                        5'h0B: if (wr) begin ocr[15:8] <= wd; if (pend[1]) tcsr[6] <= 1'b0; pend[1] <= 1'b0; end
                        5'h0C: if (wr) begin ocr[7:0]  <= wd; if (pend[1]) tcsr[6] <= 1'b0; pend[1] <= 1'b0; end
                        5'h0D: if (rd) begin if (pend[2]) tcsr[7] <= 1'b0; pend[2] <= 1'b0; end    // (no transfer now)
                        default: ;
                    endcase
                end
            end
            // ---------------------------------------------------------- SCI
            if (EN_SCI && cyc_end) begin
                ext_clk_s0 <= p2_in[2]; ext_clk_s1 <= ext_clk_s0;
                if (ext_tick) ext_div <= ext_div + 3'd1;
                rx_s <= p2_in[3];
                // transmitter: preamble of nine 1s when TE goes 0 -> 1, then idle 1s or a frame per byte
                te_q <= trcsr_ctl[1];
                if (trcsr_ctl[1] && !te_q) begin tx_pre <= 4'd9; tx_cnt <= 4'd0; end
                if (!trcsr_ctl[1]) begin tx_cnt <= 4'd0; tx_line <= 1'b1; end
                else if (tx_tick) begin
                    if (tx_pre != 4'd0) begin tx_pre <= tx_pre - 4'd1; tx_line <= 1'b1; end
                    else if (tx_cnt == 4'd0 || tx_cnt == 4'd10) begin
                        if (tdr_full) begin tx_sh <= tdr; tdr_full <= 1'b0; tdre <= 1'b1; tx_cnt <= 4'd1;
                                            tx_line <= 1'b0; end                        // start bit
                        else begin tx_cnt <= 4'd0; tx_line <= 1'b1; end
                    end else if (tx_cnt <= 4'd8) begin
                        tx_line <= tx_sh[0]; tx_sh <= {1'b1, tx_sh[7:1]}; tx_cnt <= tx_cnt + 4'd1;
                    end else begin tx_line <= 1'b1; tx_cnt <= 4'd10; end              // stop bit
                end
                // receiver (NRZ): start bit = first 0, sampled mid-bit (4 sub-ticks), ten bits
                if (!trcsr_ctl[3]) begin rx_cnt <= 4'd0; rx_ph <= 3'd0; end
                else if (rx_tick) begin
                    if (rx_cnt == 4'd0) begin
                        if (!rx_s) begin rx_cnt <= 4'd1; rx_ph <= 3'd1; end
                    end else begin
                        rx_ph <= rx_ph + 3'd1;
                        if (rx_ph == 3'd4) begin
                            if (rx_cnt == 4'd1 && rx_s) rx_cnt <= 4'd0;                  // false start
                            else if (rx_cnt <= 4'd9 && rx_cnt >= 4'd2) begin rx_sh <= {rx_s, rx_sh[7:1]};
                                                                             rx_cnt <= rx_cnt + 4'd1; end
                            else if (rx_cnt == 4'd1) rx_cnt <= 4'd2;
                            else begin                                                  // tenth bit = stop
                                rx_cnt <= 4'd0;
                                if (!rx_s) begin orfe <= 1'b1; rdr <= rx_sh; end        // framing error
                                else if (rdrf) orfe <= 1'b1;                            // overrun
                                else begin rdr <= rx_sh; rdrf <= 1'b1; end
                            end
                        end
                    end
                end
                if (reg_sel) begin
                    case (a[4:0])
                        5'h10: if (wr) rmcr <= wd[3:0];
                        5'h11: if (rd) spend <= {rdrf | orfe, tdre}; else trcsr_ctl[4:0] <= wd[4:0];
                        5'h12: if (rd && spend[1]) begin rdrf <= 1'b0; orfe <= 1'b0; spend[1] <= 1'b0; end
                        5'h13: if (wr) begin tdr <= wd; if (spend[0]) begin tdre <= 1'b0; tdr_full <= 1'b1; end
                                   spend[0] <= 1'b0; end
                        default: ;
                    endcase
                end
                if (trcsr_ctl[0] && rx_s && bit_tick) trcsr_ctl[0] <= 1'b0;             // WU: idle line clears it
            end
            // ---------------------------------------------------------- ports, RAM control
            if (cyc_end) begin
                is3_s0 <= is3_n; is3_s1 <= is3_s0;
                if (single && is3_s1 && !is3_s0) begin p3csr[7] <= 1'b1; if (p3csr[3]) p3_latch <= p3_in; end
                os3_n <= ~os3_due; os3_due <= 1'b0;
                if (reg_sel) begin
                    case (a[4:0])
                        5'h00: if (wr && EN_PORTS) p1_ddr <= wd;
                        5'h01: if (wr && EN_PORTS) p2_ddr_r <= wd[4:0];
                        5'h02: if (wr && EN_PORTS) p1_data <= wd;
                        5'h03: if (wr && EN_PORTS) p2_data <= wd[4:0];
                        5'h04: if (wr && EN_PORTS) p3_ddr <= wd;
                        5'h05: if (wr && EN_PORTS) p4_ddr <= wd;
                        5'h06: begin
                            if (wr && EN_PORTS) p3_data <= wd;
                            if (p3_pend) begin p3csr[7] <= 1'b0; p3_pend <= 1'b0; end
                            if (single && (p3csr[4] ? wr : rd)) os3_due <= 1'b1;             // OSS: write / read
                        end
                        5'h07: if (wr && EN_PORTS) p4_data <= wd;
                        5'h0F: if (rd) p3_pend <= p3csr[7]; else p3csr[6:3] <= {wd[6], 1'b0, wd[4:3]};
                        5'h14: if (wr) begin stby_pwr <= wd[7]; rame <= wd[6]; end
                        default: ;
                    endcase
                end
            end
        end
    end
    // STBY PWR: not touched by RESET (RM 3.1.5.1.3: cleared only when standby power is lost); power-up value 0
    initial stby_pwr = 1'b0;

    // ------------------------------------------------------------------ interrupt outputs
    wire icf_i = tcsr[7] & tcsr[4];
    wire ocf_i = tcsr[6] & tcsr[3];
    wire tof_i = tcsr[5] & tcsr[2];
    wire sci_i = ((rdrf | orfe) & trcsr_ctl[4]) | (tdre & trcsr_ctl[2]);
    assign irq2     = (EN_TIMER & (icf_i | ocf_i | tof_i)) | (EN_SCI & sci_i);
    assign irq2_vec = icf_i ? 16'hFFF6 : ocf_i ? 16'hFFF4 : tof_i ? 16'hFFF2 : 16'hFFF0;
    assign is3_irq  = single & p3csr[7] & p3csr[6];

    // ------------------------------------------------------------------ pins
    always_comb begin
        p2_ddr = p2_ddr_r;
        if (rmcr[3]) p2_ddr[2] = ~rmcr[2];
        if (trcsr_ctl[1]) p2_ddr[4] = 1'b1;
        if (trcsr_ctl[3]) p2_ddr[3] = 1'b0;
        p2_out = p2_data;
        p2_out[1] = olvl_reg;                                                   // P21: timer output level
        if (rmcr[3:2] == 2'b10) p2_out[2] = sci_clk_out;
        if (trcsr_ctl[1]) p2_out[4] = tx_line;
    end
    assign p1_out = p1_data;
    assign p3_out = p3_data;
    assign p4_out = p4_data;

endmodule
