// m6809sv_core.sv -- m6809sv CPU core: MC6809 / MC6809E instruction set and bus, cycle by cycle.
// Copyright (C) 2026 Rodimus.  Clean-room design from the Motorola MC6809 / MC6809E datasheets (cycle-by-cycle
// flowchart Figure 18 / 17, timing Figures 6-14), the Hitachi HD6309 data book (Figure 19) and the M6809 programming
// manual (Claude/m6809sv/docs).  Segments as transcribed in verify/datasheet/mc6809_cycles.txt and encoded in
// rtl/gen/expand_6809.py (the bench checks every bus cycle of this core against that encoding).
//
// One clk; cen4 = four enables per E cycle; ph 0..3 (ph0 = E low Q low, ph1 = Q high, ph2 = E high, ph3 = Q low);
// a bus cycle starts at ph0 (registered pins change), interrupt / HALT lines are sampled at Q fall (end of ph2) and
// acted on one cycle later (datasheet: "one cycle is required for synchronization"), data is latched at E fall (the
// cen4 that ends ph3).  LIC / AVMA / BUSY change at Q rise (start of ph1), as on the MC6809E.
// The core knows nothing about the pins it does not have on a given MODEL: the top (m6809sv.sv) ties them.
// EXT_EQ (MC6809E / KONAMI1): the board's E and Q are inputs, as on the real part.  Each edge is one enable and names
// its phase: Q rise = ph0, E rise = ph1, Q fall = ph2, E fall = ph3 (the cycle end).  The board keeps its own phase:
// stopping E / Q anywhere (pause) just stalls the CPU, resets need no alignment.  E and Q must not change in the same
// clk (the 6809E's quadrature clocks never do).

module m6809sv_core #(
    parameter bit HITACHI_BUS = 1'b0,   // HD6309 chart: BSR / LBSR "DC @ Sub" cycle drives $FFFF (Motorola: the target)
    parameter bit KONAMI      = 1'b0,   // KONAMI-1: opcode bytes (first byte and $10 / $11 prefix) XOR-decrypted
    parameter bit EXT_EQ      = 1'b0    // MC6809E: the phase comes from the E / Q input pins (e_in / q_in), cen4 unused
)(
    input  logic        clk,
    input  logic        cen4,           // EXT_EQ = 0: four enables per E cycle
    input  logic        e_in,           // EXT_EQ = 1: E and Q levels from the board (sampled every clk)
    input  logic        q_in,
    input  logic        reset_n,        // synchronous to clk (the top synchronises the pin)
    input  logic        halt_n,
    input  logic        nmi_n,
    input  logic        firq_n,
    input  logic        irq_n,
    input  logic        mrdy,           // MC6809: 0 stretches E high / Q low (ph3) in quarter cycles, valid cycles only
    input  logic        dmabreq_n,      // MC6809: cycle-steal DMA / bus request
    input  logic  [7:0] din,
    output logic [15:0] a,
    output logic  [7:0] dout,
    output logic        rw,
    output logic        ba,
    output logic        bs,
    output logic        e,
    output logic        q,
    output logic        lic,
    output logic        avma,
    output logic        busy,
    output logic        drive,          // 1: the CPU drives address / R/W this cycle (0: SYNC, HALT, DMA three-state)
    output logic        cyc_end,        // one clk at the end of every bus cycle (E fall)
    // debug / lockstep taps
    output logic [15:0] dbg_pc,
    output logic [15:0] dbg_x,
    output logic [15:0] dbg_y,
    output logic [15:0] dbg_u,
    output logic [15:0] dbg_s,
    output logic  [7:0] dbg_a,
    output logic  [7:0] dbg_b,
    output logic  [7:0] dbg_dp,
    output logic  [7:0] dbg_cc,
    output logic        dbg_ifetch,     // the cycle that just ended was an instruction's first opcode fetch
    output logic        dbg_fetchcyc,   // the current cycle is an instruction's first opcode fetch (valid from ph0)
    output logic        dbg_int,        // pulse: a hardware interrupt entry starts
    output logic        dbg_dead,       // the current cycle is a dead ($FFFF, "VMA") cycle
    output logic        dbg_dma         // the current cycle belongs to a DMA / BREQ bus grant (CPU frozen)
);

    // ------------------------------------------------------------------ sequencer states
    localparam logic [4:0] ST_RST = 5'd0, ST_FETCH = 5'd1, ST_PREFIX = 5'd2, ST_BR8 = 5'd3, ST_BR16 = 5'd4,
                           ST_BSR = 5'd5, ST_INH = 5'd6, ST_RTS = 5'd7, ST_SWI = 5'd8, ST_RTI = 5'd9,
                           ST_SYNC = 5'd10, ST_SYNCW = 5'd11, ST_SYNCL = 5'd12, ST_CWAI = 5'd13, ST_CWAIW = 5'd14,
                           ST_TFR = 5'd15, ST_PSHPUL = 5'd16, ST_PUSH = 5'd17, ST_PULL = 5'd18, ST_PULT = 5'd19,
                           ST_CCIMM = 5'd20, ST_DIR = 5'd21, ST_EXT = 5'd22, ST_IDX = 5'd23, ST_IDXF = 5'd24,
                           ST_IND = 5'd25, ST_OP = 5'd26, ST_INT = 5'd27, ST_VEC = 5'd28, ST_HALT = 5'd29,
                           ST_HREL = 5'd30, ST_DMA = 5'd31;

    // instruction classes (from decode)
    localparam logic [3:0] M_INH = 4'd0, M_REL8 = 4'd1, M_REL16 = 4'd2, M_IMM = 4'd3, M_DIR = 4'd4, M_IDX = 4'd5,
                           M_EXT = 4'd6, M_SPEC = 4'd7;
    localparam logic [3:0] O_NONE = 4'd0, O_READ8 = 4'd1, O_STORE8 = 4'd2, O_LOAD16 = 4'd3, O_STORE16 = 4'd4,
                           O_RMW = 4'd5, O_TST = 4'd6, O_ARITH16 = 4'd7, O_JSR = 4'd8, O_JMP = 4'd9, O_LEA = 4'd10;
    // after-push continuation
    localparam logic [1:0] PN_BND = 2'd0, PN_VEC = 2'd1, PN_CWAIW = 2'd2, PN_JMP = 2'd3;
    // address sources
    localparam logic [3:0] AS_PC = 4'd0, AS_PC1 = 4'd1, AS_FFFF = 4'd2, AS_EA = 4'd3, AS_EA1 = 4'd4, AS_SPD = 4'd5,
                           AS_SP = 4'd6, AS_TGT = 4'd7, AS_VEC = 4'd8, AS_VEC1 = 4'd9, AS_FFFE = 4'd10;
    localparam logic [2:0] WS_NONE = 3'd0, WS_PUSH = 3'd1, WS_R8 = 3'd2, WS_R16H = 3'd3, WS_R16L = 3'd4, WS_TMP = 3'd5;

    // ------------------------------------------------------------------ registers
    logic  [7:0] ra, rb, rdp, cc, ir, pb;
    logic [15:0] rx, ry, ru, rs, pc, ea, tmp, tgt, vec;
    logic  [1:0] pg;                    // 0, 1 = $10 page, 2 = $11 page
    logic  [4:0] st;
    logic  [3:0] k;
    logic  [7:0] pmask;                 // PSH / PUL / stacking register mask (b7 PC .. b0 CC)
    logic        phalf;                 // second byte of a 16-bit push / pull
    logic  [1:0] pnext;
    logic        use_u;                 // PSHU / PULU: stack = U, "U/S" register = S
    logic  [1:0] ph;
    logic        int_hw;                // stacking for a hardware interrupt (LIC high)
    logic  [1:0] int_kind;              // 0 NMI, 1 FIRQ, 2 IRQ, 3 software / CWAI (vector already in vec)
    logic        nmi_armed, nmi_lat, nmi_s1, nmi_s0;
    logic        irq_s1, firq_s1, halt_s1, irq_s2, firq_s2, halt_s2;
    logic  [2:0] dma_ph;                // DMA / BREQ: 0 none, 1 entry dead, 2 DMA, 3 exit dead, 4 refresh dead (BA 0),
                                        // 5 refresh: one MPU cycle, 6 dead before DMA again (BA 1)
    logic  [3:0] dma_cnt;               // DMA cycles since the last self-refresh
    logic  [1:0] dma_idle;              // cycles with DMA/BREQ inactive (counter cleared after two)
    wire         dma_ov = (dma_ph != 3'd0) && (dma_ph != 3'd5);   // CPU frozen this cycle

    wire [15:0] rd   = {ra, rb};
    wire [15:0] sp   = use_u ? ru : rs;

    // ------------------------------------------------------------------ KONAMI-1 opcode decryption (MAME konami1)
    function automatic logic [7:0] kdec(input logic [7:0] v, input logic [15:0] ad);
        case ({ad[3], ad[1]})
            2'b00: kdec = v ^ 8'h22;
            2'b01: kdec = v ^ 8'h82;
            2'b10: kdec = v ^ 8'h28;
            default: kdec = v ^ 8'h88;
        endcase
    endfunction
    wire [7:0] opin = KONAMI ? kdec(din, a) : din;

    // ------------------------------------------------------------------ decode {page, opcode}
    // page-1 / page-2 opcodes the 6809 does not define run as the page-0 opcode (MAME: one extra fetch cycle)
    function automatic logic pg_valid(input logic [1:0] p, input logic [7:0] o);
        logic v;
        v = 1'b0;
        if (p == 2'd1) begin
            if (o[7:4] == 4'h2 || o == 8'h3F) v = 1'b1;
            if (o[7] && (o[3:0] == 4'h3 || o[3:0] == 4'hC || o[3:0] == 4'hE)) v = ~o[6] | (o[3:0] == 4'hE);
            if (o[7] && o[3:0] == 4'hF && o[5:4] != 2'b00) v = 1'b1;
        end else if (p == 2'd2) begin
            if (o == 8'h3F) v = 1'b1;
            if (o[7] && !o[6] && (o[3:0] == 4'h3 || o[3:0] == 4'hC)) v = 1'b1;
        end
        pg_valid = v;
    endfunction

    logic [3:0] d_mode, d_op;
    logic [1:0] d_pg;
    always_comb begin
        d_pg   = pg_valid(pg, ir) ? pg : 2'd0;
        d_mode = M_SPEC;
        d_op   = O_NONE;
        casez (ir)
            8'b0000_????, 8'b0110_????, 8'b0111_????: begin                       // memory unary
                d_mode = (ir[7:4] == 4'h0) ? M_DIR : (ir[4] ? M_EXT : M_IDX);
                d_op   = (ir[3:0] == 4'hE) ? O_JMP : (ir[3:0] == 4'hD) ? O_TST : O_RMW;
            end
            8'b0010_????: d_mode = (d_pg == 2'd1) ? M_REL16 : M_REL8;
            8'h16, 8'h17: d_mode = M_REL16;
            8'b0011_00??: begin d_mode = M_IDX; d_op = O_LEA; end
            8'b010?_????, 8'h12, 8'h19, 8'h1B, 8'h1D, 8'h3A: d_mode = M_INH;
            8'b1???_????: begin
                d_mode = (ir[5:4] == 2'd0) ? M_IMM : (ir[5:4] == 2'd1) ? M_DIR : (ir[5:4] == 2'd2) ? M_IDX : M_EXT;
                case (ir[3:0])
                    4'h3:        d_op = O_ARITH16;
                    4'h7:        d_op = O_STORE8;
                    4'hC:        d_op = ir[6] ? O_LOAD16 : O_ARITH16;
                    4'hD:        d_op = ir[6] ? O_STORE16 : O_JSR;
                    4'hE:        d_op = O_LOAD16;
                    4'hF:        d_op = O_STORE16;
                    default:     d_op = O_READ8;
                endcase
                if (ir == 8'h8D) begin d_mode = M_REL8; d_op = O_NONE; end         // BSR
            end
            default: d_mode = M_SPEC;
        endcase
    end

    // 16-bit register of a 16-bit operation: 0 D, 1 X, 2 Y, 3 U, 4 S
    logic [2:0] r16sel;
    always_comb begin
        r16sel = 3'd0;
        case (ir[3:0])
            4'h3: r16sel = (d_pg == 2'd2) ? 3'd3 : 3'd0;                          // SUBD ADDD CMPD / CMPU
            4'hC: r16sel = ir[6] ? 3'd0 : (d_pg == 2'd0) ? 3'd1 : (d_pg == 2'd1) ? 3'd2 : 3'd4;  // LDD / CMPX CMPY CMPS
            4'hD: r16sel = 3'd0;                                                  // STD
            4'hE, 4'hF: r16sel = ir[6] ? ((d_pg == 2'd1) ? 3'd4 : 3'd3) : ((d_pg == 2'd1) ? 3'd2 : 3'd1);
            default: ;
        endcase
        if (ir[7:2] == 6'b001100) r16sel = (ir[1:0] == 2'd0) ? 3'd1 : (ir[1:0] == 2'd1) ? 3'd2 :
                                           (ir[1:0] == 2'd2) ? 3'd4 : 3'd3;       // LEAX LEAY LEAS LEAU
    end
    logic [15:0] r16;
    always_comb begin
        case (r16sel)
            3'd1: r16 = rx;  3'd2: r16 = ry;  3'd3: r16 = ru;  3'd4: r16 = rs;
            default: r16 = rd;
        endcase
    end
    wire        sel_b = ir[7] ? ir[6] : ir[4];                                    // 80-BF / 40: A, C0-FF / 50: B
    wire  [7:0] r8    = sel_b ? rb : ra;

    wire ind = pb[7] & pb[4];                                                    // indexed indirect

    // ------------------------------------------------------------------ branch condition (low nibble)
    logic bcond;
    always_comb begin
        case (ir[3:0])
            4'h0: bcond = 1'b1;
            4'h1: bcond = 1'b0;
            4'h2: bcond = ~(cc[0] | cc[2]);
            4'h3: bcond =   cc[0] | cc[2];
            4'h4: bcond = ~cc[0];
            4'h5: bcond =  cc[0];
            4'h6: bcond = ~cc[2];
            4'h7: bcond =  cc[2];
            4'h8: bcond = ~cc[1];
            4'h9: bcond =  cc[1];
            4'hA: bcond = ~cc[3];
            4'hB: bcond =  cc[3];
            4'hC: bcond = ~(cc[3] ^ cc[1]);
            4'hD: bcond =   cc[3] ^ cc[1];
            4'hE: bcond = ~(cc[2] | (cc[3] ^ cc[1]));
            default: bcond = cc[2] | (cc[3] ^ cc[1]);
        endcase
    end
    wire lb_taken = (ir == 8'h16) | (ir == 8'h17) | bcond;          // LBRA / LBSR always; page-1 $20 = LBRA

    // ------------------------------------------------------------------ unary ALU (NEG .. CLR) on u_in
    logic  [7:0] u_in, u_r, u_cc;
    logic        u_wr;
    always_comb begin
        u_in = (st == ST_INH) ? r8 : tmp[7:0];
        u_cc = cc;
        u_wr = 1'b1;
        u_r  = u_in;
        case (ir[3:0])
            4'h0, 4'h1: begin u_r = 8'h00 - u_in; u_cc[0] = (u_in != 8'h00); u_cc[1] = (u_in == 8'h80); end   // NEG
            4'h2: if (cc[0]) begin u_r = ~u_in; u_cc[1] = 1'b0; u_cc[0] = 1'b1; end                         // XNC: COM
                  else begin u_r = 8'h00 - u_in; u_cc[0] = (u_in != 8'h00); u_cc[1] = (u_in == 8'h80); end  //      NEG
            4'h3: begin u_r = ~u_in; u_cc[1] = 1'b0; u_cc[0] = 1'b1; end                                     // COM
            4'h4, 4'h5: begin u_r = {1'b0, u_in[7:1]}; u_cc[0] = u_in[0]; end                                // LSR
            4'h6: begin u_r = {cc[0], u_in[7:1]}; u_cc[0] = u_in[0]; end                                     // ROR
            4'h7: begin u_r = {u_in[7], u_in[7:1]}; u_cc[0] = u_in[0]; end                                   // ASR
            4'h8: begin u_r = {u_in[6:0], 1'b0}; u_cc[0] = u_in[7]; u_cc[1] = u_in[7] ^ u_in[6]; end         // ASL
            4'h9: begin u_r = {u_in[6:0], cc[0]}; u_cc[0] = u_in[7]; u_cc[1] = u_in[7] ^ u_in[6]; end        // ROL
            4'hA: begin u_r = u_in - 8'h01; u_cc[1] = (u_in == 8'h80); end                                   // DEC
            4'hB: begin u_r = u_in - 8'h01; u_cc[1] = (u_in == 8'h80); u_cc[0] = (u_in != 8'h00); end        // XDEC
            4'hC: begin u_r = u_in + 8'h01; u_cc[1] = (u_in == 8'h7F); end                                   // INC
            4'hD: begin u_r = u_in; u_cc[1] = 1'b0; u_wr = 1'b0; end                                         // TST
            4'hE: begin u_r = 8'h00; u_cc[1] = 1'b0; end                                                     // XCLR (C kept)
            default: begin u_r = 8'h00; u_cc[1] = 1'b0; u_cc[0] = 1'b0; end                                  // CLR
        endcase
        u_cc[3] = u_r[7];
        u_cc[2] = (u_r == 8'h00);
    end

    // ------------------------------------------------------------------ 16-bit arithmetic (SUBD ADDD CMPx)
    // Timing: the register select and ADD / SUB choice come from ir / pg, which change only at an op-code / prefix
    // fetch cyc_end; the results are taken at a later cyc_end (>= 4 clk on), so registered copies of the selects feed
    // the adder.  (r16 itself, comb from r16sel, still serves the store data and write_r16.)
    logic [16:0] t17;
    logic        a16_v;
    wire         a16_add = (ir[3:0] == 4'h3) & ir[6] & (d_pg == 2'd0);              // ADDD
    logic  [2:0] r16sel_q;
    logic        a16_add_q;
    always_ff @(posedge clk) begin r16sel_q <= r16sel; a16_add_q <= a16_add; end
    logic [15:0] r16a;
    always_comb begin
        case (r16sel_q)
            3'd1: r16a = rx;  3'd2: r16a = ry;  3'd3: r16a = ru;  3'd4: r16a = rs;
            default: r16a = rd;
        endcase
    end
    always_comb begin
        if (a16_add_q) begin
            t17   = {1'b0, r16a} + {1'b0, tmp};
            a16_v = ~(r16a[15] ^ tmp[15]) & (r16a[15] ^ t17[15]);
        end else begin
            t17   = {1'b0, r16a} - {1'b0, tmp};
            a16_v = (r16a[15] ^ tmp[15]) & (r16a[15] ^ t17[15]);
        end
    end

    // ------------------------------------------------------------------ DAA (MAME daa(), matches the PM table)
    logic  [7:0] daa_k;
    logic  [8:0] daa_t;
    always_comb begin
        daa_k = 8'h00;
        if (ra[3:0] > 4'h9 || cc[5]) daa_k[3:0] = 4'h6;
        if ((ra[7:4] > 4'h8 && ra[3:0] > 4'h9) || ra[7:4] > 4'h9 || cc[0]) daa_k[7:4] = 4'h6;
        daa_t = {1'b0, ra} + {1'b0, daa_k};
    end
    wire [15:0] mul_r = ra * rb;

    // ------------------------------------------------------------------ TFR / EXG register reads (MAME rules)
    function automatic logic [15:0] rd816(input logic [3:0] n, input logic [15:0] d_, input logic [15:0] x_,
                                          input logic [15:0] y_, input logic [15:0] u_, input logic [15:0] s_,
                                          input logic [15:0] p_, input logic [7:0] a_, input logic [7:0] b_,
                                          input logic [7:0] c_, input logic [7:0] dp_, input logic hi_dup);
        case (n)
            4'h0: rd816 = d_;  4'h1: rd816 = x_;  4'h2: rd816 = y_;  4'h3: rd816 = u_;  4'h4: rd816 = s_;
            4'h5: rd816 = p_;
            4'h8: rd816 = {8'hFF, a_};
            4'h9: rd816 = {8'hFF, b_};
            4'hA: rd816 = {hi_dup ? c_ : 8'hFF, c_};
            4'hB: rd816 = {hi_dup ? dp_ : 8'hFF, dp_};
            default: rd816 = 16'hFFFF;
        endcase
    endfunction
    // TFR (and EXG with an 8-bit first register) read CC / DP as cc:cc / dp:dp; EXG 16-bit first: $FF:cc
    wire        exg_16first = ~tmp[7];
    wire [15:0] tfr_src  = rd816(tmp[7:4], rd, rx, ry, ru, rs, pc, ra, rb, cc, rdp, 1'b1);
    wire [15:0] exg_r1   = rd816(tmp[7:4], rd, rx, ry, ru, rs, pc, ra, rb, cc, rdp, ~exg_16first);
    wire [15:0] exg_r2   = rd816(tmp[3:0], rd, rx, ry, ru, rs, pc, ra, rb, cc, rdp, ~exg_16first);

    // ------------------------------------------------------------------ push / pull byte selection
    logic  [2:0] pbit_hi, pbit_lo;      // highest / lowest set bit of pmask
    always_comb begin
        pbit_hi = 3'd0; pbit_lo = 3'd7;
        for (int i = 0; i < 8; i++) if (pmask[i]) pbit_hi = 3'(i);
        for (int i = 7; i >= 0; i--) if (pmask[i]) pbit_lo = 3'(i);
    end
    wire [15:0] us_other = use_u ? rs : ru;
    logic [7:0] push_byte;
    always_comb begin
        case (pbit_hi)
            3'd7: push_byte = phalf ? pc[15:8] : pc[7:0];
            3'd6: push_byte = phalf ? us_other[15:8] : us_other[7:0];
            3'd5: push_byte = phalf ? ry[15:8] : ry[7:0];
            3'd4: push_byte = phalf ? rx[15:8] : rx[7:0];
            3'd3: push_byte = rdp;
            3'd2: push_byte = rb;
            3'd1: push_byte = ra;
            default: push_byte = cc;
        endcase
    end
    wire push_16 = pbit_hi >= 3'd4;
    wire pull_16 = pbit_lo >= 3'd4;

    // ------------------------------------------------------------------ interrupt request (Figure 14 order)
    // levels / NMI latch as seen at this cycle's end (sampled at the previous cycle's Q fall)
    wire take_nmi  = nmi_lat;
    wire take_firq = ~firq_s2 & ~cc[6];
    wire take_irq  = ~irq_s2 & ~cc[4];
    wire any_int   = take_nmi | take_firq | take_irq;
    wire sync_wake = nmi_lat | ~firq_s2 | ~irq_s2;                  // SYNC: any line, mask ignored

    // ------------------------------------------------------------------ per-cycle control: bus + next state
    logic  [3:0] asrc;
    logic  [2:0] wsrc;
    logic        c_rw, c_dead, c_tri, c_bs, c_busy, c_last, c_halted;
    logic  [4:0] nst;
    logic  [3:0] nk;
    logic        is_imm;
    assign is_imm = (d_mode == M_IMM);

    // the cycles of an indexed form after the postbyte (expand_6809.py IDX_*; 16-bit "NNNN+4(5)" = FFFF, see
    // verify/dscmp/README.md F1); returns the address source of cycle n and whether it is the form's last
    function automatic logic [4:0] idxf(input logic [7:0] p, input logic [3:0] n);
        // {last, asrc[3:0]}
        logic [3:0] s; logic l;
        s = AS_FFFF; l = 1'b0;
        if (!p[7]) begin s = (n == 0) ? AS_PC : AS_FFFF; l = (n == 1); end                   // 5-bit: PC, FFFF
        else case (p[3:0])
            4'h0, 4'h2: begin s = (n == 0) ? AS_PC : AS_FFFF; l = (n == 2); end              // ,R+ ,-R
            4'h1, 4'h3: begin s = (n == 0) ? AS_PC : AS_FFFF; l = (n == 3); end              // ,R++ ,--R
            4'h4:       begin s = AS_PC; l = 1'b1; end                                       // ,R
            4'h5, 4'h6: begin s = (n == 0) ? AS_PC : AS_FFFF; l = (n == 1); end              // B,R A,R
            4'h8, 4'hC: begin s = (n == 0) ? AS_PC : AS_FFFF; l = (n == 1); end              // n8,R n8,PCR
            4'h9:       begin s = (n <= 1) ? AS_PC : AS_FFFF; l = (n == 4); end              // n16,R
            4'hB:       begin s = (n == 0) ? AS_PC : (n == 1) ? AS_PC1 : AS_FFFF; l = (n == 4); end   // D,R
            4'hD:       begin s = (n <= 1) ? AS_PC : AS_FFFF; l = (n == 5); end              // n16,PCR
            default:    begin s = (n <= 1) ? AS_PC : AS_FFFF; l = (n == 2); end              // [n16] (and illegal)
        endcase
        idxf = {l, s};
    endfunction
    wire [4:0] idxf_now = idxf(pb, k);

    // op-segment cycle count - 1 (READ8 0 .. JSR 1 then the push)
    logic [3:0] op_lastk;
    always_comb begin
        case (d_op)
            O_READ8, O_STORE8: op_lastk = 4'd0;
            O_LOAD16, O_STORE16: op_lastk = 4'd1;
            O_RMW, O_TST, O_ARITH16: op_lastk = 4'd2;
            O_JSR: op_lastk = 4'd1;
            default: op_lastk = 4'd0;              // LEA: one FFFF
        endcase
    end

    // boundary: next state when an instruction ends
    logic [4:0] bnd_st;
    always_comb begin
        if (!halt_s2)                bnd_st = ST_HALT;
        else if (any_int)            bnd_st = ST_INT;
        else                         bnd_st = ST_FETCH;
    end

    always_comb begin
        asrc = AS_FFFF; wsrc = WS_NONE; c_rw = 1'b1; c_dead = 1'b0; c_tri = 1'b0; c_bs = 1'b0; c_busy = 1'b0;
        c_last = 1'b0; c_halted = 1'b0;
        nst = st; nk = k + 4'd1;
        case (st)
            ST_RST: begin
                // RESET low: FFFE; after release three FFFE cycles, vector FFFE / FFFF, a VMA cycle (Figure 6)
                asrc = (k == 4'd4) ? AS_VEC1 : (k == 4'd5) ? AS_FFFF : AS_FFFE;
                c_bs = (k == 4'd3) | (k == 4'd4);
                c_busy = (k == 4'd3);
                c_dead = (k == 4'd5);
                if (k == 4'd5) begin c_last = 1'b1; nst = bnd_st; nk = 4'd0; end
            end
            ST_FETCH: begin
                asrc = AS_PC; nk = 4'd0;
                // decode happens in the datapath (opin); next state chosen there (nst is a placeholder: the AVMA
                // look-ahead only needs "not dead", which every first cycle after a fetch is)
                nst = ST_INH;
            end
            ST_PREFIX: begin asrc = AS_PC; nk = 4'd0; nst = ST_INH; end
            ST_BR8: begin
                asrc = (k == 0) ? AS_PC : AS_FFFF; c_dead = (k == 1);
                if (k == 1) begin
                    nk = 4'd0;
                    if (ir == 8'h8D) nst = ST_BSR; else begin c_last = 1'b1; nst = bnd_st; end
                end
            end
            ST_BR16: begin
                asrc = (k <= 1) ? AS_PC : AS_FFFF; c_dead = (k >= 2);
                if ((k == 2 && !lb_taken) || k == 3) begin
                    nk = 4'd0;
                    if (ir == 8'h17 && d_pg == 2'd0) nst = ST_BSR; else begin c_last = 1'b1; nst = bnd_st; end
                end
            end
            ST_BSR: begin
                asrc = (k == 0 && !HITACHI_BUS) ? AS_TGT : AS_FFFF;
                c_dead = (k == 1) | HITACHI_BUS;
                if (k == 1) begin nst = ST_PUSH; nk = 4'd0; end
            end
            ST_INH: begin
                // DC @ PC (NNNN+1) ; ABX + 1, MUL + 9 dead cycles
                asrc = (k == 0) ? AS_PC : AS_FFFF; c_dead = (k != 0);
                if ((ir == 8'h3A && k == 1) || (ir == 8'h3D && k == 9) || (ir != 8'h3A && ir != 8'h3D)) begin
                    c_last = 1'b1; nst = bnd_st; nk = 4'd0;
                end
            end
            ST_RTS: begin
                asrc = (k == 0) ? AS_PC : (k == 3) ? AS_FFFF : AS_SP; c_dead = (k == 3);
                if (k == 3) begin c_last = 1'b1; nst = bnd_st; nk = 4'd0; end
            end
            ST_SWI: begin
                asrc = (k == 0) ? AS_PC : AS_FFFF; c_dead = (k == 1);
                if (k == 1) begin nst = ST_PUSH; nk = 4'd0; end
            end
            ST_RTI: begin
                asrc = (k == 0) ? AS_PC : AS_SP;
                if (k == 1) begin nst = ST_PULL; nk = 4'd0; end
            end
            ST_SYNC: begin asrc = AS_PC; nst = ST_SYNCW; nk = 4'd0; end
            ST_SYNCW: begin
                c_tri = 1'b1; c_halted = 1'b1;
                if (sync_wake) nst = ST_SYNCL;
            end
            ST_SYNCL: begin
                // last cycle of SYNC: bus still floating, BA already low (6809E Figure 16)
                c_tri = 1'b1; c_last = 1'b1;
                // mask set: the next cycle is the fetch from PC+1 (Figure 17 Note 1); HALT is checked as usual
                nst = bnd_st; nk = 4'd0;
            end
            ST_CWAI: begin
                asrc = (k <= 1) ? AS_PC : AS_FFFF; c_dead = (k == 2);
                if (k == 2) begin nst = ST_PUSH; nk = 4'd0; end
            end
            ST_CWAIW: begin
                asrc = AS_FFFF; c_dead = 1'b1; nk = 4'd0;
                if (!halt_s2) begin c_tri = 1'b1; c_dead = 1'b0; c_halted = 1'b1; end  // HALT in CWAI: BA = BS = 1
                else if (any_int) begin nst = ST_VEC; nk = 4'd1; end
            end
            ST_TFR: begin
                asrc = (k == 0) ? AS_PC : AS_FFFF; c_dead = (k != 0);
                if ((ir == 8'h1F && k == 4) || (ir == 8'h1E && k == 6)) begin c_last = 1'b1; nst = bnd_st; nk = 4'd0; end
            end
            ST_PSHPUL: begin
                // post byte ; FFFF ; FFFF ; [PSH: DC @ Stack]
                asrc = (k == 0) ? AS_PC : (k == 3) ? AS_SP : AS_FFFF; c_dead = (k == 1) | (k == 2);
                if (!ir[0] && k == 3) begin nst = (pmask == 8'h00) ? bnd_st : ST_PUSH; c_last = (pmask == 8'h00); nk = 4'd0; end
                if (ir[0] && k == 2) begin nst = (pmask == 8'h00) ? ST_PULT : ST_PULL; nk = 4'd0; end
            end
            ST_PUSH: begin
                asrc = AS_SPD; c_rw = 1'b0; wsrc = WS_PUSH; nk = 4'd0;
                if ((pmask & ~(8'h01 << pbit_hi)) == 8'h00 && (!push_16 || phalf)) begin
                    case (pnext)
                        PN_VEC:   nst = ST_VEC;
                        PN_CWAIW: nst = ST_CWAIW;
                        default:  begin c_last = 1'b1; nst = bnd_st; end              // PSH, JSR / BSR (PN_JMP)
                    endcase
                end
            end
            ST_PULL: begin
                asrc = AS_SP; nk = 4'd0;
                if ((pmask & ~(8'h01 << pbit_lo)) == 8'h00 && (!pull_16 || phalf)) nst = ST_PULT;
            end
            ST_PULT: begin asrc = AS_SP; c_last = 1'b1; nst = bnd_st; nk = 4'd0; end   // DC @ Stack
            ST_CCIMM: begin
                asrc = AS_PC;
                if (k == 1) begin c_last = 1'b1; nst = bnd_st; nk = 4'd0; end
            end
            ST_DIR: begin
                asrc = (k == 0) ? AS_PC : AS_FFFF; c_dead = (k == 1);
                if (k == 1) begin nk = 4'd0; if (d_op == O_JMP) begin c_last = 1'b1; nst = bnd_st; end else nst = ST_OP; end
            end
            ST_EXT: begin
                asrc = (k <= 1) ? AS_PC : AS_FFFF; c_dead = (k == 2);
                if (k == 2) begin nk = 4'd0; if (d_op == O_JMP) begin c_last = 1'b1; nst = bnd_st; end else nst = ST_OP; end
            end
            ST_IDX: begin asrc = AS_PC; nst = ST_IDXF; nk = 4'd0; end              // post byte
            ST_IDXF: begin
                asrc = idxf_now[3:0]; c_dead = (idxf_now[3:0] == AS_FFFF);
                if (idxf_now[4]) begin
                    nk = 4'd0;
                    if (ind || pb == 8'h9F) nst = ST_IND;
                    else if (d_op == O_JMP) begin c_last = 1'b1; nst = bnd_st; end
                    else nst = ST_OP;
                end
            end
            ST_IND: begin
                asrc = (k == 0) ? AS_EA : (k == 1) ? AS_EA1 : AS_FFFF; c_dead = (k == 2); c_busy = (k == 0);
                if (k == 2) begin nk = 4'd0; if (d_op == O_JMP) begin c_last = 1'b1; nst = bnd_st; end else nst = ST_OP; end
            end
            ST_OP: begin
                case (d_op)
                    O_READ8:   asrc = is_imm ? AS_PC : AS_EA;
                    O_STORE8:  begin asrc = AS_EA; c_rw = 1'b0; wsrc = WS_R8; end
                    O_LOAD16:  begin asrc = is_imm ? AS_PC : (k == 0) ? AS_EA : AS_EA1; c_busy = (k == 0) & ~is_imm; end
                    O_STORE16: begin asrc = (k == 0) ? AS_EA : AS_EA1; c_rw = 1'b0; wsrc = (k == 0) ? WS_R16H : WS_R16L;
                                     c_busy = (k == 0); end
                    O_RMW:     begin asrc = (k == 1) ? AS_FFFF : AS_EA; c_rw = (k != 2); wsrc = WS_TMP;
                                     c_busy = (k <= 1); end
                    O_TST:     asrc = (k == 0) ? AS_EA : AS_FFFF;
                    O_ARITH16: begin asrc = (k == 2) ? AS_FFFF : is_imm ? AS_PC : (k == 0) ? AS_EA : AS_EA1;
                                     c_busy = (k == 0) & ~is_imm; end
                    O_JSR:     asrc = (k == 0) ? AS_EA : AS_FFFF;
                    default:   asrc = AS_FFFF;                                          // LEA
                endcase
                c_dead = (asrc == AS_FFFF);
                if (k == op_lastk) begin
                    nk = 4'd0;
                    if (d_op == O_JSR) nst = ST_PUSH; else begin c_last = 1'b1; nst = bnd_st; end
                end
            end
            ST_INT: begin
                // m: PC ; m+1: PC ; m+2: FFFF ; then stacking (Figures 8 / 9)
                asrc = (k <= 1) ? AS_PC : AS_FFFF; c_dead = (k == 2);
                if (k == 2) begin nst = ST_PUSH; nk = 4'd0; end
            end
            ST_VEC: begin
                // [FFFF] ; vector high ; vector low ; FFFF   (CWAI enters at k = 1: its wait cycles were the FFFF)
                asrc = (k == 1) ? AS_VEC : (k == 2) ? AS_VEC1 : AS_FFFF;
                c_dead = (k == 0) | (k == 3); c_bs = (k == 1) | (k == 2); c_busy = (k == 1);
                if (k == 3) begin c_last = 1'b1; nst = bnd_st; nk = 4'd0; end
            end
            ST_HALT: begin
                c_tri = 1'b1; c_halted = 1'b1; c_last = 1'b1; nk = 4'd0;
                if (halt_s2) nst = ST_HREL;
            end
            ST_HREL: begin
                // released: one dead cycle (BA = BS = 0, bus not yet driven: Figure 7), then the boundary checks
                c_tri = 1'b1; c_last = 1'b1; nk = 4'd0;
                nst = any_int ? ST_INT : ST_FETCH;
            end
            default: begin c_tri = 1'b1; c_halted = 1'b1; end                          // ST_DMA (handled below)
        endcase
    end

    // ------------------------------------------------------------------ phase / cycle timing
    // MRDY low stretches E high / Q low (ph3) in quarter cycles: valid-memory cycles, and HALT / DMA bus-grant cycles
    // ("MRDY may also be used to stretch clocks when bus control has been transferred"), never a dead (VMA) cycle
    // (dbg_dead = this cycle's dead flag, registered at the cycle start: keeps the decode out of the enable path)
    // phase source: the cen4 counter, or the E / Q edge that happened this clk (EXT_EQ)
    logic eq_e_p, eq_q_p;
    always_ff @(posedge clk) begin eq_e_p <= e_in; eq_q_p <= q_in; end
    wire       eq_qr = q_in & ~eq_q_p, eq_er = e_in & ~eq_e_p, eq_qf = ~q_in & eq_q_p, eq_ef = ~e_in & eq_e_p;
    wire       cen   = EXT_EQ ? (eq_qr | eq_er | eq_qf | eq_ef) : cen4;
    // EXT_EQ: the reset sequence starts on a cycle boundary (Figure 6): the internal reset ends at the first E fall
    // after the pin goes high, whatever phase the board's clock is in.  cen4 models: the pin as is.
    logic rst_al_n;
    always_ff @(posedge clk) if (!reset_n) rst_al_n <= 1'b0; else if (eq_ef) rst_al_n <= 1'b1;
    wire  rstn = EXT_EQ ? rst_al_n : reset_n;
    wire [1:0] phc   = EXT_EQ ? (eq_qr ? 2'd0 : eq_er ? 2'd1 : eq_qf ? 2'd2 : 2'd3) : ph;
    wire adv = cen & ~(phc == 2'd3 & ~mrdy & (dma_ov | ~dbg_dead));
    assign cyc_end = adv & (phc == 2'd3) & rstn;          // (EXT_EQ: E falls during reset are not cycles)
    wire cyc_run   = cyc_end & ~dma_ov;     // a CPU cycle ends (DMA / BREQ cycles stop the internal clocks)
    wire q_fall    = cen & (phc == 2'd2) & ~dma_ov;
    wire q_rise    = cen & (phc == 2'd0);

    // ------------------------------------------------------------------ address / data for a cycle
    logic [15:0] addr_n;
    logic  [7:0] wdat_n;
    always_comb begin
        case (asrc)
            AS_PC:   addr_n = pc;
            AS_PC1:  addr_n = pc + 16'd1;
            AS_EA:   addr_n = ea;
            AS_EA1:  addr_n = ea + 16'd1;
            AS_SPD:  addr_n = sp - 16'd1;
            AS_SP:   addr_n = sp;
            AS_TGT:  addr_n = tgt;
            AS_VEC:  addr_n = vec;
            AS_VEC1: addr_n = vec | 16'h0001;
            AS_FFFE: addr_n = 16'hFFFE;
            default: addr_n = 16'hFFFF;
        endcase
        case (wsrc)
            WS_PUSH: wdat_n = push_byte;
            WS_R8:   wdat_n = r8;
            WS_R16H: wdat_n = r16[15:8];
            WS_R16L: wdat_n = r16[7:0];
            WS_TMP:  wdat_n = tmp[7:0];
            default: wdat_n = 8'hFF;
        endcase
    end

    // vector of a hardware interrupt about to be taken
    wire [15:0] int_vec = take_nmi ? 16'hFFFC : take_firq ? 16'hFFF6 : 16'hFFF8;

    // ------------------------------------------------------------------ datapath / sequencer
    always_ff @(posedge clk) begin
        if (adv) ph <= phc + 2'd1;
        dbg_ifetch <= 1'b0;
        dbg_int    <= 1'b0;

        // interrupt / HALT sampling at Q fall
        if (q_fall) begin
            irq_s1 <= irq_n; firq_s1 <= firq_n; halt_s1 <= halt_n;
            nmi_s0 <= nmi_s1; nmi_s1 <= nmi_n;
        end

        if (!rstn) begin
            ph <= 2'd0; st <= ST_RST; k <= 4'd0;
            cc <= cc | 8'h50; rdp <= 8'h00;                  // 1 -> F, I ; 0 -> DPR (Figure 14 RESET)
            nmi_armed <= 1'b0; nmi_lat <= 1'b0; nmi_s0 <= 1'b1; nmi_s1 <= 1'b1;
            irq_s1 <= 1'b1; firq_s1 <= 1'b1; halt_s1 <= 1'b1;
            irq_s2 <= 1'b1; firq_s2 <= 1'b1; halt_s2 <= 1'b1;
            int_hw <= 1'b0; use_u <= 1'b0; pg <= 2'd0;
            vec <= 16'hFFFE;
        end else if (cyc_run) begin
            // synchronised lines for the decision at the end of the NEXT cycle
            irq_s2 <= irq_s1; firq_s2 <= firq_s1; halt_s2 <= halt_s1;
            if (nmi_armed && nmi_s0 && !nmi_s1) nmi_lat <= 1'b1;   // NMI edge, latched only once S was loaded

            st <= nst; k <= nk;

            case (st)
                // ------------------------------------------------ reset
                ST_RST: begin
                    if (k == 4'd3) pc[15:8] <= din;
                    if (k == 4'd4) pc[7:0]  <= din;
                end
                // ------------------------------------------------ fetch / prefix: decode
                ST_FETCH, ST_PREFIX: begin
                    pc <= pc + 16'd1;
                    ir <= opin;
                    if (st == ST_FETCH) begin pg <= 2'd0; dbg_ifetch <= 1'b1; end
                    k  <= 4'd0;
                    if (opin == 8'h10 || opin == 8'h11) begin
                        pg <= (opin == 8'h10) ? 2'd1 : 2'd2;
                        st <= ST_PREFIX;
                    end else begin
                        // first state of the instruction: decided from the byte just fetched
                        st <= dispatch(st == ST_FETCH ? 2'd0 : pg, opin);
                        use_u <= (opin == 8'h36) | (opin == 8'h37);
                    end
                end
                // ------------------------------------------------ relative
                ST_BR8: begin
                    if (k == 0) begin pc <= pc + 16'd1; tgt <= pc + 16'd1 + {{8{din[7]}}, din}; end
                    if (k == 1 && ir != 8'h8D && bcond) pc <= tgt;
                    if (k == 1 && ir == 8'h8D) begin pmask <= 8'h80; phalf <= 1'b0; pnext <= PN_JMP; end
                end
                ST_BR16: begin
                    if (k == 0) begin pc <= pc + 16'd1; tmp[15:8] <= din; end
                    if (k == 1) begin pc <= pc + 16'd1; tgt <= pc + 16'd1 + {tmp[15:8], din}; end
                    if (c_last && lb_taken) pc <= tgt;
                    if (nst == ST_BSR) begin pmask <= 8'h80; phalf <= 1'b0; pnext <= PN_JMP; end
                end
                // ------------------------------------------------ inherent
                ST_INH: begin
                    if (k == 0) begin
                        if (ir[7:5] == 3'b010) begin                                // 4x / 5x: unary on A / B
                            cc <= u_cc;
                            if (u_wr) begin if (ir[4]) rb <= u_r; else ra <= u_r; end
                        end
                        case (ir)
                            8'h19: begin ra <= daa_t[7:0]; cc[3] <= daa_t[7]; cc[2] <= (daa_t[7:0] == 8'h00);  // DAA
                                         cc[1] <= 1'b0; if (daa_t[8]) cc[0] <= 1'b1; end
                            8'h1D: begin ra <= {8{rb[7]}}; cc[3] <= rb[7]; cc[2] <= (rb == 8'h00); end        // SEX
                            default: ;
                        endcase
                    end
                    if (k == 1 && ir == 8'h3A) rx <= rx + {8'h00, rb};                // ABX
                    if (k == 1 && ir == 8'h3D) begin ra <= mul_r[15:8]; rb <= mul_r[7:0];             // MUL
                                                     cc[2] <= (mul_r == 16'h0000); cc[0] <= mul_r[7]; end
                end
                ST_RTS: begin
                    if (k == 1) begin pc[15:8] <= din; if (use_u) ru <= ru + 16'd1; else rs <= rs + 16'd1; end
                    if (k == 2) begin pc[7:0]  <= din; if (use_u) ru <= ru + 16'd1; else rs <= rs + 16'd1; end
                end
                ST_SWI: begin
                    if (k == 1) begin
                        cc[7] <= 1'b1; pmask <= 8'hFF; phalf <= 1'b0; pnext <= PN_VEC; int_hw <= 1'b0;
                        int_kind <= 2'd3;
                        vec <= (d_pg == 2'd1) ? 16'hFFF4 : (d_pg == 2'd2) ? 16'hFFF2 : 16'hFFFA;
                    end
                end
                ST_RTI: begin
                    if (k == 1) begin
                        cc <= din; rs <= rs + 16'd1;
                        pmask <= din[7] ? 8'hFE : 8'h80; phalf <= 1'b0;
                    end
                end
                ST_CWAI: begin
                    if (k == 0) begin pc <= pc + 16'd1; cc <= cc & din; end
                    if (k == 2) begin cc[7] <= 1'b1; pmask <= 8'hFF; phalf <= 1'b0; pnext <= PN_CWAIW;
                                      int_hw <= 1'b0; end
                end
                ST_CWAIW: begin
                    if (nst == ST_VEC) begin
                        int_kind <= take_nmi ? 2'd0 : take_firq ? 2'd1 : 2'd2; vec <= int_vec;
                        if (take_nmi) nmi_lat <= 1'b0;
                    end
                end
                ST_TFR: begin
                    if (k == 0) begin pc <= pc + 16'd1; tmp[7:0] <= din; end
                    if (k == 1) begin
                        // executed in the first dead cycle (the result is only visible at the boundary)
                        if (ir == 8'h1F) write_tfr(tmp[3:0], tfr_src);
                        else begin
                            write_tfr(tmp[3:0], exg_r1);              // MAME order: second register, then first
                            write_tfr(tmp[7:4], exg_r2);
                        end
                    end
                end
                ST_PSHPUL: begin
                    if (k == 0) begin pc <= pc + 16'd1; pmask <= din; phalf <= 1'b0; pnext <= PN_BND; end
                end
                ST_PUSH: begin
                    if (use_u) ru <= ru - 16'd1; else rs <= rs - 16'd1;
                    if (push_16 && !phalf) phalf <= 1'b1;
                    else begin phalf <= 1'b0; pmask[pbit_hi] <= 1'b0; end
                    if (nst != ST_PUSH && pnext == PN_JMP) pc <= tgt;
                end
                ST_PULL: begin
                    if (use_u) ru <= ru + 16'd1; else rs <= rs + 16'd1;
                    if (pull_16 && !phalf) phalf <= 1'b1;
                    else begin phalf <= 1'b0; pmask[pbit_lo] <= 1'b0; end
                    case (pbit_lo)
                        3'd0: cc  <= din;
                        3'd1: ra  <= din;
                        3'd2: rb  <= din;
                        3'd3: rdp <= din;
                        3'd4: if (!phalf) rx[15:8] <= din; else rx[7:0] <= din;
                        3'd5: if (!phalf) ry[15:8] <= din; else ry[7:0] <= din;
                        3'd6: if (use_u) begin if (!phalf) rs[15:8] <= din; else rs[7:0] <= din; end
                              else       begin if (!phalf) ru[15:8] <= din; else ru[7:0] <= din; end
                        default: if (!phalf) pc[15:8] <= din; else pc[7:0] <= din;
                    endcase
                    if (pbit_lo == 3'd6 && use_u) nmi_armed <= 1'b1;               // PULU S: a write to S
                end
                ST_CCIMM: begin
                    if (k == 0) begin pc <= pc + 16'd1; if (ir == 8'h1A) cc <= cc | din; else cc <= cc & din; end
                end
                // ------------------------------------------------ addressing modes
                ST_DIR: begin
                    if (k == 0) begin pc <= pc + 16'd1; ea <= {rdp, din}; end
                    if (k == 1 && d_op == O_JMP) pc <= ea;
                end
                ST_EXT: begin
                    if (k == 0) begin pc <= pc + 16'd1; ea[15:8] <= din; end
                    if (k == 1) begin pc <= pc + 16'd1; ea[7:0] <= din; end
                    if (k == 2 && d_op == O_JMP) pc <= ea;
                end
                ST_IDX: begin
                    pc <= pc + 16'd1; pb <= din;
                    // EA base / register update (MAME order: ,R+ uses R then increments; ,-R decrements first)
                    if (!din[7]) ea <= idx_reg(din) + {{11{din[4]}}, din[4:0]};
                    else case (din[3:0])
                        4'h0: begin ea <= idx_reg(din); set_idx_reg(din, idx_reg(din) + 16'd1); end
                        4'h1: begin ea <= idx_reg(din); set_idx_reg(din, idx_reg(din) + 16'd2); end
                        4'h2: begin ea <= idx_reg(din) - 16'd1; set_idx_reg(din, idx_reg(din) - 16'd1); end
                        4'h3: begin ea <= idx_reg(din) - 16'd2; set_idx_reg(din, idx_reg(din) - 16'd2); end
                        4'h5: ea <= idx_reg(din) + {{8{rb[7]}}, rb};
                        4'h6: ea <= idx_reg(din) + {{8{ra[7]}}, ra};
                        4'hB: ea <= idx_reg(din) + rd;
                        4'h4, 4'h8, 4'h9: ea <= idx_reg(din);
                        default: ea <= 16'h0000;
                    endcase
                end
                ST_IDXF: begin
                    if (!pb[7]) ;
                    else case (pb[3:0])
                        4'h8: if (k == 0) begin pc <= pc + 16'd1; ea <= ea + {{8{din[7]}}, din}; end
                        4'hC: if (k == 0) begin pc <= pc + 16'd1; ea <= pc + 16'd1 + {{8{din[7]}}, din}; end
                        4'h9, 4'hD, 4'hF: begin
                            if (k == 0) begin pc <= pc + 16'd1; tmp[15:8] <= din; end
                            if (k == 1) begin
                                pc <= pc + 16'd1;
                                ea <= (pb[3:0] == 4'h9) ? ea + {tmp[15:8], din} :
                                      (pb[3:0] == 4'hD) ? pc + 16'd1 + {tmp[15:8], din} : {tmp[15:8], din};
                            end
                        end
                        default: ;
                    endcase
                    if (idxf_now[4] && !(ind || pb == 8'h9F) && d_op == O_JMP) pc <= ea;
                end
                ST_IND: begin
                    if (k == 0) tmp[15:8] <= din;
                    if (k == 1) ea <= {tmp[15:8], din};
                    if (k == 2 && d_op == O_JMP) pc <= ea;
                end
                // ------------------------------------------------ operation on the EA
                ST_OP: begin
                    if (is_imm && (d_op == O_READ8 || d_op == O_LOAD16 || (d_op == O_ARITH16 && k <= 1)))
                        pc <= pc + 16'd1;
                    case (d_op)
                        O_READ8: begin
                            tmp[7:0] <= din;
                            cc <= a8_cc_din(din);
                            if (a8_wr_din(din)) begin if (sel_b) rb <= a8_r_din(din); else ra <= a8_r_din(din); end
                        end
                        O_STORE8: begin cc[3] <= r8[7]; cc[2] <= (r8 == 8'h00); cc[1] <= 1'b0; end
                        O_LOAD16: begin
                            if (k == 0) tmp[15:8] <= din;
                            else begin
                                write_r16(r16sel, {tmp[15:8], din});
                                cc[3] <= tmp[15]; cc[2] <= ({tmp[15:8], din} == 16'h0000); cc[1] <= 1'b0;
                                if (r16sel == 3'd4) nmi_armed <= 1'b1;
                            end
                        end
                        O_STORE16: if (k == 1) begin cc[3] <= r16[15]; cc[2] <= (r16 == 16'h0000); cc[1] <= 1'b0; end
                        O_RMW: begin
                            if (k == 0) tmp[7:0] <= din;
                            if (k == 1) begin tmp[7:0] <= u_r; cc <= u_cc; end
                        end
                        O_TST: if (k == 0) begin
                            cc[3] <= din[7]; cc[2] <= (din == 8'h00); cc[1] <= 1'b0;
                        end
                        O_ARITH16: begin
                            if (k == 0) tmp[15:8] <= din;
                            if (k == 1) tmp[7:0] <= din;
                            if (k == 2) begin
                                cc[3] <= t17[15]; cc[2] <= (t17[15:0] == 16'h0000); cc[1] <= a16_v; cc[0] <= t17[16];
                                if (ir[3:0] == 4'h3 && d_pg == 2'd0) begin ra <= t17[15:8]; rb <= t17[7:0]; end  // SUBD ADDD
                            end
                        end
                        O_JSR: if (k == 1) begin tgt <= ea; pmask <= 8'h80; phalf <= 1'b0; pnext <= PN_JMP; end
                        O_LEA: begin
                            write_r16(r16sel, ea);
                            if (r16sel == 3'd1 || r16sel == 3'd2) cc[2] <= (ea == 16'h0000);
                            if (r16sel == 3'd4) nmi_armed <= 1'b1;
                        end
                        default: ;
                    endcase
                end
                // ------------------------------------------------ hardware interrupt entry
                ST_INT: begin
                    if (k == 2) begin
                        phalf <= 1'b0; pnext <= PN_VEC;
                        if (int_kind == 2'd1) begin cc[7] <= 1'b0; pmask <= 8'h81; end
                        else begin cc[7] <= 1'b1; pmask <= 8'hFF; end
                    end
                end
                ST_VEC: begin
                    if (k == 1) begin
                        pc[15:8] <= din;
                        // masks set after the stacking: SWI / NMI / FIRQ / CWAI-woken FIRQ or NMI: I and F; IRQ: I;
                        // SWI2 / SWI3: none
                        if (int_kind == 2'd3) begin if (d_pg == 2'd0 && ir == 8'h3F) cc[6:4] <= {1'b1, cc[5], 1'b1}; end
                        else if (int_kind == 2'd2) cc[4] <= 1'b1;
                        else begin cc[6] <= 1'b1; cc[4] <= 1'b1; end
                    end
                    if (k == 2) pc[7:0] <= din;
                    if (k == 3) int_hw <= 1'b0;
                end
                default: ;
            endcase

            // ---- boundary: interrupt entry bookkeeping (vector, priority, NMI latch clear)
            if (c_last && nst == ST_INT) begin
                vec <= int_vec; dbg_int <= 1'b1; k <= 4'd0; int_hw <= 1'b1;
                int_kind <= take_nmi ? 2'd0 : take_firq ? 2'd1 : 2'd2;
                if (take_nmi) nmi_lat <= 1'b0;
                use_u <= 1'b0;
            end
            if (c_last && nst == ST_FETCH) use_u <= 1'b0;
        end
    end

    // ------------------------------------------------------------------ helper functions used by the datapath
    function automatic logic [4:0] dispatch(input logic [1:0] p, input logic [7:0] o);
        logic [1:0] dp_;
        logic [4:0] s;
        dp_ = pg_valid(p, o) ? p : 2'd0;
        s = ST_INH;
        /* verilator lint_off CASEOVERLAP */
        casez (o)                                            // first match wins: $8D (BSR) before 1?00_????
            8'b0000_????: s = ST_DIR;
            8'b0110_????: s = ST_IDX;
            8'b0111_????: s = ST_EXT;
            8'b0010_????: s = (dp_ == 2'd1) ? ST_BR16 : ST_BR8;
            8'h16, 8'h17: s = ST_BR16;
            8'h13: s = ST_SYNC;
            8'h1A, 8'h1C: s = ST_CCIMM;
            8'h1E, 8'h1F: s = ST_TFR;
            8'b0011_00??: s = ST_IDX;
            8'b0011_01??: s = ST_PSHPUL;
            8'h39: s = ST_RTS;
            8'h3B: s = ST_RTI;
            8'h3C: s = ST_CWAI;
            8'h3F: s = ST_SWI;
            8'h8D: s = ST_BR8;
            8'b1?00_????: s = ST_OP;                         // immediate
            8'b1?01_????: s = ST_DIR;
            8'b1?10_????: s = ST_IDX;
            8'b1?11_????: s = ST_EXT;
            default: s = ST_INH;
        endcase
        /* verilator lint_on CASEOVERLAP */
        dispatch = s;
    endfunction

    function automatic logic [15:0] idx_reg(input logic [7:0] p);
        case (p[6:5])
            2'd0: idx_reg = rx;  2'd1: idx_reg = ry;  2'd2: idx_reg = ru;  default: idx_reg = rs;
        endcase
    endfunction

    task automatic set_idx_reg(input logic [7:0] p, input logic [15:0] v);
        case (p[6:5])
            2'd0: rx <= v;  2'd1: ry <= v;  2'd2: ru <= v;  default: begin rs <= v; end
        endcase
    endtask

    task automatic write_r16(input logic [2:0] n, input logic [15:0] v);
        case (n)
            3'd1: rx <= v;  3'd2: ry <= v;  3'd3: ru <= v;  3'd4: rs <= v;
            default: begin ra <= v[15:8]; rb <= v[7:0]; end
        endcase
    endtask

    task automatic write_tfr(input logic [3:0] n, input logic [15:0] v);
        case (n)
            4'h0: begin ra <= v[15:8]; rb <= v[7:0]; end
            4'h1: rx <= v;  4'h2: ry <= v;  4'h3: ru <= v;
            4'h4: begin rs <= v; nmi_armed <= 1'b1; end
            4'h5: pc <= v;
            4'h8: ra <= v[7:0];  4'h9: rb <= v[7:0];  4'hA: cc <= v[7:0];  4'hB: rdp <= v[7:0];
            default: ;
        endcase
    endtask

    // 8-bit ALU with the operand byte arriving this cycle
    function automatic logic [7:0] a8_r_din(input logic [7:0] m);
        logic [8:0] t;
        case (ir[3:0])
            4'h0, 4'h1, 4'h2: begin t = {1'b0, r8} - {1'b0, m} - {8'h00, (ir[3:0] == 4'h2) & cc[0]}; a8_r_din = t[7:0]; end
            4'h4, 4'h5: a8_r_din = r8 & m;
            4'h6: a8_r_din = m;
            4'h8: a8_r_din = r8 ^ m;
            4'h9, 4'hB: begin t = {1'b0, r8} + {1'b0, m} + {8'h00, (ir[3:0] == 4'h9) & cc[0]}; a8_r_din = t[7:0]; end
            4'hA: a8_r_din = r8 | m;
            default: a8_r_din = r8;
        endcase
    endfunction
    function automatic logic a8_wr_din(input logic [7:0] m);
        a8_wr_din = ~(ir[3:0] == 4'h1 || ir[3:0] == 4'h5 || ir[3:0] == 4'h3 || ir[3:0] == 4'h7 || ir[3:0] >= 4'hC);
    endfunction
    function automatic logic [7:0] a8_cc_din(input logic [7:0] m);
        logic [8:0] t; logic [7:0] c; logic [7:0] r;
        c = cc; r = 8'h00; t = 9'h000;
        case (ir[3:0])
            4'h0, 4'h1, 4'h2: begin
                t = {1'b0, r8} - {1'b0, m} - {8'h00, (ir[3:0] == 4'h2) & cc[0]};
                r = t[7:0]; c[0] = t[8]; c[1] = (r8[7] ^ m[7]) & (r8[7] ^ r[7]); end
            4'h4, 4'h5: begin r = r8 & m; c[1] = 1'b0; end
            4'h6: begin r = m; c[1] = 1'b0; end
            4'h8: begin r = r8 ^ m; c[1] = 1'b0; end
            4'h9, 4'hB: begin
                t = {1'b0, r8} + {1'b0, m} + {8'h00, (ir[3:0] == 4'h9) & cc[0]};
                r = t[7:0]; c[0] = t[8]; c[5] = r8[4] ^ m[4] ^ r[4];
                c[1] = ~(r8[7] ^ m[7]) & (r8[7] ^ r[7]); end
            4'hA: begin r = r8 | m; c[1] = 1'b0; end
            default: ;
        endcase
        c[3] = r[7]; c[2] = (r == 8'h00);
        a8_cc_din = c;
    endfunction

    // ------------------------------------------------------------------ DMA / BREQ (MC6809, Figures 13 / 14)
    // Sampled at E fall: low stops the CPU at the end of the current cycle; a dead cycle (BA = BS = 1) hands the bus
    // over, then DMA cycles while the pin stays low; after 14 DMA cycles the CPU takes the bus back for one cycle of
    // self-refresh with a leading (BA = BS = 0) and trailing (BA = BS = 1) dead cycle; release: one dead cycle
    // (BA = BS = 0), then the CPU continues.  The 14-cycle count is cleared only after two inactive cycles.
    always_ff @(posedge clk) begin
        if (!rstn) begin
            dma_ph <= 3'd0; dma_cnt <= 4'd0; dma_idle <= 2'd0;
        end else if (cyc_end) begin
            case (dma_ph)
                3'd0: begin
                    if (!dmabreq_n) begin dma_ph <= 3'd1; dma_idle <= 2'd0; end
                    else begin                                                      // second inactive cycle: clear
                        if (dma_idle == 2'd1) dma_cnt <= 4'd0;
                        if (dma_idle != 2'd2) dma_idle <= dma_idle + 2'd1;
                    end
                end
                3'd1, 3'd6: dma_ph <= dmabreq_n ? 3'd3 : 3'd2;
                3'd2: begin
                    if (dmabreq_n) dma_ph <= 3'd3;
                    else if (dma_cnt == 4'd13) begin dma_ph <= 3'd4; dma_cnt <= 4'd0; end
                    else dma_cnt <= dma_cnt + 4'd1;
                end
                3'd3: begin dma_ph <= 3'd0; dma_idle <= 2'd0; end
                3'd4: dma_ph <= 3'd5;
                default: dma_ph <= dmabreq_n ? 3'd0 : 3'd6;                     // 5: the refresh MPU cycle
            endcase
        end
    end

    // ------------------------------------------------------------------ pins
    // registered at the start of a bus cycle (one clk after cyc_end), from the now-current state
    logic pins_due;
    always_ff @(posedge clk) begin
        pins_due <= ~rstn | cyc_end;
        if (!rstn) begin
            a <= 16'hFFFE; rw <= 1'b1; ba <= 1'b0; bs <= 1'b0; dout <= 8'hFF; drive <= 1'b1;
            dbg_fetchcyc <= 1'b0; dbg_dead <= 1'b0;
        end else if (pins_due && dma_ov) begin
            // DMA / BREQ cycle: bus released; BA = BS = 1 except the dead cycles before the CPU uses the bus again
            a <= 16'hFFFF; rw <= 1'b1; drive <= 1'b0; dbg_fetchcyc <= 1'b0; dbg_dead <= 1'b0;
            ba <= (dma_ph != 3'd3) && (dma_ph != 3'd4);
            bs <= (dma_ph != 3'd3) && (dma_ph != 3'd4);
        end else if (pins_due) begin
            a     <= c_tri ? 16'hFFFF : addr_n;
            rw    <= c_rw | c_tri;
            dout  <= wdat_n;
            ba    <= c_halted;
            bs    <= c_bs | (c_halted & (st == ST_HALT || st == ST_CWAIW || (st == ST_SYNCW && !halt_s2)));
            drive <= ~c_tri;
            dbg_fetchcyc <= (st == ST_FETCH);
            dbg_dead <= c_dead;
        end
        // LIC / AVMA / BUSY at Q rise
        if (!rstn) begin
            lic <= 1'b0; avma <= 1'b0; busy <= 1'b0;
        end else if (cen && phc == 2'd0 && dma_ov) begin
            lic <= 1'b0; avma <= 1'b0; busy <= 1'b0;                             // (MC6809E has no DMA / BREQ)
        end else if (q_rise) begin
            // LIC: last cycle, hardware-interrupt stacking, halted (not in CWAI), SYNC from its execute cycle (Fig 16)
            lic  <= c_last | int_hw | (c_halted & (st != ST_CWAIW)) | (st == ST_SYNC);
            // AVMA: low in idle (SYNC / HALT / DMA) cycles and in the cycle before a dead ($FFFF) cycle; the cycle
            // before an idle state keeps it high (Figures 7 / 16: SYNC / HALT are not predicted)
            avma <= ~(c_halted | nx_dead);
            busy <= c_busy;
        end
    end

    // the next cycle is a dead ($FFFF) one: from the next-state logic (din-independent, see header).
    // (A plain always_comb without a nested case: Quartus 17's front end crashed on the function form.)
    logic nx_dead, op_nx_dead;
    wire [4:0] idxf_nk = idxf(pb, nk);
    always_comb begin
        if      (d_op == O_RMW)     op_nx_dead = (nk == 4'd1);
        else if (d_op == O_TST)     op_nx_dead = (nk != 4'd0);
        else if (d_op == O_ARITH16) op_nx_dead = (nk == 4'd2);
        else if (d_op == O_JSR)     op_nx_dead = (nk == 4'd1);
        else if (d_op == O_LEA)     op_nx_dead = 1'b1;
        else                        op_nx_dead = 1'b0;
    end
    always_comb begin
        case (nst)
            ST_CWAIW:  nx_dead = 1'b1;
            ST_BR8:    nx_dead = (nk == 4'd1);
            ST_BR16:   nx_dead = (nk >= 4'd2);
            ST_BSR:    nx_dead = (nk == 4'd1) | HITACHI_BUS;
            ST_INH:    nx_dead = (nk != 4'd0);
            ST_RTS:    nx_dead = (nk == 4'd3);
            ST_SWI:    nx_dead = (nk == 4'd1);
            ST_CWAI:   nx_dead = (nk == 4'd2);
            ST_TFR:    nx_dead = (nk != 4'd0);
            ST_PSHPUL: nx_dead = (nk == 4'd1) | (nk == 4'd2);
            ST_DIR:    nx_dead = (nk == 4'd1);
            ST_EXT:    nx_dead = (nk == 4'd2);
            ST_IDXF:   nx_dead = (idxf_nk[3:0] == AS_FFFF);
            ST_IND:    nx_dead = (nk == 4'd2);
            ST_INT:    nx_dead = (nk == 4'd2);
            ST_VEC:    nx_dead = (nk == 4'd0) | (nk == 4'd3);
            ST_RST:    nx_dead = (nk == 4'd5);
            ST_OP:     nx_dead = op_nx_dead;
            default:   nx_dead = 1'b0;            // FETCH, PREFIX, PUSH, PULL, ...; SYNC / HALT / DMA are not predicted
        endcase
    end

    // e / q: the clock state before this clk's enable (EXT_EQ: the board's levels, one clk late)
    assign e = EXT_EQ ? eq_e_p : ph[1];
    assign q = EXT_EQ ? eq_q_p : (ph[0] ^ ph[1]);

    assign dbg_pc = pc;  assign dbg_x = rx;  assign dbg_y = ry;  assign dbg_u = ru;  assign dbg_s = rs;
    assign dbg_a = ra;   assign dbg_b = rb;  assign dbg_dp = rdp; assign dbg_cc = cc;
    assign dbg_dma = dma_ov;

endmodule
