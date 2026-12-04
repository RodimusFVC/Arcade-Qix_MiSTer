// m6800sv_core.sv -- m6800sv CPU core: MC6800 (ISA = 6800: MC6800 / 6802 / 6808), MC6801 (ISA = 6801: 6801 / 6803 /
// 68701) and HD6301 (ISA = 6301: HD6301V1 / HD6303R / HD63701V0) instruction sets and buses.
// Copyright (C) 2026 Rodimus.  Clean-room design from the Motorola MC6800 / MC6802 datasheets, the M6800 Programming
// Reference Manual, the MC6801 Reference Manual and the Hitachi HD6301 / HD6303 Series Handbook (Claude/m6800sv/docs); bus
// cycles from the generated step ROMs m6800sv_seq_6800.sv / _6801.sv / _6301.sv (verify/datasheet/*_cycles.txt).
// ISA 6301 prefetches (Hitachi Table 3-3-1): a class's steps are the cycles AFTER its op-code fetch; the step that fetches
// the next op code (din = PF) loads the prefetch register, decoded at the instruction boundary.
//
// One clk; cen4 = four enables per E cycle; ph 0..3 counted by the core (ph0 = start of a bus cycle, data sampled
// on the cen4 that ends ph3 = E fall).  Outputs are registered and change only at the start of a bus cycle.
// The core knows nothing about on-chip RAM / peripherals: it issues bus cycles, the top decodes them.

module m6800sv_core #(
    parameter int ISA = 6800                // 6800 | 6801 | 6301
) (
    input  logic        clk,
    input  logic        cen4,
    input  logic        reset_n,        // synchronous to clk (the top synchronises the pin)
    input  logic        halt_n,
    input  logic        mr,             // memory ready (6802): 0 stretches E high, whole cycles
    input  logic        irq_n,          // IRQ (6800) / IRQ1 (6801)
    input  logic        nmi_n,
    input  logic        irq2,           // 6801: internal IRQ2 level (timer / SCI flags AND enables); tie 0 on the 6800
    input  logic [15:0] irq2_vec,       // 6801: IRQ2 priority encoder: FFF6 ICF / FFF4 OCF / FFF2 TOF / FFF0 SCI (default)
    input  logic        addr_err,       // 6301: the current cycle's address is not memory (op-code fetch -> TRAP); tie 0
    input  logic  [7:0] din,
    output logic [15:0] a,
    output logic  [7:0] dout,
    output logic        rw,
    output logic        vma,
    output logic        ba,
    output logic        e,
    output logic        q,
    output logic        cyc_end,        // one clk at the end of every bus cycle (for tops / testbenches)
    // debug / lockstep taps
    output logic [15:0] dbg_pc,
    output logic [15:0] dbg_x,
    output logic [15:0] dbg_sp,
    output logic  [7:0] dbg_a,
    output logic  [7:0] dbg_b,
    output logic  [7:0] dbg_cc,
    output logic        dbg_ifetch,     // the cycle that just ended was an op code fetch
    output logic        dbg_int,        // pulse: an interrupt entry (IRQ / NMI / WAI exit) starts
    output logic        dbg_fetchcyc,   // the current cycle is an op-code fetch (valid from the cycle start)
    output logic        dbg_sleep       // 6301: in sleep (SLP) or the WAI wait
);

    // ------------------------------------------------------------------ step ROM interface
    logic [5:0] cls;
    logic [3:0] step;
    logic [3:0] s_asrc, s_din, s_wsrc, s_act;
    logic [2:0] s_pcop;
    logic [1:0] s_spop;
    logic       s_rw, s_vma, s_last;

    localparam bit I63 = (ISA == 6301);
    localparam bit I01 = (ISA == 6801) || I63;     // the 6801 instruction set (D, ABX, MUL ...) and on-chip interrupts
    generate
        if (I63) begin : g_seq63
            m6800sv_seq_6301 u_seq (
                .cls(cls), .step(step), .asrc(s_asrc), .din(s_din), .wsrc(s_wsrc), .pcop(s_pcop), .spop(s_spop),
                .act(s_act), .rw(s_rw), .vma(s_vma), .last(s_last)
            );
        end else if (I01) begin : g_seq01
            m6800sv_seq_6801 u_seq (
                .cls(cls), .step(step), .asrc(s_asrc), .din(s_din), .wsrc(s_wsrc), .pcop(s_pcop), .spop(s_spop),
                .act(s_act), .rw(s_rw), .vma(s_vma), .last(s_last)
            );
        end else begin : g_seq00
            m6800sv_seq_6800 u_seq (
                .cls(cls), .step(step), .asrc(s_asrc), .din(s_din), .wsrc(s_wsrc), .pcop(s_pcop), .spop(s_spop),
                .act(s_act), .rw(s_rw), .vma(s_vma), .last(s_last)
            );
        end
    endgenerate

    // class ids (must match the generated ROMs' class order; 6'd63 = the class does not exist in this ISA)
    localparam logic [5:0] NO = 6'd63;
    function automatic logic [5:0] cid(input int c63, input int c01, input int c00);
        cid = I63 ? 6'(c63) : (ISA == 6801) ? 6'(c01) : 6'(c00);
    endfunction
    localparam logic [5:0] C_INH2 = cid(27, 27, 0),  C_INHDES = cid(30, 30, 1),  C_PSH = cid(36, 32, 2),
                           C_PUL = cid(35, 35, 3),   C_TSX = cid(32, 33, 4),     C_TXS = cid(33, 34, 5),
                           C_RTS = cid(39, 38, 6),   C_WAI = cid(41, 39, 7),     C_RTI = cid(42, 41, 8),
                           C_SWI = cid(43, 42, 9),   C_IMM8 = cid(0, 0, 10),     C_IMM16 = cid(1, 1, 11),
                           C_DIR8 = cid(2, 3, 12),   C_DIR16 = cid(4, 5, 13),    C_DIRSTA = cid(3, 4, 14),
                           C_DIRST16 = cid(5, 6, 15), C_EXTST16 = cid(23, 13, 16),
                           C_EXTJSR = cid(24, 17, 17), C_EXTJMP = cid(19, 9, 18), C_EXT8 = cid(20, 10, 19),
                           C_EXT16 = cid(22, 12, 20), C_EXTSTA = cid(21, 11, 21),
                           C_EXTRMW = cid(25, 14, 22), C_BCC = cid(45, 43, 23), C_BSR = cid(46, 44, 24),
                           C_IDXJMP = cid(9, 18, 25), C_IDX8 = cid(10, 19, 26), C_IDX16 = cid(12, 21, 27),
                           C_IDXSTA = cid(11, 20, 28), C_IDXRMW = cid(15, 23, 29),
                           C_IDXST16 = cid(13, 22, 30), C_IDXJSR = cid(14, 26, 31),
                           C_IRQ = cid(48, 45, 32),  C_RST = cid(49, 46, 33),    C_WAIX = cid(50, 47, 34),
                           C_ILL1 = cid(63, 63, 35), C_ILL2 = cid(63, 63, 36),   C_ILL3 = cid(63, 63, 37),
                           C_STAIM = cid(63, 63, 38), C_STSIM = cid(63, 63, 39), C_JSRDIR = cid(6, 63, 40),
                           // 6801 / 6301
                           C_IMMA16 = cid(1, 2, 63), C_DIRA16 = cid(4, 7, 63), C_DIRJSR = cid(6, 8, 63),
                           C_EXTTST = cid(20, 15, 63), C_EXTA16 = cid(22, 16, 63), C_IDXTST = cid(10, 24, 63),
                           C_IDXA16 = cid(12, 25, 63), C_ABX = cid(28, 28, 63), C_ASLD = cid(29, 29, 63),
                           C_INX = cid(31, 31, 63),  C_PSHX = cid(38, 36, 63),   C_PULX = cid(37, 37, 63),
                           C_MUL = cid(40, 40, 63),
                           // 6301 only
                           C_DIRTIM = cid(7, 63, 63), C_DIRAIM = cid(8, 63, 63), C_IDXTIM = cid(16, 63, 63),
                           C_IDXCLR = cid(17, 63, 63), C_IDXAIM = cid(18, 63, 63), C_EXTCLR = cid(26, 63, 63),
                           C_DAAX = cid(34, 63, 63), C_SLP = cid(44, 63, 63),   C_UND = cid(47, 63, 63);

    // step ROM field codes (gen_steps.py lists)
    localparam logic [3:0] A_PC = 4'd0, A_PCM1 = 4'd1, A_SP = 4'd2, A_X = 4'd3, A_EA = 4'd4, A_EA1 = 4'd5,
                           A_XNC = 4'd6, A_FFFF = 4'd7, A_VEC = 4'd8, A_VEC1 = 4'd9, A_TGT = 4'd10,
                           A_SUBNC = 4'd11, A_RES = 4'd12, A_SP1 = 4'd13;
    localparam logic [3:0] D_NONE = 4'd0, D_OPC = 4'd1, D_EAH = 4'd2, D_EAL = 4'd3, D_OPH = 4'd4, D_OPL = 4'd5,
                           D_OFF = 4'd6, D_PCH = 4'd7, D_PCL = 4'd8, D_CC = 4'd9, D_A = 4'd10, D_B = 4'd11,
                           D_XH = 4'd12, D_XL = 4'd13, D_PF = 4'd14, D_IMM = 4'd15;
    localparam logic [3:0] W_NONE = 4'd0, W_PCL = 4'd1, W_PCH = 4'd2, W_XL = 4'd3, W_XH = 4'd4, W_A = 4'd5,
                           W_B = 4'd6, W_CC = 4'd7, W_ACC = 4'd8, W_RGH = 4'd9, W_RGL = 4'd10, W_RES = 4'd11;
    localparam logic [2:0] P_KEEP = 3'd0, P_INC = 3'd1, P_LOADEA = 3'd2, P_LOADOP = 3'd3, P_LOADTGT = 3'd4, P_DEC = 3'd5;
    localparam logic [1:0] S_KEEP = 2'd0, S_DEC = 2'd1, S_INC = 2'd2;
    localparam logic [3:0] X_NONE = 4'd0, X_EADIR = 4'd1, X_EAIDX = 4'd2, X_EAIDXNC = 4'd3, X_EXEC = 4'd4,
                           X_EXEC16 = 4'd5, X_BRANCH = 4'd6, X_SETI = 4'd7, X_EAIDXD = 4'd9, X_VECSEL = 4'd10;

    // ------------------------------------------------------------------ registers
    logic  [7:0] ra, rb, ir, off, eah, eal, oph, opl, res8;
    logic [15:0] rx, rsp, pc, tgt, vec, opa;
    logic  [5:0] ccr;                   // H I N Z V C
    logic  [1:0] ph;
    logic        halted, waiting, nmi_q, nmi_pend, rst_seq;
    logic  [7:0] pf, imm;               // 6301: prefetched op code; AIM / OIM / EIM / TIM immediate byte
    logic        pf_err, sleeping, trap_pend;

    wire [15:0] ea = {eah, eal};
    wire        is_b = ir[7] ? ir[6] : (ir[7:4] == 4'h3) ? ir[0] : ir[4];  // 80-FF: bit 6; PSH / PUL: bit 0; 40 / 50: bit 4
    wire  [7:0] acc = is_b ? rb : ra;

    // ------------------------------------------------------------------ phase / cycle timing
    // freeze: MR low holds E high (ph2); halted / waiting idle cycles keep running (BA high, VMA low).
    wire adv = cen4 & ~(ph == 2'd2 & ~mr);
    assign cyc_end = adv & (ph == 2'd3);

    // ------------------------------------------------------------------ data in for this step
    // din_opl: the step's "operand low byte arrives now" select, registered (timing: cls / step change only at cyc_end,
    // cyc_end edges are >= 4 clk apart, so the registered copy is valid well before the next cyc_end that uses it)
    logic din_opl;
    always_ff @(posedge clk) din_opl <= (s_din == D_OPL);
    wire  [7:0] opv  = din_opl ? din : opl;
    wire [15:0] op16 = din_opl ? {oph, din} : {oph, opl};

    // ------------------------------------------------------------------ opcode decode (MC6800)
    logic [5:0] dcls, dcls00, dcls01;
    logic       dill;
    always_comb begin
        dill = 1'b0;
        dcls00 = C_INH2;
        /* verilator lint_off CASEOVERLAP */
        casez (din)  // first match wins: explicit opcodes before the 8x..Fx patterns
            8'h01, 8'h06, 8'h07, 8'h0A, 8'h0B, 8'h0C, 8'h0D, 8'h0E, 8'h0F,
            8'h10, 8'h11, 8'h16, 8'h17, 8'h19, 8'h1B:                        dcls00 = C_INH2;
            8'h08, 8'h09, 8'h31, 8'h34:                                      dcls00 = C_INHDES;
            8'h20, 8'h21, 8'h22, 8'h23, 8'h24, 8'h25, 8'h26, 8'h27, 8'h28, 8'h29,
            8'h2A, 8'h2B, 8'h2C, 8'h2D, 8'h2E, 8'h2F:                        dcls00 = C_BCC;
            8'h30:                                                           dcls00 = C_TSX;
            8'h35:                                                           dcls00 = C_TXS;
            8'h32, 8'h33:                                                    dcls00 = C_PUL;
            8'h36, 8'h37:                                                    dcls00 = C_PSH;
            8'h39:                                                           dcls00 = C_RTS;
            8'h3B:                                                           dcls00 = C_RTI;
            8'h3E:                                                           dcls00 = C_WAI;
            8'h3F:                                                           dcls00 = C_SWI;
            8'h40, 8'h43, 8'h44, 8'h46, 8'h47, 8'h48, 8'h49, 8'h4A, 8'h4C, 8'h4D, 8'h4F,
            8'h50, 8'h53, 8'h54, 8'h56, 8'h57, 8'h58, 8'h59, 8'h5A, 8'h5C, 8'h5D, 8'h5F: dcls00 = C_INH2;
            8'h60, 8'h63, 8'h64, 8'h66, 8'h67, 8'h68, 8'h69, 8'h6A, 8'h6C, 8'h6D, 8'h6F: dcls00 = C_IDXRMW;
            8'h6E:                                                           dcls00 = C_IDXJMP;
            8'h70, 8'h73, 8'h74, 8'h76, 8'h77, 8'h78, 8'h79, 8'h7A, 8'h7C, 8'h7D, 8'h7F: dcls00 = C_EXTRMW;
            8'h7E:                                                           dcls00 = C_EXTJMP;
            8'h8D:                                                           dcls00 = C_BSR;
            8'h8C, 8'h8E, 8'hCE:                                             dcls00 = C_IMM16;
            8'h9C, 8'h9E, 8'hDE:                                             dcls00 = C_DIR16;
            8'h9F, 8'hDF:                                                    dcls00 = C_DIRST16;
            8'hAC, 8'hAE, 8'hEE:                                             dcls00 = C_IDX16;
            8'hAF, 8'hEF:                                                    dcls00 = C_IDXST16;
            8'hAD:                                                           dcls00 = C_IDXJSR;
            8'hBC, 8'hBE, 8'hFE:                                             dcls00 = C_EXT16;
            8'hBF, 8'hFF:                                                    dcls00 = C_EXTST16;
            8'hBD:                                                           dcls00 = C_EXTJSR;
            8'h97, 8'hD7:                                                    dcls00 = C_DIRSTA;
            8'hA7, 8'hE7:                                                    dcls00 = C_IDXSTA;
            8'hB7, 8'hF7:                                                    dcls00 = C_EXTSTA;
            8'b1?00_????: if (din[3:0] != 4'h3 && din[3:0] != 4'h7 && din[3:0] != 4'hC && din[3:0] != 4'hD &&
                              din[3:0] != 4'hE && din[3:0] != 4'hF) dcls00 = C_IMM8;  else dill = 1'b1;
            8'b1?01_????: if (din[3:0] != 4'h3 && din[3:0] != 4'h7 && din[3:0] < 4'hC) dcls00 = C_DIR8; else dill = 1'b1;
            8'b1?10_????: if (din[3:0] != 4'h3 && din[3:0] < 4'hC) dcls00 = C_IDX8; else dill = 1'b1;
            8'b1?11_????: if (din[3:0] != 4'h3 && din[3:0] < 4'hC) dcls00 = C_EXT8; else dill = 1'b1;
            default:                                                         dill = 1'b1;
        endcase
        // undocumented op codes, as MAME implements them (verify/datasheet/mc6800_undoc_mame.txt, #unverified)
        if (dill) begin
            case (din)
                8'h61, 8'h62, 8'h65, 8'h6B, 8'h83, 8'h93, 8'hA3, 8'hC3, 8'hD3, 8'hDC, 8'hDD, 8'hE3, 8'hEC,
                8'hED:                                                       dcls00 = C_ILL2;
                8'h71, 8'h72, 8'h75, 8'h7B, 8'hB3, 8'hCC, 8'hCD, 8'hF3, 8'hFC, 8'hFD: dcls00 = C_ILL3;
                8'h87, 8'hC7:                                                dcls00 = C_STAIM;
                8'h8F, 8'hCF:                                                dcls00 = C_STSIM;
                8'h9D:                                                       dcls00 = C_JSRDIR;
                default:                                                     dcls00 = C_ILL1;
            endcase
        end
        /* verilator lint_on CASEOVERLAP */
    end

    // ------------------------------------------------------------------ opcode decode (MC6801)
    always_comb begin
        dcls01 = C_INH2;                    // undefined op codes: two-cycle no-op (the bench keeps them out)
        /* verilator lint_off CASEOVERLAP */
        casez (din)  // first match wins
            8'h04, 8'h05:                                                    dcls01 = C_ASLD;      // LSRD ASLD
            8'h08, 8'h09:                                                    dcls01 = C_INX;       // INX DEX
            8'b0010_????:                                                    dcls01 = C_BCC;       // incl. BRN
            8'h30:                                                           dcls01 = C_TSX;
            8'h31, 8'h34:                                                    dcls01 = C_INHDES;    // INS DES
            8'h32, 8'h33:                                                    dcls01 = C_PUL;
            8'h35:                                                           dcls01 = C_TXS;
            8'h36, 8'h37:                                                    dcls01 = C_PSH;
            8'h38:                                                           dcls01 = C_PULX;
            8'h39:                                                           dcls01 = C_RTS;
            8'h3A:                                                           dcls01 = C_ABX;
            8'h3B:                                                           dcls01 = C_RTI;
            8'h3C:                                                           dcls01 = C_PSHX;
            8'h3D:                                                           dcls01 = C_MUL;
            8'h3E:                                                           dcls01 = C_WAI;
            8'h3F:                                                           dcls01 = C_SWI;
            8'h6E:                                                           dcls01 = C_IDXJMP;
            8'h6D:                                                           dcls01 = C_IDXTST;
            8'b0110_????:                                                    dcls01 = C_IDXRMW;
            8'h7E:                                                           dcls01 = C_EXTJMP;
            8'h7D:                                                           dcls01 = C_EXTTST;
            8'b0111_????:                                                    dcls01 = C_EXTRMW;
            8'h8D:                                                           dcls01 = C_BSR;
            8'h9D:                                                           dcls01 = C_DIRJSR;
            8'hAD:                                                           dcls01 = C_IDXJSR;
            8'hBD:                                                           dcls01 = C_EXTJSR;
            8'h83, 8'h8C, 8'hC3:                                             dcls01 = C_IMMA16;    // SUBD CPX ADDD
            8'h93, 8'h9C, 8'hD3:                                             dcls01 = C_DIRA16;
            8'hA3, 8'hAC, 8'hE3:                                             dcls01 = C_IDXA16;
            8'hB3, 8'hBC, 8'hF3:                                             dcls01 = C_EXTA16;
            8'h8E, 8'hCC, 8'hCE:                                             dcls01 = C_IMM16;     // LDS LDD LDX
            8'h9E, 8'hDC, 8'hDE:                                             dcls01 = C_DIR16;
            8'hAE, 8'hEC, 8'hEE:                                             dcls01 = C_IDX16;
            8'hBE, 8'hFC, 8'hFE:                                             dcls01 = C_EXT16;
            8'h9F, 8'hDD, 8'hDF:                                             dcls01 = C_DIRST16;   // STS STD STX
            8'hAF, 8'hED, 8'hEF:                                             dcls01 = C_IDXST16;
            8'hBF, 8'hFD, 8'hFF:                                             dcls01 = C_EXTST16;
            8'h97, 8'hD7:                                                    dcls01 = C_DIRSTA;
            8'hA7, 8'hE7:                                                    dcls01 = C_IDXSTA;
            8'hB7, 8'hF7:                                                    dcls01 = C_EXTSTA;
            8'b1?00_????: dcls01 = C_IMM8;
            8'b1?01_????: dcls01 = C_DIR8;
            8'b1?10_????: dcls01 = C_IDX8;
            8'b1?11_????: dcls01 = C_EXT8;
            default:      dcls01 = C_INH2;
        endcase
        /* verilator lint_on CASEOVERLAP */
    end
    // ------------------------------------------------------------------ opcode decode (HD6301, Hitachi op-code map)
    // nxop = the op code the next instruction runs: the byte arriving now (fetch step) or the prefetch register.
    logic [7:0] nxop;
    logic [5:0] dcls63;
    logic       dtrap;                  // undefined op code (op-code error -> TRAP)
    always_comb begin
        dcls63 = C_INH2;
        dtrap  = 1'b0;
        /* verilator lint_off CASEOVERLAP */
        casez (nxop)  // first match wins
            8'h00, 8'h02, 8'h03, 8'h14, 8'h15, 8'h1C, 8'h1D, 8'h1E, 8'h1F,
            8'h41, 8'h42, 8'h45, 8'h4B, 8'h4E, 8'h51, 8'h52, 8'h55, 8'h5B, 8'h5E,
            8'h87, 8'h8F, 8'hC7, 8'hCD, 8'hCF:                               dtrap  = 1'b1;
            8'h04, 8'h05:                                                    dcls63 = C_ASLD;      // LSRD ASLD
            8'h08, 8'h09:                                                    dcls63 = C_INX;       // INX DEX
            8'h12, 8'h13:                                                    dcls63 = C_UND;       // MAME: X += (SP+1)
            8'h18, 8'h19:                                                    dcls63 = C_DAAX;      // XGDX DAA
            8'h1A:                                                           dcls63 = C_SLP;
            8'b0010_????:                                                    dcls63 = C_BCC;
            8'h30:                                                           dcls63 = C_TSX;
            8'h31, 8'h34:                                                    dcls63 = C_INHDES;
            8'h32, 8'h33:                                                    dcls63 = C_PUL;
            8'h35:                                                           dcls63 = C_TXS;
            8'h36, 8'h37:                                                    dcls63 = C_PSH;
            8'h38:                                                           dcls63 = C_PULX;
            8'h39:                                                           dcls63 = C_RTS;
            8'h3A:                                                           dcls63 = C_ABX;
            8'h3B:                                                           dcls63 = C_RTI;
            8'h3C:                                                           dcls63 = C_PSHX;
            8'h3D:                                                           dcls63 = C_MUL;
            8'h3E:                                                           dcls63 = C_WAI;
            8'h3F:                                                           dcls63 = C_SWI;
            8'h61, 8'h62, 8'h65:                                             dcls63 = C_IDXAIM;    // AIM OIM EIM ,X
            8'h6B:                                                           dcls63 = C_IDXTIM;
            8'h6D:                                                           dcls63 = C_IDX8;      // TST ,X: read only
            8'h6E:                                                           dcls63 = C_IDXJMP;
            8'h6F:                                                           dcls63 = C_IDXCLR;
            8'b0110_????:                                                    dcls63 = C_IDXRMW;
            8'h71, 8'h72, 8'h75:                                             dcls63 = C_DIRAIM;    // AIM OIM EIM direct
            8'h7B:                                                           dcls63 = C_DIRTIM;
            8'h7D:                                                           dcls63 = C_EXT8;      // TST ext: read only
            8'h7E:                                                           dcls63 = C_EXTJMP;
            8'h7F:                                                           dcls63 = C_EXTCLR;
            8'b0111_????:                                                    dcls63 = C_EXTRMW;
            8'h8D:                                                           dcls63 = C_BSR;
            8'h9D:                                                           dcls63 = C_DIRJSR;
            8'hAD:                                                           dcls63 = C_IDXJSR;
            8'hBD:                                                           dcls63 = C_EXTJSR;
            8'h83, 8'h8C, 8'hC3, 8'h8E, 8'hCC, 8'hCE:                         dcls63 = C_IMM16;
            8'h93, 8'h9C, 8'hD3, 8'h9E, 8'hDC, 8'hDE:                         dcls63 = C_DIR16;
            8'hA3, 8'hAC, 8'hE3, 8'hAE, 8'hEC, 8'hEE:                         dcls63 = C_IDX16;
            8'hB3, 8'hBC, 8'hF3, 8'hBE, 8'hFC, 8'hFE:                         dcls63 = C_EXT16;
            8'h9F, 8'hDD, 8'hDF:                                             dcls63 = C_DIRST16;
            8'hAF, 8'hED, 8'hEF:                                             dcls63 = C_IDXST16;
            8'hBF, 8'hFD, 8'hFF:                                             dcls63 = C_EXTST16;
            8'h97, 8'hD7:                                                    dcls63 = C_DIRSTA;
            8'hA7, 8'hE7:                                                    dcls63 = C_IDXSTA;
            8'hB7, 8'hF7:                                                    dcls63 = C_EXTSTA;
            8'b1?00_????: dcls63 = C_IMM8;
            8'b1?01_????: dcls63 = C_DIR8;
            8'b1?10_????: dcls63 = C_IDX8;
            8'b1?11_????: dcls63 = C_EXT8;
            default:      dcls63 = C_INH2;
        endcase
        /* verilator lint_on CASEOVERLAP */
    end
    assign dcls = I63 ? dcls63 : I01 ? dcls01 : dcls00;

    // ------------------------------------------------------------------ ALU (8-bit, by opcode)
    logic  [7:0] alu_r;
    logic  [5:0] alu_cc;
    logic        alu_wr;               // result goes to the accumulator / memory
    logic  [8:0] t9;
    logic        hc;
    logic  [4:0] hc5;
    logic  [7:0] src_a, src_m;
    always_comb begin
        alu_cc = ccr;
        alu_r  = 8'h00;
        alu_wr = 1'b0;
        t9     = 9'h000;
        hc     = 1'b0;
        hc5    = 5'h00;
        // operands: inherent A/B ops use the accumulator, memory ops (60 / 70) use the operand
        src_a  = acc;
        src_m  = opv;
        if (ir[7:4] == 4'h4 || ir[7:4] == 4'h5) src_m = acc;
        // -------- read-modify-write / inherent single-operand group (x0 .. xF of 4 / 5 / 6 / 7)
        if (ir[7:6] == 2'b01) begin
            alu_wr = 1'b1;
            case (ir[3:0])
                4'h0: begin t9 = {1'b0, 8'h00} - {1'b0, src_m}; alu_r = t9[7:0];                       // NEG
                            alu_cc[1] = (alu_r == 8'h80); alu_cc[0] = (alu_r != 8'h00); end
                4'h3: begin alu_r = ~src_m; alu_cc[1] = 1'b0; alu_cc[0] = 1'b1; end                      // COM
                4'h4: begin alu_r = {1'b0, src_m[7:1]}; alu_cc[0] = src_m[0];                            // LSR
                            alu_cc[1] = alu_r[7] ^ src_m[0]; end
                4'h6: begin alu_r = {ccr[0], src_m[7:1]}; alu_cc[0] = src_m[0];                          // ROR
                            alu_cc[1] = alu_r[7] ^ src_m[0]; end
                4'h7: begin alu_r = {src_m[7], src_m[7:1]}; alu_cc[0] = src_m[0];                        // ASR
                            alu_cc[1] = alu_r[7] ^ src_m[0]; end
                4'h8: begin alu_r = {src_m[6:0], 1'b0}; alu_cc[0] = src_m[7];                            // ASL
                            alu_cc[1] = alu_r[7] ^ src_m[7]; end
                4'h9: begin alu_r = {src_m[6:0], ccr[0]}; alu_cc[0] = src_m[7];                          // ROL
                            alu_cc[1] = alu_r[7] ^ src_m[7]; end
                4'hA: begin alu_r = src_m - 8'h01; alu_cc[1] = (src_m == 8'h80); end                     // DEC
                4'hC: begin alu_r = src_m + 8'h01; alu_cc[1] = (src_m == 8'h7F); end                     // INC
                4'hD: begin alu_r = src_m; alu_cc[1] = 1'b0; alu_cc[0] = 1'b0; alu_wr = 1'b0; end         // TST
                4'hF: begin alu_r = 8'h00; alu_cc[1] = 1'b0; alu_cc[0] = 1'b0; end                       // CLR
                4'h1: if (I63) begin alu_r = src_m & imm; alu_cc[1] = 1'b0; end else alu_wr = 1'b0;        // AIM
                4'h2: if (I63) begin alu_r = src_m | imm; alu_cc[1] = 1'b0; end else alu_wr = 1'b0;        // OIM
                4'h5: if (I63) begin alu_r = src_m ^ imm; alu_cc[1] = 1'b0; end else alu_wr = 1'b0;        // EIM
                4'hB: begin alu_wr = 1'b0; if (I63) begin alu_r = src_m & imm; alu_cc[1] = 1'b0; end end  // TIM
                default: alu_wr = 1'b0;
            endcase
            alu_cc[3] = alu_r[7];
            alu_cc[2] = (alu_r == 8'h00);
        end
        // -------- two-operand group (8x .. Fx, low nibble 0..B)
        if (ir[7] && ir[3:0] < 4'hC) begin
            case (ir[3:0])
                4'h0, 4'h1, 4'h2: begin                                                                  // SUB CMP SBC
                    t9 = {1'b0, src_a} - {1'b0, src_m} - {8'h00, (ir[3:0] == 4'h2) & ccr[0]};
                    alu_r = t9[7:0]; alu_cc[0] = t9[8];
                    alu_cc[1] = (src_a[7] ^ src_m[7]) & (src_a[7] ^ alu_r[7]);
                    alu_wr = (ir[3:0] != 4'h1); end
                4'h4, 4'h5: begin alu_r = src_a & src_m; alu_cc[1] = 1'b0; alu_wr = (ir[3:0] == 4'h4); end // AND BIT
                4'h6: begin alu_r = src_m; alu_cc[1] = 1'b0; alu_wr = 1'b1; end                          // LDA
                4'h8: begin alu_r = src_a ^ src_m; alu_cc[1] = 1'b0; alu_wr = 1'b1; end                  // EOR
                4'h9, 4'hB: begin                                                                        // ADC ADD
                    t9 = {1'b0, src_a} + {1'b0, src_m} + {8'h00, (ir[3:0] == 4'h9) & ccr[0]};
                    alu_r = t9[7:0]; alu_cc[0] = t9[8];
                    hc5 = {1'b0, src_a[3:0]} + {1'b0, src_m[3:0]} + {4'h0, (ir[3:0] == 4'h9) & ccr[0]}; hc = hc5[4];
                    alu_cc[5] = hc;
                    alu_cc[1] = ~(src_a[7] ^ src_m[7]) & (src_a[7] ^ alu_r[7]);
                    alu_wr = 1'b1; end
                4'hA: begin alu_r = src_a | src_m; alu_cc[1] = 1'b0; alu_wr = 1'b1; end                  // ORA
                default: ;
            endcase
            alu_cc[3] = alu_r[7];
            alu_cc[2] = (alu_r == 8'h00);
        end
    end

    // 16-bit loads / CPX (op16 = operand); 6800 CPX: N, V from the high-byte subtraction, Z from both, C unchanged
    logic [15:0] r16;
    logic  [8:0] cph;
    always_comb begin
        r16 = (ir[6] || ir[3:0] == 4'hC) ? rx : rsp;                // CPX / LDX / STX : X, LDS / STS : SP
        if (I01) begin                                              // 6801: STD / LDD use D; STX / LDX X; STS / LDS SP
            if (ir[3:0] == 4'hD || ir[3:0] == 4'h3 || (ir[3:0] == 4'hC && ir[6])) r16 = {ra, rb};
            else if (ir[3:0] == 4'hC) r16 = rx;
            else r16 = ir[6] ? rx : rsp;
        end
        cph = {1'b0, rx[15:8]} - {1'b0, op16[15:8]};
    end
    // 6801 16-bit arithmetic: SUBD / ADDD on D, CPX on X (all of N Z V C)
    wire [16:0] sub_d = {1'b0, ra, rb} - {1'b0, op16};
    wire [16:0] add_d = {1'b0, ra, rb} + {1'b0, op16};
    wire [16:0] cpx_x = {1'b0, rx} - {1'b0, op16};
    wire [15:0] asld_r = {ra[6:0], rb, 1'b0};
    wire [15:0] lsrd_r = {1'b0, ra, rb[7:1]};
    wire [15:0] mul_r  = ra * rb;

    // branch condition (low nibble of the op code)
    logic bcond;
    always_comb begin
        case (ir[3:0])
            4'h0: bcond = 1'b1;                                  // BRA
            4'h2: bcond = ~(ccr[0] | ccr[2]);                    // BHI
            4'h3: bcond =   ccr[0] | ccr[2];                     // BLS
            4'h4: bcond = ~ccr[0];                               // BCC
            4'h5: bcond =  ccr[0];                               // BCS
            4'h6: bcond = ~ccr[2];                               // BNE
            4'h7: bcond =  ccr[2];                               // BEQ
            4'h8: bcond = ~ccr[1];                               // BVC
            4'h9: bcond =  ccr[1];                               // BVS
            4'hA: bcond = ~ccr[3];                               // BPL
            4'hB: bcond =  ccr[3];                               // BMI
            4'hC: bcond = ~(ccr[3] ^ ccr[1]);                    // BGE
            4'hD: bcond =   ccr[3] ^ ccr[1];                     // BLT
            4'hE: bcond = ~(ccr[2] | (ccr[3] ^ ccr[1]));         // BGT
            4'hF: bcond =   ccr[2] | (ccr[3] ^ ccr[1]);          // BLE
            default: bcond = 1'b0;
        endcase
    end

    // SBA / CBA / ABA
    wire [8:0] sb9 = {1'b0, ra} - {1'b0, rb};
    wire [8:0] ab9 = {1'b0, ra} + {1'b0, rb};
    wire [4:0] abh = {1'b0, ra[3:0]} + {1'b0, rb[3:0]};

    // DAA (M68PRM table): correction from H, C and the two nibbles
    logic [7:0] daa_r;
    logic       daa_c;
    logic [7:0] daa_k;
    always_comb begin
        daa_k = 8'h00;
        daa_c = ccr[0];
        if (ccr[5] || ra[3:0] > 4'h9) daa_k[3:0] = 4'h6;
        if (ccr[0] || ra[7:4] > 4'h9 || (ra[7:4] > 4'h8 && ra[3:0] > 4'h9)) begin daa_k[7:4] = 4'h6; daa_c = 1'b1; end
        daa_r = ra + daa_k;
    end

    // ------------------------------------------------------------------ address / write data for a step
    logic [15:0] addr_n;
    logic  [7:0] wdat_n;
    wire         modsp = (ir == 8'h31) | (ir == 8'h34) | (ir == 8'h35);     // INS / DES / TXS change SP
    always_comb begin
        case (s_asrc)
            A_PC:    addr_n = pc;
            A_PCM1:  addr_n = pc - 16'd1;
            A_SP:    addr_n = rsp;
            A_X:     addr_n = rx;
            A_EA:    addr_n = ea;
            A_EA1:   addr_n = ea + 16'd1;
            A_XNC:   addr_n = {rx[15:8], rx[7:0] + off};
            A_FFFF:  addr_n = 16'hFFFF;
            A_VEC:   addr_n = vec;
            A_VEC1:  addr_n = vec | 16'h0001;
            A_TGT:   addr_n = tgt;
            A_SUBNC: addr_n = {opa[15:8], tgt[7:0]};
            A_RES:   addr_n = modsp ? rsp : rx;
            A_SP1:   addr_n = rsp + 16'd1;
            default: addr_n = 16'hFFFF;
        endcase
        case (s_wsrc)
            W_PCL:   wdat_n = pc[7:0];
            W_PCH:   wdat_n = pc[15:8];
            W_XL:    wdat_n = rx[7:0];
            W_XH:    wdat_n = rx[15:8];
            W_A:     wdat_n = ra;
            W_B:     wdat_n = rb;
            W_CC:    wdat_n = {2'b11, ccr};
            W_ACC:   wdat_n = acc;
            W_RGH:   wdat_n = r16[15:8];
            W_RGL:   wdat_n = r16[7:0];
            W_RES:   wdat_n = res8;
            default: wdat_n = 8'hFF;
        endcase
    end

    // ------------------------------------------------------------------ sequencer
    // I-bit timing (MC6800 datasheet Figure 10, ITMP): CLI writes ITMP, and ITMP is copied to I only after the next
    // interrupt check, so the check after CLI still sees the old I (registers update on the same edge here: free).
    // SEI and TAP go through "1 -> I" before the check, so IRQ is ALWAYS blocked at their boundary (TAP: whatever A's
    // I bit is; TAP;TAP blocks twice -- MAME: "if the next opcode is TAP, IRQ is blocked again").  RTI pulls CC early
    // in its sequence, so its boundary sees the pulled I (MAME: rti -> check_irq_lines).
    wire i_set_now = s_last & (cls == C_INH2) & ((ir == 8'h0F) | (ir == 8'h06));
    // 6801 (RM 5.3): IRQ1 / IRQ2 / NMI sampled at every E fall into S-R flip-flops; IRQ1 has one more synchronising
    // cycle (irq1_s = the level sampled at the previous E fall); IRQ2 is the internal level, unsynchronised; the I bit
    // holds the IRQ1 / IRQ2 flip-flops reset.
    logic irq1_s, irq1_ff, irq2_ff;
    wire irq01_req = irq1_ff | ~irq1_s | irq2_ff | irq2;
    // 6301 (Fig. 2-7-1): the request lines are tested at the end of the instruction's last cycle (IRQ1 level, IRQ2 =
    // flags AND enables); sleep is released by any request before the I-bit gate (Fig. 2-7-2) or NMI
    wire irq63_req = ~irq_n | irq2;
    wire nmi_now   = nmi_pend | (nmi_q & ~nmi_n);
    wire wake63    = nmi_now | irq63_req;
    wire irq_take = (I63 ? irq63_req : I01 ? irq01_req : ~irq_n) & ~ccr[4] & ~i_set_now;
    // 6301: the op code the next instruction starts with, and whether its fetch hit a non-memory address
    assign nxop = (s_din == D_PF) ? din : pf;
    wire nx_err = (s_din == D_PF) ? addr_err : pf_err;
    wire tst_rmw  = (ir[3:0] == 4'hD) & (cls == C_IDXRMW || cls == C_EXTRMW); // TST ind / ext: no write strobe

    always_ff @(posedge clk) begin
        if (adv) ph <= ph + 2'd1;
        dbg_ifetch <= 1'b0;
        dbg_int    <= 1'b0;

        // ---- start of a bus cycle: drive the pins for (cls, step)
        if (adv && ph == 2'd3 || (!reset_n)) begin
            // (pins for the NEXT step are set at the end of this one, below)
        end

        if (!reset_n) begin
            ph <= 2'd0; cls <= C_RST; step <= 4'd1; rst_seq <= 1'b1;
            halted <= 1'b0; waiting <= 1'b0; nmi_pend <= 1'b0; nmi_q <= 1'b1;
            irq1_s <= 1'b1; irq1_ff <= 1'b0; irq2_ff <= 1'b0;
            ccr[4] <= 1'b1; vec <= 16'hFFFE;
            sleeping <= 1'b0; trap_pend <= 1'b0; pf_err <= 1'b0;
        end else if (cyc_end) begin
            // NMI is edge sensitive: latched on the falling edge, sampled once per cycle
            nmi_q <= nmi_n;
            if (nmi_q && !nmi_n) nmi_pend <= 1'b1;
            irq1_s <= irq_n;
            if (ccr[4]) begin irq1_ff <= 1'b0; irq2_ff <= 1'b0; end
            else begin if (!irq1_s) irq1_ff <= 1'b1; if (irq2) irq2_ff <= 1'b1; end

            if (sleeping) begin
                // 6301 SLP: idle cycles until a request (masked or not) arrives; then step 4 (the fetch) runs
                if (wake63) sleeping <= 1'b0;
            end else if (halted || waiting) begin
                // idle cycle; leave on HALT high (at the boundary) / an interrupt (WAI)
                // HALT released: the interrupt checks of the instruction boundary (datasheet: NMI / IRQ latched while
                // halted are acted on as soon as the MPU is taken out of the halted mode)
                if (halted && halt_n) begin
                    halted <= 1'b0;
                    if (nmi_pend || (nmi_q && !nmi_n)) begin
                        cls <= C_IRQ; step <= 4'd1; vec <= 16'hFFFC; nmi_pend <= 1'b0; dbg_int <= 1'b1;
                    end else if (~irq_n & ~ccr[4]) begin
                        cls <= C_IRQ; step <= 4'd1; vec <= 16'hFFF8; dbg_int <= 1'b1;
                    end
                end
                if (waiting && (nmi_pend || (nmi_q && !nmi_n) || irq_take)) begin
                    waiting <= 1'b0;
                    cls <= C_WAIX; step <= 4'd1; dbg_int <= 1'b1;
                    // (6801: the NMI f/f stays set until the vector choice, VECSEL)
                    if (nmi_pend || (nmi_q && !nmi_n)) begin vec <= 16'hFFFC; if (!I01) nmi_pend <= 1'b0; end
                    else vec <= 16'hFFF8;
                end
            end else begin
                // ---- complete the step that just ended: data in, side effects
                case (s_din)
                    D_OPC: begin ir <= din; opa <= pc; dbg_ifetch <= 1'b1; end
                    D_EAH: eah <= din;
                    D_EAL: eal <= din;
                    D_OPH: oph <= din;
                    D_OPL: opl <= din;
                    D_OFF: off <= din;
                    D_PCH: pc[15:8] <= din;
                    D_PCL: pc[7:0]  <= din;
                    D_CC:  ccr <= din[5:0];
                    D_A:   ra <= din;
                    D_B:   rb <= din;
                    D_XH:  rx[15:8] <= din;
                    D_XL:  rx[7:0]  <= din;
                    D_PF:  begin pf <= din; pf_err <= addr_err; end
                    D_IMM: imm <= din;
                    default: ;
                endcase
                case (s_pcop)
                    P_INC:     pc <= pc + 16'd1;
                    P_LOADEA:  pc <= (s_din == D_EAL) ? {eah, din} :
                                     (s_act == X_EAIDX) ? rx + {8'h00, off} : ea;
                    P_LOADTGT: if (cls == C_BSR || bcond) pc <= tgt;
                    P_DEC:     pc <= pc - 16'd1;
                    default: ;
                endcase
                case (s_spop)
                    S_DEC: rsp <= rsp - 16'd1;
                    S_INC: rsp <= rsp + 16'd1;
                    default: ;
                endcase
                case (s_act)
                    X_EADIR:   eah <= 8'h00;
                    X_EAIDXNC: ;                                              // offset already latched
                    X_EAIDX:   {eah, eal} <= rx + {8'h00, off};
                    X_EAIDXD:  {eah, eal} <= rx + {8'h00, din};                  // 6801: X + offset, with carry
                    X_VECSEL: begin                                               // 6801 cycle 10 / WAI exit
                        // priority encoder (RM 5.3.1): NMI f/f, IRQ1 f/f, ICF.EICI, OCF.EOCI, TOF.ETOI, else SCI
                        // 6301: TRAP first (Table 2-7-1), IRQ1 = the pin level
                        vec <= (I63 && trap_pend) ? 16'hFFEE : (nmi_pend || (nmi_q && !nmi_n)) ? 16'hFFFC :
                               (I63 ? ~irq_n : (irq1_ff || !irq1_s)) ? 16'hFFF8 : irq2_vec;
                        if (!(I63 && trap_pend)) nmi_pend <= 1'b0;
                        trap_pend <= 1'b0;
                        ccr[4] <= 1'b1; irq1_ff <= 1'b0; irq2_ff <= 1'b0;
                    end
                    X_BRANCH:  tgt <= pc + 16'd1 + {{8{din[7]}}, din};
                    X_SETI:    ccr[4] <= 1'b1;
                    X_EXEC16: begin
                        if (I01) begin
                            if (ir[3:0] == 4'h3) begin                        // SUBD / ADDD
                                {ra, rb} <= ir[6] ? add_d[15:0] : sub_d[15:0];
                                ccr[3] <= ir[6] ? add_d[15] : sub_d[15];
                                ccr[2] <= (ir[6] ? add_d[15:0] : sub_d[15:0]) == 16'h0000;
                                ccr[1] <= ir[6] ? (~(ra[7] ^ op16[15]) & (ra[7] ^ add_d[15]))
                                                : ((ra[7] ^ op16[15]) & (ra[7] ^ sub_d[15]));
                                ccr[0] <= ir[6] ? add_d[16] : sub_d[16];
                            end else if (ir[3:0] == 4'hC && !ir[6]) begin     // CPX (6801: all four flags)
                                ccr[3] <= cpx_x[15]; ccr[2] <= (cpx_x[15:0] == 16'h0000);
                                ccr[1] <= (rx[15] ^ op16[15]) & (rx[15] ^ cpx_x[15]); ccr[0] <= cpx_x[16];
                            end else begin                                    // LDD / LDS / LDX
                                if (ir[3:0] == 4'hC) {ra, rb} <= op16; else if (ir[6]) rx <= op16; else rsp <= op16;
                                ccr[3] <= op16[15]; ccr[2] <= (op16 == 16'h0000); ccr[1] <= 1'b0;
                            end
                        end else if (ir[3:0] == 4'hC) begin                   // CPX
                            ccr[3] <= cph[7]; ccr[2] <= (op16 == rx);
                            ccr[1] <= (rx[15] ^ op16[15]) & (rx[15] ^ cph[7]);
                        end else begin                                        // LDS / LDX
                            if (ir[6]) rx <= op16; else rsp <= op16;
                            ccr[3] <= op16[15]; ccr[2] <= (op16 == 16'h0000); ccr[1] <= 1'b0;
                        end
                    end
                    X_EXEC: begin
                        if (cls == C_ABX) rx <= rx + {8'h00, rb};
                        else if (cls == C_ASLD) begin                                    // ASLD (05) / LSRD (04)
                            {ra, rb} <= ir[0] ? asld_r : lsrd_r;
                            ccr[3] <= ir[0] ? asld_r[15] : 1'b0;
                            ccr[2] <= (ir[0] ? asld_r : lsrd_r) == 16'h0000;
                            ccr[0] <= ir[0] ? ra[7] : rb[0];
                            ccr[1] <= ir[0] ? (asld_r[15] ^ ra[7]) : rb[0];              // V = N xor C
                        end else if (cls == C_MUL) begin                                 // MUL: D = A * B, C = bit 7
                            {ra, rb} <= mul_r; ccr[0] <= mul_r[7];
                        end else if (cls == C_INHDES || cls == C_INX || cls == C_TSX || cls == C_TXS) begin
                            case (ir)
                                8'h08: begin rx <= rx + 16'd1; ccr[2] <= (rx == 16'hFFFF); end   // INX
                                8'h09: begin rx <= rx - 16'd1; ccr[2] <= (rx == 16'h0001); end   // DEX
                                8'h31: rsp <= rsp + 16'd1;                                       // INS
                                8'h34: rsp <= rsp - 16'd1;                                       // DES
                                8'h30: rx  <= rsp + 16'd1;                                       // TSX
                                8'h35: rsp <= rx - 16'd1;                                        // TXS
                                default: ;
                            endcase
                        end else if (cls == C_PUL) begin
                            if (is_b) rb <= opv; else ra <= opv;
                        end else if (I63 && cls == C_UND) begin                          // MAME $12 / $13 #unverified
                            rx <= rx + {8'h00, opv};
                        end else if (I63 && cls == C_DAAX && ir == 8'h18) begin          // XGDX
                            {ra, rb} <= rx; rx <= {ra, rb};
                        end else if ((cls == C_INH2 || (I63 && cls == C_DAAX)) && ir[7:6] == 2'b00) begin
                            case (ir)
                                8'h06: ccr <= ra[5:0];                                        // TAP
                                8'h07: ra <= {2'b11, ccr};                                    // TPA
                                8'h0A: ccr[1] <= 1'b0;  8'h0B: ccr[1] <= 1'b1;                // CLV SEV
                                8'h0C: ccr[0] <= 1'b0;  8'h0D: ccr[0] <= 1'b1;                // CLC SEC
                                8'h0E: ccr[4] <= 1'b0;                                        // CLI
                                8'h0F: ccr[4] <= 1'b1;                                        // SEI
                                8'h10, 8'h11: begin                                           // SBA CBA
                                    if (ir == 8'h10) ra <= sb9[7:0];
                                    ccr[3] <= sb9[7]; ccr[2] <= (sb9[7:0] == 8'h00);
                                    ccr[1] <= (ra[7] ^ rb[7]) & (ra[7] ^ sb9[7]);
                                    ccr[0] <= sb9[8]; end
                                8'h16: begin rb <= ra; ccr[3] <= ra[7]; ccr[2] <= (ra == 8'h00); ccr[1] <= 1'b0; end // TAB
                                8'h17: begin ra <= rb; ccr[3] <= rb[7]; ccr[2] <= (rb == 8'h00); ccr[1] <= 1'b0; end // TBA
                                8'h19: begin ra <= daa_r; ccr[3] <= daa_r[7]; ccr[2] <= (daa_r == 8'h00);       // DAA
                                             ccr[0] <= daa_c;
                                             ccr[1] <= 1'b0; end  // V: M68PRM "not defined"; MAME clears it #unverified
                                8'h1B: begin                                                  // ABA
                                    ra <= ab9[7:0];
                                    ccr[5] <= abh[4];
                                    ccr[3] <= ab9[7]; ccr[2] <= (ab9[7:0] == 8'h00);
                                    ccr[1] <= ~(ra[7] ^ rb[7]) & (ra[7] ^ ab9[7]);
                                    ccr[0] <= ab9[8]; end
                                default: ;
                            endcase
                        end else begin
                            // ALU group: accumulator / memory result
                            ccr <= alu_cc;
                            res8 <= alu_r;
                            if (alu_wr && (ir[7] || ir[7:4] == 4'h4 || ir[7:4] == 4'h5)) begin
                                if (is_b) rb <= alu_r; else ra <= alu_r;
                            end
                        end
                    end
                    default: ;
                endcase
                // flags set by stores (STA / STS / STX): N, Z from the stored value, V = 0
                if (s_wsrc == W_ACC && cls != C_PSH) begin
                    ccr[3] <= acc[7]; ccr[2] <= (acc == 8'h00); ccr[1] <= 1'b0;
                end
                if (s_wsrc == W_RGH) begin
                    ccr[3] <= r16[15]; ccr[2] <= (r16 == 16'h0000); ccr[1] <= 1'b0;
                end

                // ---- next step / next instruction
                if (I63 && cls == C_SLP && step == 4'd3) begin
                    step <= 4'd4; sleeping <= ~wake63;                           // sleep between cycles 3 and 4
                end else if (I63 && s_last) begin
                    // 6301 instruction boundary: start the prefetched op code, unless TRAP / NMI / IRQ (Table 2-7-1)
                    step <= 4'd1;
                    if (cls == C_WAI) begin waiting <= 1'b1; cls <= C_INH2; end
                    else if (nx_err || dtrap) begin
                        cls <= C_IRQ; trap_pend <= 1'b1; vec <= 16'hFFEE; dbg_int <= 1'b1;
                    end else if (nmi_now) begin
                        cls <= C_IRQ; vec <= 16'hFFFC; dbg_int <= 1'b1;
                    end else if (irq_take) begin
                        cls <= C_IRQ; vec <= 16'hFFF8; dbg_int <= 1'b1;
                    end else begin
                        cls <= dcls; ir <= nxop; dbg_ifetch <= 1'b1;
                        if (nxop == 8'h3F) vec <= 16'hFFFA;
                    end
                end else if (step == 4'd1 && s_din == D_OPC) begin
                    cls  <= dcls;
                    step <= 4'd2;
                    if (din == 8'h3F) vec <= 16'hFFFA;
                end else if (!s_last) begin
                    step <= step + 4'd1;
                end else begin
                    // instruction boundary
                    step <= 4'd1;
                    cls  <= C_INH2;                                              // step 1 of any class = op fetch
                    if (cls == C_WAI) waiting <= 1'b1;
                    else if (!halt_n) halted <= 1'b1;
                    else if (nmi_pend || (nmi_q && !nmi_n)) begin
                        cls <= C_IRQ; vec <= 16'hFFFC; if (!I01) nmi_pend <= 1'b0; dbg_int <= 1'b1;
                    end else if (irq_take) begin
                        cls <= C_IRQ; vec <= 16'hFFF8; dbg_int <= 1'b1;
                    end
                end
            end
        end

        // ---- pins for the step that starts now (registered at the bus-cycle boundary)
        if (reset_n && cyc_end) begin
            // evaluated next clk via the "pins" block below
        end
    end

    // pins: registered one clk after cyc_end, i.e. during ph0 of the new cycle, from the now-current (cls, step)
    logic pins_due;
    always_ff @(posedge clk) begin
        pins_due <= reset_n & cyc_end;
        if (!reset_n) begin
            a <= 16'hFFFE; rw <= 1'b1; vma <= 1'b0; ba <= 1'b0; dout <= 8'hFF; dbg_fetchcyc <= 1'b0;
        end else if (pins_due) begin
            dbg_fetchcyc <= I63 ? ((s_din == D_PF) && !sleeping && !waiting)
                                : (step == 4'd1) && (cls != C_IRQ) && (cls != C_RST) && (cls != C_WAIX) && !halted && !waiting;
            if (I63 && (waiting || sleeping)) begin
                // 6301 WAI wait / sleep: address FFFF, R/W high (WAI note; Fig. 2-12-1)
                ba <= 1'b0; a <= 16'hFFFF; rw <= 1'b1; vma <= 1'b1;
            end else if (waiting && I01) begin
                // 6801 WAI (RM Figure 5-15): the wait cycles read SP(n-7)
                ba <= 1'b0; a <= rsp; rw <= 1'b1; vma <= 1'b1;
            end else if (halted || waiting) begin
                ba <= 1'b1; vma <= 1'b0; rw <= 1'b1;
            end else begin
                ba  <= 1'b0;
                a   <= addr_n;
                rw  <= s_rw;
                vma <= s_vma & ~(tst_rmw & ~s_rw);
                dout <= wdat_n;
            end
        end
    end

    assign e = ph[1];
    assign q = ph[0] ^ ph[1];

    assign dbg_sleep = sleeping | waiting;
    assign dbg_pc = pc;  assign dbg_x = rx;  assign dbg_sp = rsp;
    assign dbg_a = ra;   assign dbg_b = rb;  assign dbg_cc = {2'b11, ccr};

endmodule
