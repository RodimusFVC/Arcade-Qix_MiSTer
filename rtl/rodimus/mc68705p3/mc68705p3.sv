//============================================================================
//
//  Motorola MC68705P3 / P5 microcontroller (HMOS 6805 core, 2K EPROM part)
//  Copyright (C) 2026 Rodimus
//  Based on MAME src/devices/cpu/m6805 m6805.cpp, m68705.cpp, 6805ops.hxx (Aaron Giles, Vas Crabb, BSD-3-Clause)
//
//  Clocking
//    ce_4m is the oscillator enable: one clk-wide pulse per oscillator period (any frequency).  A machine cycle is
//    four oscillator periods.  clk must give at least 3 clk per oscillator period (12 clk per machine cycle), so that
//    every instruction finishes its bus accesses inside its first machine cycle.
//
//  Timing contract (one "step" = optional interrupt entry + one instruction)
//    * An instruction takes the HMOS cycle count of its opcode; illegal opcodes are 4-cycle no-ops; an interrupt
//      entry takes 11 cycles; WAIT and STOP do not exist (illegal).
//    * All reads and writes of a step happen inside the step's first machine cycle; the instruction after an
//      interrupt entry does its accesses in the first machine cycle after the entry's 11 cycles.
//    * /IRQ, the timer request and BIL / BIH are sampled once per step, at its start.  /IRQ is edge-latched: a
//      high-to-low change sets the request even if the line goes high again before the step starts; the request is
//      cleared only when the interrupt is taken (or by reset).  The timer request follows TCR7 & ~TCR6 and is never
//      cleared by taking it.  /IRQ has priority over the timer.  irq_n must be synchronous to clk.
//    * The timer is updated at the end of each instruction and of each interrupt entry by that part's cycle count.
//    * Port inputs are sampled when the instruction reads them.
//
//  Memory map (11-bit address)
//    $000-$002 port A / B / C data, $004-$006 DDR A / B / C (write only, read $FF), $008 TDR, $009 TCR, $00B PCR,
//    other $00x read $FF, $010-$07F RAM (112 bytes), $080-$7FF EPROM image (loaded with rom_wr, incl. MOR at $784,
//    the bootstrap area $785-$7F7 and the vectors: timer $7F8, /IRQ $7FA, SWI $7FC, reset $7FE).  The CPU can not
//    write the EPROM (no programming voltage).  PC is 16 bits wide; the address bus uses its low 11 bits.
//
//  Ports
//    PA open drain: pa_out = latch | ~DDR.  PB / PC: the latch and DDR are output.  PC is 4 bits (reads $Fx).
//    Latches power up as $FF (PB: PB_LATCH_INIT) and keep their value through reset; reset clears the DDRs.
//    pa_wr_stb is high for one clk, together with the new pa_latch_out value, after each write to $000.
//
//  Timer
//    TDR, TCR and the 7-bit prescaler.  With MOR bit 6 clear the TCR selects the prescaler (TCR2-0) and the source
//    (TCR5-4); with MOR bit 6 set they come from MOR and TCR3 reads 1.  The external TIMER pin is held high.
//
//============================================================================

module mc68705p3 #(
    parameter [7:0] PB_LATCH_INIT = 8'hFF
) (
    input  wire        clk,
    input  wire        ce_4m,          // oscillator enable, one pulse per oscillator period
    input  wire        reset,

    input  wire        irq_n,

    // Port A (open-drain, 8-bit)
    input  wire [7:0]  pa_in,
    output wire [7:0]  pa_out,
    output wire [7:0]  pa_latch_out,   // raw PA latch value
    output wire        pa_wr_stb,      // one clk with the new latch value after a write to PA

    // Port B (8-bit)
    input  wire [7:0]  pb_in,
    output wire [7:0]  pb_out,
    output wire [7:0]  pb_ddr,

    // Port C (4-bit)
    input  wire [3:0]  pc_in,
    output wire [3:0]  pc_out,
    output wire [3:0]  pc_ddr,

    // EPROM loading
    input  wire        rom_wr,
    input  wire [10:0] rom_addr,
    input  wire [7:0]  rom_data
);

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------
localparam [3:0] ST_RST   = 4'd0,   // in reset / waiting for the first machine cycle
                 ST_WAIT  = 4'd1,   // accesses done, waiting for the end of the part
                 ST_DEC   = 4'd2,   // step start: sample requests, take an interrupt or fetch
                 ST_FETCH = 4'd3,   // fetch after an interrupt entry
                 ST_OP    = 4'd4,   // opcode on md
                 ST_B1    = 4'd5,   // first operand byte on md
                 ST_B2    = 4'd6,   // second operand byte on md
                 ST_MEM   = 4'd7,   // memory operand on md
                 ST_PUSH  = 4'd8,   // stack writes
                 ST_VEC   = 4'd9,   // vector high byte on md
                 ST_VEC2  = 4'd10,  // vector low byte on md
                 ST_PULL  = 4'd11;  // stack reads

localparam [1:0] VK_TIMER = 2'd0, VK_IRQ = 2'd1, VK_SWI = 2'd2, VK_RESET = 2'd3;   // vector = $7F8 + 2 * vk

localparam [1:0] RS_IO = 2'd0, RS_RAM = 2'd1, RS_ROM = 2'd2;

// ---------------------------------------------------------------------------
// Declarations
// ---------------------------------------------------------------------------
// oscillator / machine cycle
reg  [1:0]  osc_ph;
wire        mc_tick;

// CPU registers
reg  [7:0]  A;
reg  [7:0]  X;
reg  [7:0]  CC;          // 7-5 kept as loaded by RTI, 4 H, 3 I, 2 N, 1 Z, 0 C
reg  [15:0] PC;
reg  [4:0]  SP;          // stack pointer = $060 + SP

// sequencer
reg  [3:0]  state;
reg  [7:0]  op;
reg  [7:0]  hib;         // EXT / IX2 high byte, vector high byte
reg  [15:0] ea;          // JSR / BSR target, memory operand address
reg  [2:0]  idx;         // push / pull index
reg  [1:0]  vk;
reg         pf;          // push frame: 1 = PC, X, A, CC; 0 = PC only
reg         ent;         // the running part is an interrupt entry
reg         need_vec;    // reset vector not loaded yet
reg         brt;         // BRSET / BRCLR branch taken
reg  [3:0]  cyc;         // cycles of the running part
reg  [3:0]  mc_cnt;      // machine cycles since the part started

// interrupt requests
reg         irq_s;       // /IRQ asserted, registered
reg         irq_s_d;
reg         irq_pend;    // edge latch
reg         il_state;    // /IRQ level seen by BIL / BIH
reg         tim_line;    // timer request line (TCR7 & ~TCR6 as last signalled)
reg         tim_pend;
wire        irq_edge;
wire        irq_eff;
wire        req_any;

// ports and peripherals
reg  [7:0]  pa_latch;
reg  [7:0]  pa_ddr_r;
reg  [7:0]  pb_latch;
reg  [7:0]  pb_ddr_r;
reg  [3:0]  pc_latch;
reg  [3:0]  pc_ddr_r;
reg  [7:0]  tdr;
reg  [7:0]  tcr;
reg  [6:0]  prescale;
reg  [2:0]  tdiv_r;      // programmed prescaler (MOR bit 6 clear)
reg  [1:0]  tsrc_r;      // programmed source: 0 clock, 1 clock & pin, 2 off, 3 pin
reg  [1:0]  pcr_r;
reg  [5:0]  mor;         // mask options used: {MOR6 timer option, MOR5-4 source, MOR2-0 prescaler}
reg         pa_wr_stb_r;
wire        mor_mode;
wire [2:0]  tdiv;
wire [1:0]  tsrc;

// memories
(* ramstyle = "M10K" *) reg [7:0] eprom [0:2047];
reg  [7:0]  iram  [0:127];
reg  [7:0]  rom_q;
reg  [7:0]  ram_q;
reg  [7:0]  io_q;
reg  [1:0]  rsel;
wire [7:0]  md;

// combinational sequencer outputs
reg  [10:0] ra;          // read address presented this clk, data on md next clk
reg         we;
reg  [10:0] wa;
reg  [7:0]  wd;
reg         bnd;         // part boundary this clk
reg         tupd;        // timer update this clk (end of a part)
reg         take;        // interrupt taken this clk
reg         take_irq;    // ... and it is /IRQ
reg  [3:0]  n_state;
reg  [7:0]  n_A;
reg  [7:0]  n_X;
reg  [7:0]  n_CC;
reg  [15:0] n_PC;
reg  [4:0]  n_SP;
reg  [7:0]  n_op;
reg  [7:0]  n_hib;
reg  [15:0] n_ea;
reg  [2:0]  n_idx;
reg  [1:0]  n_vk;
reg         n_pf;
reg         n_ent;
reg         n_need_vec;
reg         n_brt;
reg  [3:0]  n_cyc;

// decode helpers
wire [7:0]  opx;         // opcode being decoded (md in ST_OP, op later)
wire        o_ill;
wire [3:0]  o_cyc;
reg  [7:0]  u_r;         // unary ALU
reg  [7:0]  u_cc;
reg  [7:0]  u_in;
reg  [7:0]  b_a;         // binary ALU
reg  [7:0]  b_x;
reg  [7:0]  b_cc;
reg  [7:0]  b_t;
reg  [8:0]  b_r9;
reg         bc;          // branch condition
reg  [15:0] ea_c;        // address formed this clk
reg  [7:0]  bmask;
wire [15:0] rel_md;      // sign-extended md
wire [10:0] sp_wa;       // stack write address
wire [10:0] sp_ra;       // stack read address (pre-increment)

// timer update
wire [6:0]  ps_mask;
wire [3:0]  t_cnt;
wire [7:0]  ps_sum;
wire [7:0]  ps_dec;
wire        t_hit;

// TCR write
wire [7:0]  tcr_d;
wire [7:0]  tcr_new;
wire        tcr_line;

// I/O read
reg  [7:0]  io_rd;

integer     i;

// ---------------------------------------------------------------------------
// Machine cycle
// ---------------------------------------------------------------------------
assign mc_tick = ce_4m & (osc_ph == 2'd3);

always @(posedge clk) begin
    if (reset)      osc_ph <= 2'd0;
    else if (ce_4m) osc_ph <= osc_ph + 2'd1;
end

// ---------------------------------------------------------------------------
// Memories (synchronous read: address on ra, data on md one clk later)
// ---------------------------------------------------------------------------
initial begin
    for (i = 0; i < 128; i = i + 1) iram[i] = 8'h00;
end

always @(posedge clk) begin
    if (rom_wr) eprom[rom_addr] <= rom_data;
    rom_q <= eprom[ra];
end

always @(posedge clk) begin
    if (we && wa[10:7] == 4'd0 && wa[6:4] != 3'd0) iram[wa[6:0]] <= wd;
    ram_q <= iram[ra[6:0]];
end

always @(*) begin
    case (ra[3:0])
        4'h0: io_rd = (pa_latch & pa_ddr_r) | (pa_in & ~pa_ddr_r);
        4'h1: io_rd = (pb_latch & pb_ddr_r) | (pb_in & ~pb_ddr_r);
        4'h2: io_rd = {4'hF, (pc_latch & pc_ddr_r) | (pc_in & ~pc_ddr_r)};
        4'h8: io_rd = tdr;
        4'h9: io_rd = mor_mode ? (tcr | 8'h08) : (tcr & 8'hF7);
        4'hB: io_rd = {6'h3F, pcr_r};
        default: io_rd = 8'hFF;
    endcase
end

always @(posedge clk) begin
    io_q <= io_rd;
    rsel <= (ra[10:4] == 7'd0) ? RS_IO : (ra[10:7] == 4'd0) ? RS_RAM : RS_ROM;
end

assign md = (rsel == RS_IO) ? io_q : (rsel == RS_RAM) ? ram_q : rom_q;

// ---------------------------------------------------------------------------
// Ports
// ---------------------------------------------------------------------------
assign pa_out       = pa_latch | ~pa_ddr_r;
assign pa_latch_out = pa_latch;
assign pa_wr_stb    = pa_wr_stb_r;
assign pb_out       = pb_latch;
assign pb_ddr       = pb_ddr_r;
assign pc_out       = pc_latch;
assign pc_ddr       = pc_ddr_r;

// ---------------------------------------------------------------------------
// Timer helpers
// ---------------------------------------------------------------------------
assign mor_mode = mor[5];
assign tdiv     = mor_mode ? mor[2:0] : tdiv_r;
assign tsrc     = mor_mode ? mor[4:3] : tsrc_r;

assign ps_mask  = ~(7'h7F << tdiv);
assign t_cnt    = (tsrc == 2'd3) ? 4'd0 : cyc;
assign ps_sum   = {1'b0, prescale & ps_mask} + {4'd0, t_cnt};
assign ps_dec   = ps_sum >> tdiv;
assign t_hit    = (tdr != 8'd0) && (tdr <= ps_dec);

assign tcr_d    = wd | (mor_mode ? 8'h10 : 8'h00);
assign tcr_new  = (tcr & (tcr_d & 8'h80)) | (tcr_d & 8'h77);
assign tcr_line = tcr_new[7] & ~tcr_new[6];

// ---------------------------------------------------------------------------
// Interrupt request inputs
// ---------------------------------------------------------------------------
assign irq_edge = irq_s & ~irq_s_d;
assign irq_eff  = irq_pend | irq_edge;
assign req_any  = irq_eff | tim_pend;

// ---------------------------------------------------------------------------
// Decode
// ---------------------------------------------------------------------------
assign opx    = (state == ST_OP) ? md : op;
assign rel_md = {{8{md[7]}}, md};
assign sp_wa  = {4'b0000, 2'b11, SP};
assign sp_ra  = {4'b0000, 2'b11, SP + 5'd1};

function automatic f_ill(input [7:0] o);
    begin
        case (o[7:4])
            4'h3, 4'h4, 4'h5, 4'h6, 4'h7:
                f_ill = (o[3:0] == 4'h1) || (o[3:0] == 4'h2) || (o[3:0] == 4'h5) || (o[3:0] == 4'hB) || (o[3:0] == 4'hE);
            4'h8:    f_ill = !((o[3:0] == 4'h0) || (o[3:0] == 4'h1) || (o[3:0] == 4'h3));
            4'h9:    f_ill = (o[3:0] <= 4'h6) || (o[3:0] == 4'hE);
            4'hA:    f_ill = (o[3:0] == 4'h7) || (o[3:0] == 4'hC) || (o[3:0] == 4'hF);
            default: f_ill = 1'b0;
        endcase
    end
endfunction

function automatic [3:0] f_cyc(input [7:0] o);
    reg [3:0] b;
    begin
        case (o[7:4])
            4'hB, 4'hF: b = 4'd4;
            4'hC, 4'hE: b = 4'd5;
            default:    b = 4'd6;
        endcase
        case (o[7:4])
            4'h0:    f_cyc = 4'd10;
            4'h1:    f_cyc = 4'd7;
            4'h2:    f_cyc = 4'd4;
            4'h3:    f_cyc = 4'd6;
            4'h4:    f_cyc = 4'd4;
            4'h5:    f_cyc = 4'd4;
            4'h6:    f_cyc = 4'd7;
            4'h7:    f_cyc = 4'd6;
            4'h8:    f_cyc = (o[3:0] == 4'h0) ? 4'd9 : (o[3:0] == 4'h1) ? 4'd6 : 4'd11;
            4'h9:    f_cyc = 4'd2;
            4'hA:    f_cyc = (o[3:0] == 4'hD) ? 4'd8 : 4'd2;
            default: f_cyc = (o[3:0] == 4'h7 || o[3:0] == 4'hF) ? b + 4'd1 :
                             (o[3:0] == 4'hC) ? b - 4'd1 :
                             (o[3:0] == 4'hD) ? b + 4'd3 : b;
        endcase
    end
endfunction

assign o_ill = f_ill(opx);
assign o_cyc = o_ill ? 4'd4 : f_cyc(opx);

// unary ALU: NEG COM LSR ROR ASR LSL ROL DEC INC TST CLR on u_in
always @(*) begin
    u_in = (opx[7:4] == 4'h4) ? A : (opx[7:4] == 4'h5) ? X : md;
    u_r  = u_in;
    u_cc = CC;
    case (opx[3:0])
        4'h0: begin u_r = 8'h00 - u_in;          u_cc[0] = (u_in != 8'h00); end
        4'h3: begin u_r = ~u_in;                 u_cc[0] = 1'b1;            end
        4'h4: begin u_r = {1'b0, u_in[7:1]};     u_cc[0] = u_in[0];         end
        4'h6: begin u_r = {CC[0], u_in[7:1]};    u_cc[0] = u_in[0];         end
        4'h7: begin u_r = {u_in[7], u_in[7:1]};  u_cc[0] = u_in[0];         end
        4'h8: begin u_r = {u_in[6:0], 1'b0};     u_cc[0] = u_in[7];         end
        4'h9: begin u_r = {u_in[6:0], CC[0]};    u_cc[0] = u_in[7];         end
        4'hA: begin u_r = u_in - 8'd1;                                      end
        4'hC: begin u_r = u_in + 8'd1;                                      end
        4'hF: begin u_r = 8'h00;                                            end
        default: ;
    endcase
    u_cc[2] = u_r[7];
    u_cc[1] = (u_r == 8'h00);
end

// binary ALU: SUB CMP SBC CPX AND BIT LDA STA EOR ADC ORA ADD LDX STX with operand md
always @(*) begin
    b_t  = md;
    b_a  = A;
    b_x  = X;
    b_cc = CC;
    b_r9 = 9'd0;
    case (opx[3:0])
        4'h0: begin b_r9 = {1'b0, A} - {1'b0, b_t};                b_a = b_r9[7:0]; end
        4'h1: begin b_r9 = {1'b0, A} - {1'b0, b_t};                                 end
        4'h2: begin b_r9 = {1'b0, A} - {1'b0, b_t} - {8'd0, CC[0]}; b_a = b_r9[7:0]; end
        4'h3: begin b_r9 = {1'b0, X} - {1'b0, b_t};                                 end
        4'h4: begin b_a = A & b_t; b_r9 = {1'b0, b_a};                             end
        4'h5: begin b_r9 = {1'b0, A & b_t};                                        end
        4'h6: begin b_a = b_t;     b_r9 = {1'b0, b_t};                             end
        4'h7: begin b_r9 = {1'b0, A};                                              end
        4'h8: begin b_a = A ^ b_t; b_r9 = {1'b0, b_a};                             end
        4'h9: begin b_r9 = {1'b0, A} + {1'b0, b_t} + {8'd0, CC[0]}; b_a = b_r9[7:0]; end
        4'hA: begin b_a = A | b_t; b_r9 = {1'b0, b_a};                             end
        4'hB: begin b_r9 = {1'b0, A} + {1'b0, b_t};                b_a = b_r9[7:0]; end
        4'hE: begin b_x = b_t;     b_r9 = {1'b0, b_t};                             end
        4'hF: begin b_r9 = {1'b0, X};                                              end
        default: ;
    endcase
    b_cc[2] = b_r9[7];
    b_cc[1] = (b_r9[7:0] == 8'h00);
    if (opx[3:0] <= 4'h3 || opx[3:0] == 4'h9 || opx[3:0] == 4'hB) b_cc[0] = b_r9[8];
    if (opx[3:0] == 4'h9 || opx[3:0] == 4'hB) b_cc[4] = A[4] ^ b_t[4] ^ b_r9[4];
end

// branch condition ($2x)
always @(*) begin
    case (op[3:1])
        3'd0: bc = 1'b1;
        3'd1: bc = ~(CC[0] | CC[1]);
        3'd2: bc = ~CC[0];
        3'd3: bc = ~CC[1];
        3'd4: bc = ~CC[4];
        3'd5: bc = ~CC[2];
        3'd6: bc = ~CC[3];
        default: bc = il_state;
    endcase
    bc = bc ^ op[0];
end

// ---------------------------------------------------------------------------
// Sequencer (next state, bus requests)
// ---------------------------------------------------------------------------
always @(*) begin
    n_state = state;  n_A = A;    n_X = X;      n_CC = CC;   n_PC = PC;   n_SP = SP;
    n_op = op;        n_hib = hib; n_ea = ea;   n_idx = idx; n_vk = vk;   n_pf = pf;
    n_ent = ent;      n_need_vec = need_vec;    n_brt = brt; n_cyc = cyc;
    ra = PC[10:0];  we = 1'b0;  wa = ea[10:0];  wd = 8'h00;
    bnd = 1'b0;  tupd = 1'b0;  take = 1'b0;  take_irq = 1'b0;
    ea_c  = 16'h0000;
    bmask = 8'h01 << op[3:1];

    case (state)
        ST_RST: begin
            if (mc_tick) begin bnd = 1'b1; n_state = ST_DEC; end
        end

        ST_WAIT: begin
            if (mc_tick && ({1'b0, mc_cnt} + 5'd1 >= {1'b0, cyc})) begin
                bnd = 1'b1;  tupd = 1'b1;
                n_state = ent ? ST_FETCH : ST_DEC;
                n_ent = 1'b0;
            end
        end

        ST_DEC: begin
            if (need_vec) begin
                ra = {8'hFF, VK_RESET, 1'b0};  n_vk = VK_RESET;  n_need_vec = 1'b0;  n_state = ST_VEC;
            end else if (req_any && !CC[3]) begin
                take = 1'b1;  take_irq = irq_eff;
                n_vk = irq_eff ? VK_IRQ : VK_TIMER;
                n_pf = 1'b1;  n_idx = 3'd0;  n_ent = 1'b1;  n_cyc = 4'd11;  n_state = ST_PUSH;
            end else begin
                ra = PC[10:0];  n_PC = PC + 16'd1;  n_state = ST_OP;
            end
        end

        ST_FETCH: begin
            ra = PC[10:0];  n_PC = PC + 16'd1;  n_state = ST_OP;
        end

        ST_OP: begin
            n_op = md;  n_cyc = o_cyc;  n_state = ST_WAIT;
            if (!o_ill) begin
                case (md[7:4])
                    4'h4: begin n_A = u_r; n_CC = u_cc; end
                    4'h5: begin n_X = u_r; n_CC = u_cc; end
                    4'h7: begin
                        n_ea = {8'h00, X};
                        if (md[3:0] == 4'hF) begin
                            we = 1'b1;  wa = {3'b000, X};  wd = 8'h00;  n_CC = u_cc;
                        end else begin
                            ra = {3'b000, X};  n_state = ST_MEM;
                        end
                    end
                    4'h8: begin
                        if (md[3:0] == 4'h3) begin                        // SWI
                            n_vk = VK_SWI;  n_pf = 1'b1;  n_idx = 3'd0;  n_state = ST_PUSH;
                        end else begin                                     // RTI / RTS
                            ra = sp_ra;  n_SP = SP + 5'd1;  n_state = ST_PULL;
                            n_idx = (md[3:0] == 4'h0) ? 3'd0 : 3'd3;
                        end
                    end
                    4'h9: begin
                        case (md[3:0])
                            4'h7: n_X = A;
                            4'h8: n_CC[0] = 1'b0;
                            4'h9: n_CC[0] = 1'b1;
                            4'hA: n_CC[3] = 1'b0;
                            4'hB: n_CC[3] = 1'b1;
                            4'hC: n_SP = 5'h1F;
                            4'hF: n_A = X;
                            default: ;
                        endcase
                    end
                    4'hF: begin
                        n_ea = {8'h00, X};
                        case (md[3:0])
                            4'h7: begin we = 1'b1; wa = {3'b000, X}; wd = A; n_CC = b_cc; end
                            4'hF: begin we = 1'b1; wa = {3'b000, X}; wd = X; n_CC = b_cc; end
                            4'hC: n_PC = {8'h00, X};
                            4'hD: begin n_pf = 1'b0; n_idx = 3'd0; n_state = ST_PUSH; end
                            default: begin ra = {3'b000, X}; n_state = ST_MEM; end
                        endcase
                    end
                    default: begin                                        // operand byte follows
                        ra = PC[10:0];  n_PC = PC + 16'd1;  n_state = ST_B1;
                    end
                endcase
            end
        end

        ST_B1: begin
            n_state = ST_WAIT;
            case (op[7:4])
                4'h0, 4'h1: begin n_ea = {8'h00, md}; ra = {3'b000, md}; n_state = ST_MEM; end
                4'h2: if (bc) n_PC = PC + rel_md;
                4'h3, 4'h6: begin
                    ea_c = {8'h00, md} + ((op[7:4] == 4'h6) ? {8'h00, X} : 16'h0000);
                    n_ea = ea_c;
                    if (op[3:0] == 4'hF) begin
                        we = 1'b1;  wa = ea_c[10:0];  wd = 8'h00;  n_CC = u_cc;
                    end else begin
                        ra = ea_c[10:0];  n_state = ST_MEM;
                    end
                end
                4'hA: begin
                    if (op[3:0] == 4'hD) begin                             // BSR
                        n_ea = PC + rel_md;  n_pf = 1'b0;  n_idx = 3'd0;  n_state = ST_PUSH;
                    end else begin
                        n_A = b_a;  n_X = b_x;  n_CC = b_cc;
                    end
                end
                4'hC, 4'hD: begin n_hib = md; ra = PC[10:0]; n_PC = PC + 16'd1; n_state = ST_B2; end
                default: begin                                            // $Bx direct, $Ex IX1
                    ea_c = {8'h00, md} + ((op[7:4] == 4'hE) ? {8'h00, X} : 16'h0000);
                    n_ea = ea_c;
                    case (op[3:0])
                        4'h7: begin we = 1'b1; wa = ea_c[10:0]; wd = A; n_CC = b_cc; end
                        4'hF: begin we = 1'b1; wa = ea_c[10:0]; wd = X; n_CC = b_cc; end
                        4'hC: n_PC = ea_c;
                        4'hD: begin n_pf = 1'b0; n_idx = 3'd0; n_state = ST_PUSH; end
                        default: begin ra = ea_c[10:0]; n_state = ST_MEM; end
                    endcase
                end
            endcase
        end

        ST_B2: begin
            n_state = ST_WAIT;
            if (op[7:4] == 4'h0) begin                                    // BRSET / BRCLR offset
                if (brt) n_PC = PC + rel_md;
            end else begin                                                // $Cx extended, $Dx IX2
                ea_c = {hib, md} + ((op[7:4] == 4'hD) ? {8'h00, X} : 16'h0000);
                n_ea = ea_c;
                case (op[3:0])
                    4'h7: begin we = 1'b1; wa = ea_c[10:0]; wd = A; n_CC = b_cc; end
                    4'hF: begin we = 1'b1; wa = ea_c[10:0]; wd = X; n_CC = b_cc; end
                    4'hC: n_PC = ea_c;
                    4'hD: begin n_pf = 1'b0; n_idx = 3'd0; n_state = ST_PUSH; end
                    default: begin ra = ea_c[10:0]; n_state = ST_MEM; end
                endcase
            end
        end

        ST_MEM: begin
            n_state = ST_WAIT;
            case (op[7:4])
                4'h0: begin                                               // BRSET / BRCLR: bit, then the offset
                    n_CC[0] = md[op[3:1]];
                    n_brt   = md[op[3:1]] ^ op[0];
                    ra = PC[10:0];  n_PC = PC + 16'd1;  n_state = ST_B2;
                end
                4'h1: begin
                    we = 1'b1;  wa = ea[10:0];
                    wd = op[0] ? (md & ~bmask) : (md | bmask);
                end
                4'h3, 4'h6, 4'h7: begin
                    n_CC = u_cc;
                    if (op[3:0] != 4'hD) begin we = 1'b1; wa = ea[10:0]; wd = u_r; end
                end
                default: begin n_A = b_a; n_X = b_x; n_CC = b_cc; end
            endcase
        end

        ST_PUSH: begin
            we = 1'b1;  wa = sp_wa;  n_SP = SP - 5'd1;
            case (idx)
                3'd0:    wd = PC[7:0];
                3'd1:    wd = PC[15:8];
                3'd2:    wd = X;
                3'd3:    wd = A;
                default: wd = CC;
            endcase
            if (!pf && idx == 3'd1) begin
                n_PC = ea;  n_state = ST_WAIT;
            end else if (idx == 3'd4) begin
                n_CC[3] = 1'b1;  ra = {8'hFF, vk, 1'b0};  n_state = ST_VEC;
            end else begin
                n_idx = idx + 3'd1;
            end
        end

        ST_VEC: begin
            n_hib = md;  ra = {8'hFF, vk, 1'b1};  n_state = ST_VEC2;
        end

        ST_VEC2: begin
            n_PC = {hib, md};  n_state = ST_WAIT;
            if (vk == VK_RESET) begin
                ra = {hib[2:0], md};  n_PC = {hib, md} + 16'd1;  n_state = ST_OP;
            end
        end

        ST_PULL: begin
            case (idx)
                3'd0:    n_CC = md;
                3'd1:    n_A = md;
                3'd2:    n_X = md;
                3'd3:    n_PC[15:8] = md;
                default: n_PC[7:0] = md;
            endcase
            if (idx == 3'd4) begin
                n_state = ST_WAIT;
            end else begin
                ra = sp_ra;  n_SP = SP + 5'd1;  n_idx = idx + 3'd1;
            end
        end

        default: n_state = ST_RST;
    endcase
end

// ---------------------------------------------------------------------------
// Sequencer registers
// ---------------------------------------------------------------------------
always @(posedge clk) begin
    if (reset) begin
        state    <= ST_RST;
        A        <= 8'h00;
        X        <= 8'h00;
        CC       <= 8'h08;
        PC       <= 16'h0000;
        SP       <= 5'h1F;
        op       <= 8'h00;
        hib      <= 8'h00;
        ea       <= 16'h0000;
        idx      <= 3'd0;
        vk       <= VK_RESET;
        pf       <= 1'b0;
        ent      <= 1'b0;
        need_vec <= 1'b1;
        brt      <= 1'b0;
        cyc      <= 4'd0;
        mc_cnt   <= 4'd0;
    end else begin
        state    <= n_state;
        A        <= n_A;
        X        <= n_X;
        CC       <= n_CC;
        PC       <= n_PC;
        SP       <= n_SP;
        op       <= n_op;
        hib      <= n_hib;
        ea       <= n_ea;
        idx      <= n_idx;
        vk       <= n_vk;
        pf       <= n_pf;
        ent      <= n_ent;
        need_vec <= n_need_vec;
        brt      <= n_brt;
        cyc      <= n_cyc;
        if (bnd)                         mc_cnt <= 4'd0;
        else if (mc_tick && mc_cnt != 4'hF) mc_cnt <= mc_cnt + 4'd1;
    end
end

// ---------------------------------------------------------------------------
// /IRQ: registered level, edge latch, level for BIL / BIH
// ---------------------------------------------------------------------------
initial begin
    irq_s   = 1'b0;
    irq_s_d = 1'b0;
end

always @(posedge clk) begin
    irq_s   <= ~irq_n;
    irq_s_d <= irq_s;
    if (reset) begin
        irq_pend <= 1'b0;
        il_state <= 1'b0;
    end else begin
        if (take && take_irq) irq_pend <= 1'b0;
        else                  irq_pend <= irq_pend | irq_edge;
        if (state == ST_DEC)  il_state <= irq_s;
    end
end

// ---------------------------------------------------------------------------
// Ports, timer, PCR, MOR
// ---------------------------------------------------------------------------
initial begin
    pa_latch = 8'hFF;
    pb_latch = PB_LATCH_INIT;
    pc_latch = 4'hF;
    tdiv_r   = 3'd7;
    tsrc_r   = 2'd0;
    tim_line = 1'b0;
    mor      = 6'h00;
end

always @(posedge clk) begin
    if (rom_wr && rom_addr == 11'h784) mor <= {rom_data[6:4], rom_data[2:0]};
end

always @(posedge clk) begin
    pa_wr_stb_r <= we && (wa == 11'h000);
    if (reset) begin
        pa_ddr_r <= 8'h00;
        pb_ddr_r <= 8'h00;
        pc_ddr_r <= 4'h0;
        tdr      <= 8'hFF;
        tcr      <= 8'h7F;
        prescale <= 7'h7F;
        pcr_r    <= 2'b11;
        tim_pend <= 1'b0;
    end else if (we && wa[10:4] == 7'd0) begin
        case (wa[3:0])
            4'h0: pa_latch <= wd;
            4'h1: pb_latch <= wd;
            4'h2: pc_latch <= wd[3:0];
            4'h4: pa_ddr_r <= wd;
            4'h5: pb_ddr_r <= wd;
            4'h6: pc_ddr_r <= wd[3:0];
            4'h8: tdr      <= wd;
            4'h9: begin
                if (!mor_mode) begin
                    tdiv_r <= tcr_d[2:0];
                    tsrc_r <= tcr_d[5:4];
                end
                if (tcr_d[3]) prescale <= 7'd0;
                tcr <= tcr_new;
                if (tcr_line != tim_line) begin
                    tim_line <= tcr_line;
                    tim_pend <= tcr_line;
                end
            end
            4'hB: pcr_r <= {wd[1] | wd[0], wd[0]};
            default: ;
        endcase
    end else if (tupd && tsrc != 2'd2) begin
        prescale <= ps_sum[6:0];
        tdr      <= tdr - ps_dec;
        if (t_hit) begin
            tcr[7] <= 1'b1;
            if (!tcr[6] && !tim_line) begin
                tim_line <= 1'b1;
                tim_pend <= 1'b1;
            end
        end
    end
end

endmodule
