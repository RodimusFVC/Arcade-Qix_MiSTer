// m6809sv.sv -- m6809sv top: MODEL selection and pins.  Copyright (C) 2026 Rodimus.
// Models: "MC6809" (MRDY, DMA/BREQ; E / Q made here from cen4 = the crystal's enables), "MC6809E" (LIC, AVMA, BUSY,
// TSC; E and Q are INPUTS from the board, as on the real part), "KONAMI1" (a 6809E that decrypts its opcode bytes;
// EN_DECRYPT = 0 makes it a plain 6809E).  (2026-12-02: the 6809E first took cen4 too; boards own the E / Q phase --
// pause, sub-CPU resets, CPUs interleaved on shared RAM -- so the E models follow the board's E / Q edges instead.)
// "HD6309" / "HD6309E" arrive with their phase (native mode, extra instructions); any other MODEL fails elaboration.
// Design: DESIGN.md; owner decisions: Claude/m680x_design_2026-12-02.md.
//
// cen4: MC6809 only, four enables per E cycle (the crystal rate); tie 0 on the E models.
// e_in / q_in: MC6809E / KONAMI1 only, the board's E and Q levels; Q leads E by a quarter cycle (Q rise, E rise, Q fall,
// E fall); stopping them anywhere stalls the CPU; tie 0 on the MC6809.  Outputs are registered.
// drive = 0 when the CPU does not drive address / R/W / data (SYNC, HALT, DMA / BREQ, TSC on the 6809E).

module m6809sv #(
    parameter string MODEL      = "MC6809E",
    parameter bit    EN_DECRYPT = 1'b1      // KONAMI1 only, OFF only: 0 = plain MC6809E
) (
    input  logic        clk,
    input  logic        cen4,               // MC6809
    input  logic        e_in,               // MC6809E / KONAMI1
    input  logic        q_in,               // MC6809E / KONAMI1
    input  logic        reset_n,
    input  logic        halt_n,
    input  logic        nmi_n,
    input  logic        firq_n,
    input  logic        irq_n,
    input  logic        mrdy,               // MC6809: memory ready (1 = ready); tie 1 when unused / on the 6809E
    input  logic        dmabreq_n,          // MC6809: DMA / bus request; tie 1 when unused / on the 6809E
    input  logic        tsc,                // MC6809E / KONAMI1: three-state control; tie 0 when unused
    input  logic  [7:0] d,                  // data bus in
    output logic [15:0] a,
    output logic  [7:0] dout,
    output logic        rw,
    output logic        ba,
    output logic        bs,
    output logic        e,                  // MC6809: E / Q out; E models: the input levels (one clk late)
    output logic        q,
    output logic        lic,                // MC6809E / KONAMI1 (0 on the MC6809)
    output logic        avma,               // MC6809E / KONAMI1 (0 on the MC6809)
    output logic        busy,               // MC6809E / KONAMI1 (0 on the MC6809)
    output logic        drive
);

    // ------------------------------------------------------------------ MODEL -> localparams
    localparam bit IS_6809  = (MODEL == "MC6809");
    localparam bit IS_6809E = (MODEL == "MC6809E");
    localparam bit IS_KON   = (MODEL == "KONAMI1");
    localparam bit E_PINS   = IS_6809E || IS_KON;

    generate
        if (!(IS_6809 || IS_6809E || IS_KON)) begin : g_bad_model
            m6809sv_unknown_MODEL u_stop ();              // unknown / not yet built MODEL: fail elaboration on purpose
        end
    endgenerate

    // ------------------------------------------------------------------ reset synchroniser
    logic [1:0] rst_s;
    always_ff @(posedge clk) rst_s <= {rst_s[0], reset_n};
    wire rst_n_sync = rst_s[1];

    // ------------------------------------------------------------------ core
    logic        c_lic, c_avma, c_busy, c_drive, cyc_end;
    logic [15:0] dbg_pc, dbg_x, dbg_y, dbg_u, dbg_s;
    logic  [7:0] dbg_a, dbg_b, dbg_dp, dbg_cc;
    logic        dbg_ifetch, dbg_fetchcyc, dbg_int, dbg_dead, dbg_dma;

    m6809sv_core #(.HITACHI_BUS(1'b0), .KONAMI(IS_KON && EN_DECRYPT), .EXT_EQ(E_PINS)) u_core (
        .clk(clk), .cen4(E_PINS ? 1'b0 : cen4), .e_in(E_PINS ? e_in : 1'b0), .q_in(E_PINS ? q_in : 1'b0), .reset_n(rst_n_sync), .halt_n(halt_n), .nmi_n(nmi_n), .firq_n(firq_n), .irq_n(irq_n),
        .mrdy(IS_6809 ? mrdy : 1'b1), .dmabreq_n(IS_6809 ? dmabreq_n : 1'b1), .din(d),
        .a(a), .dout(dout), .rw(rw), .ba(ba), .bs(bs), .e(e), .q(q), .lic(c_lic), .avma(c_avma), .busy(c_busy),
        .drive(c_drive), .cyc_end(cyc_end),
        .dbg_pc(dbg_pc), .dbg_x(dbg_x), .dbg_y(dbg_y), .dbg_u(dbg_u), .dbg_s(dbg_s), .dbg_a(dbg_a), .dbg_b(dbg_b),
        .dbg_dp(dbg_dp), .dbg_cc(dbg_cc), .dbg_ifetch(dbg_ifetch), .dbg_fetchcyc(dbg_fetchcyc), .dbg_int(dbg_int),
        .dbg_dead(dbg_dead), .dbg_dma(dbg_dma)
    );

    assign lic   = E_PINS & c_lic;
    assign avma  = E_PINS & c_avma;
    assign busy  = E_PINS & c_busy;
    // TSC (6809E Figure 13) floats address, R/W and data; BA, BS, BUSY, AVMA, LIC keep driving
    assign drive = c_drive & ~(E_PINS & tsc);

endmodule
