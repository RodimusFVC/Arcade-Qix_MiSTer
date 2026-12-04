// m6800sv.sv -- m6800sv top: MODEL selection, on-chip RAM / MCU blocks, pins.  Copyright (C) 2026 Rodimus.
// Models: "MC6800", "MC6802", "MC6802NS", "MC6808" (6800 ISA), "MC6801", "MC68701", "MC6803", "MC6803NR" (6801 ISA +
// the MCU blocks of m6800sv_mcu.sv) and "HD6301V1", "HD6303R", "HD63701V0" (6301 ISA + the same blocks, Hitachi maps);
// the 6801U4 and 6301X / Y families arrive with their phases, any other MODEL fails elaboration.  Design: DESIGN.md; owner decisions: Claude/m680x_design_2026-12-02.md.
//
// cen4: four enables per E cycle (6802 / 6808 / 6801 family: the crystal rate; 6800: 4 x phi2).  Outputs are
// registered.  On-chip RAM / registers / ROM are answered inside the chip: x_cs = 0 for those cycles (address / R/W
// still show the access, as the internal bus would).  6801 family: the ROM contents live outside (pool rule):
// rom_a -> the board's ROM block -> rom_d, read in the same cycle.  The expanded-mode multiplexing of ports 3 / 4
// (AD0-7 / A8-15, AS) is not reproduced: a / dout / rw / x_cs are the bus; p3 / p4 pins are ports in modes 4 / 7.

module m6800sv #(
    parameter string MODEL    = "MC6802",
    parameter bit    EN_RAM   = 1'b1,       // OFF only: 0 removes the on-chip RAM
    parameter bit    EN_TIMER = 1'b1,       // OFF only (6801 family)
    parameter bit    EN_SCI   = 1'b1,       // OFF only (6801 family)
    parameter bit    EN_PORTS = 1'b1        // OFF only (6801 family)
) (
    input  logic        clk,
    input  logic        cen4,
    input  logic        reset_n,
    input  logic        halt_n,             // 6800 family; tie 1 otherwise
    input  logic        mr,                 // memory ready (1 = ready); tie 1 when unused
    input  logic        re,                 // RAM enable (MC6802 / 6802NS); tie 1 when unused
    input  logic        irq_n,              // IRQ / IRQ1
    input  logic        nmi_n,
    input  logic  [7:0] d,                  // external data bus in
    output logic [15:0] a,
    output logic  [7:0] dout,
    output logic        rw,
    output logic        vma,
    output logic        ba,
    output logic        e,
    output logic        q,
    output logic        x_cs,               // an external bus cycle (VMA and not an on-chip location)
    // 6801 family
    output logic [13:0] rom_a,              // on-chip ROM address (MC6801 2 K: [10:0]; HD6301V1 / 63701V0 4 K: [11:0])
    input  logic  [7:0] rom_d,
    input  logic  [7:0] p1_in,
    input  logic  [4:0] p2_in,              // P20-P22 also give the mode, latched at RESET rising
    input  logic  [7:0] p3_in,
    input  logic  [7:0] p4_in,
    input  logic        is3_n,              // SC1 (single-chip modes): Port 3 input strobe
    output logic  [7:0] p1_out, p1_ddr,
    output logic  [4:0] p2_out, p2_ddr,
    output logic  [7:0] p3_out, p3_ddr,
    output logic  [7:0] p4_out, p4_ddr,
    output logic        os3_n,              // SC2 (single-chip modes): Port 3 output strobe
    output logic  [2:0] mode                // the latched operating mode (6801 family)
);

    // ------------------------------------------------------------------ MODEL -> localparams
    localparam bit IS_6800 = (MODEL == "MC6800");
    localparam bit IS_6802 = (MODEL == "MC6802") || (MODEL == "MC6802NS");
    localparam bit IS_6808 = (MODEL == "MC6808");
    localparam bit IS_6801 = (MODEL == "MC6801") || (MODEL == "MC68701");
    localparam bit IS_6803 = (MODEL == "MC6803");
    localparam bit IS_6803NR = (MODEL == "MC6803NR");
    localparam bit IS_6301 = (MODEL == "HD6301V1");
    localparam bit IS_6303 = (MODEL == "HD6303R");
    localparam bit IS_63701 = (MODEL == "HD63701V0");
    localparam bit FAM63   = IS_6301 || IS_6303 || IS_63701;
    localparam bit FAM01   = IS_6801 || IS_6803 || IS_6803NR || FAM63;   // the on-chip block family (6801 / 6301V)
    localparam bit HAS_RAM = IS_6802 && EN_RAM;                  // 6800 family RAM (6802)
    localparam int ISA     = FAM63 ? 6301 : FAM01 ? 6801 : 6800;

    generate
        if (!(IS_6800 || IS_6802 || IS_6808 || FAM01)) begin : g_bad_model
            m6800sv_unknown_MODEL u_stop ();              // unknown MODEL: fail elaboration on purpose
        end
    endgenerate

    // ------------------------------------------------------------------ reset synchroniser, mode latch
    logic [1:0] rst_s;
    always_ff @(posedge clk) rst_s <= {rst_s[0], reset_n};
    wire rst_n_sync = rst_s[1];
    // the mode is latched from P20-P22 on the RESET rising edge (RM 3.1.9.2); MC6803 / 6803NR: the board straps 2 / 3
    always_ff @(posedge clk) if (!rst_n_sync) mode <= p2_in[2:0];

    // ------------------------------------------------------------------ core
    logic [7:0]  core_din;
    logic        cyc_end;
    logic [15:0] dbg_pc, dbg_x, dbg_sp;
    logic [7:0]  dbg_a, dbg_b, dbg_cc;
    logic        dbg_ifetch, dbg_int, dbg_fetchcyc, dbg_sleep;
    logic        m_addr_err;
    logic        m_irq2, m_is3_irq, m_int_sel, m_rom_sel;
    logic [15:0] m_irq2_vec;
    logic  [7:0] m_rd_q;

    m6800sv_core #(.ISA(ISA)) u_core (
        .clk(clk), .cen4(cen4), .reset_n(rst_n_sync), .halt_n(FAM01 ? 1'b1 : halt_n), .mr(FAM01 ? 1'b1 : mr),
        .irq_n(irq_n & ~m_is3_irq), .nmi_n(nmi_n), .irq2(m_irq2), .irq2_vec(m_irq2_vec), .din(core_din),
        .a(a), .dout(dout), .rw(rw), .vma(vma), .ba(ba), .e(e), .q(q), .cyc_end(cyc_end),
        .dbg_pc(dbg_pc), .dbg_x(dbg_x), .dbg_sp(dbg_sp), .dbg_a(dbg_a), .dbg_b(dbg_b), .dbg_cc(dbg_cc),
        .dbg_ifetch(dbg_ifetch), .dbg_int(dbg_int), .dbg_fetchcyc(dbg_fetchcyc), .addr_err(m_addr_err),
        .dbg_sleep(dbg_sleep)
    );

    // ------------------------------------------------------------------ 6801 family: MCU blocks
    generate
        if (FAM01) begin : g_mcu
            m6800sv_mcu #(.HAS_ROM(IS_6801 || IS_6301 || IS_63701), .HAS_RAM(!IS_6803NR && EN_RAM), .H6301(FAM63),
                          .RAM192(IS_63701), .EN_TIMER(EN_TIMER), .EN_SCI(EN_SCI),
                          .EN_PORTS(EN_PORTS)) u_mcu (
                .clk(clk), .reset_n(rst_n_sync), .mode(mode), .cyc_end(cyc_end), .a(a), .rw(rw), .wd(dout),
                .int_sel(m_int_sel), .rom_sel(m_rom_sel), .rd_q(m_rd_q), .irq2(m_irq2), .irq2_vec(m_irq2_vec),
                .is3_irq(m_is3_irq), .addr_err(m_addr_err), .p1_in(p1_in), .p2_in(p2_in), .p3_in(p3_in), .p4_in(p4_in), .is3_n(is3_n),
                .p1_out(p1_out), .p1_ddr(p1_ddr), .p2_out(p2_out), .p2_ddr(p2_ddr), .p3_out(p3_out),
                .p3_ddr(p3_ddr), .p4_out(p4_out), .p4_ddr(p4_ddr), .os3_n(os3_n)
            );
        end else begin : g_nomcu
            assign m_irq2 = 1'b0; assign m_irq2_vec = 16'hFFF0; assign m_is3_irq = 1'b0;
            assign m_int_sel = 1'b0; assign m_rom_sel = 1'b0; assign m_rd_q = 8'hFF; assign m_addr_err = 1'b0;
            assign p1_out = 8'h00; assign p1_ddr = 8'h00; assign p2_out = 5'h00; assign p2_ddr = 5'h00;
            assign p3_out = 8'h00; assign p3_ddr = 8'h00; assign p4_out = 8'h00; assign p4_ddr = 8'h00;
            assign os3_n = 1'b1;
        end
    endgenerate
    assign rom_a = FAM63 ? {2'b00, a[11:0]} : {3'b000, a[10:0]};

    // ------------------------------------------------------------------ on-chip RAM (6802)
    wire ram_sel = HAS_RAM & re & vma & (a[15:7] == 9'h000);
    logic [7:0] ram_q;

    generate
        if (HAS_RAM) begin : g_ram
            logic [7:0] ram [0:127];
            always_ff @(posedge clk) begin
                if (cyc_end && ram_sel && !rw) ram[a[6:0]] <= dout;
                ram_q <= ram[a[6:0]];                       // address is stable for the whole bus cycle
            end
        end else begin : g_noram
            assign ram_q = 8'hFF;
        end
    endgenerate

    // data-in selects registered (timing): the address is stable for the bus cycle, the core takes din at cyc_end
    logic sel_rom_q, sel_int_q, sel_ram_q;
    always_ff @(posedge clk) begin sel_rom_q <= m_rom_sel; sel_int_q <= m_int_sel; sel_ram_q <= ram_sel; end
    assign core_din = sel_rom_q ? rom_d : sel_int_q ? m_rd_q : sel_ram_q ? ram_q : d;
    assign x_cs     = vma & ~ram_sel & ~m_int_sel;

endmodule
