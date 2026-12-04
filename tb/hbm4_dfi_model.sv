// hbm4_dfi_model — a DFI-side HBM4 model that speaks the controller's encoding.
//
// WHY THIS EXISTS AND NOT THE GENERATED ONE. hbm-phy-compiler's generated
// model has two provable address-decode defects (R[17:4] from a bus declared
// [9:0]; a column field read from bits already spent on command and bank). It
// cannot be used to qualify a controller until those are fixed against JEDEC.
// This model implements the encoding documented at the top of hbm_ctrl_rd.sv
// so both sides of the interface are explicit and testable today.
//
// Memory contents are COMPUTED, not stored: word(i) = mix(i). That matters.
// The model answers from the address it DECODED, so if the controller emits
// the wrong bank, row or column, the model cheerfully returns correct data for
// the wrong place -- which is exactly the failure a digest catches and a
// latency stub cannot.

`default_nettype none

module hbm4_dfi_model #(
    parameter int unsigned AWORD_BITS = 10,
    parameter int unsigned DWORD_BITS = 8,
    parameter int unsigned DQ_WIDTH   = 64,
    parameter int unsigned ROW_BITS   = 14,
    parameter int unsigned COL_BITS   = 5,
    parameter int unsigned BANK_BITS  = 4,
    parameter int unsigned BANKS      = 1 << BANK_BITS,
    parameter int unsigned TRCD_CK    = 14,
    parameter int unsigned TCL_CK     = 14,
    parameter int unsigned TRP_CK     = 14
)(
    input  var logic                  clk,
    input  var logic                  rst_n,
    input  var logic                  dfi_aword_valid,
    input  var logic [AWORD_BITS-1:0] dfi_aword,
    input  var logic                  dfi_dword_valid,
    input  var logic [DWORD_BITS-1:0] dfi_dword,
    output var logic [DQ_WIDTH*2-1:0] dfi_rddata,
    output var logic                  dfi_rddata_valid,
    // observability for the testbench
    output var int unsigned           n_act, n_pre, n_rd, n_viol
);
    localparam logic [1:0] A_NOP=2'b00, A_ACT=2'b01, A_PRE=2'b10;
    localparam logic [1:0] D_RD =2'b01;
    localparam int unsigned ROW_HI_BITS = AWORD_BITS - 2 - BANK_BITS;

    logic                bank_open [BANKS];
    logic [ROW_BITS-1:0] bank_row  [BANKS];
    int unsigned         bank_ready[BANKS];     // cycle when ACT completes
    int unsigned         now;

    // ACTIVATE arrives in two beats; latch the first and wait.
    logic                       act_pending;
    logic [BANK_BITS-1:0]       act_bank;
    logic [ROW_HI_BITS-1:0]     act_row_hi;
    // READ arrives in two beats likewise.
    logic                       rd_pending;
    logic [BANK_BITS-1:0]       rd_bank;

    // The read data pipeline: tCL cycles deep.
    logic [DQ_WIDTH*2-1:0] pipe_data [0:63];
    logic                  pipe_vld  [0:63];
    int unsigned           pipe_wr;

    function automatic logic [63:0] mix(input logic [63:0] i);
        logic [63:0] x;
        begin
            x = i + 64'h9E3779B97F4A7C15;
            x = (x ^ (x >> 30)) * 64'hBF58476D1CE4E5B9;
            x = (x ^ (x >> 27)) * 64'h94D049BB133111EB;
            mix = x ^ (x >> 31);
        end
    endfunction

    // One linear index per 64-bit unit, derived from the DECODED address. A
    // READ returns four units (two 128-bit DFI words), so a column spans four.
    // 4 Dec 2026: this was `* 2`, which made units 2-3 of column c the same
    // storage as units 0-1 of column c+1. sim/check_oracle.py used the same
    // formula, so the oracle agreed with the model and could not see it.
    function automatic logic [63:0] widx(input logic [BANK_BITS-1:0] b,
                                         input logic [ROW_BITS-1:0]  r,
                                         input logic [COL_BITS-1:0]  c,
                                         input int unsigned          half);
        widx = ((({{(64-ROW_BITS){1'b0}}, r} << BANK_BITS) |
                  {{(64-BANK_BITS){1'b0}}, b}) << COL_BITS |
                  {{(64-COL_BITS){1'b0}}, c}) * 4 + 64'(half);
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            now <= 0; act_pending <= 0; rd_pending <= 0; pipe_wr <= 0;
            n_act <= 0; n_pre <= 0; n_rd <= 0; n_viol <= 0;
            for (int b = 0; b < BANKS; b++) begin
                bank_open[b] <= 0; bank_row[b] <= '0; bank_ready[b] <= 0;
            end
            for (int i = 0; i < 64; i++) begin pipe_vld[i] <= 0; pipe_data[i] <= '0; end
        end else begin
            now <= now + 1;

            // ── row command bus ────────────────────────────────────────────
            if (dfi_aword_valid) begin
                if (act_pending) begin
                    bank_open[act_bank]  <= 1'b1;
                    bank_row[act_bank]   <= {act_row_hi, dfi_aword};
                    bank_ready[act_bank] <= now + TRCD_CK;
                    act_pending          <= 1'b0;
                    n_act                <= n_act + 1;
                end else begin
                    unique case (dfi_aword[AWORD_BITS-1 -: 2])
                        A_ACT: begin
                            act_bank    <= dfi_aword[AWORD_BITS-3 -: BANK_BITS];
                            act_row_hi  <= dfi_aword[ROW_HI_BITS-1:0];
                            act_pending <= 1'b1;
                        end
                        A_PRE: begin
                            bank_open[dfi_aword[AWORD_BITS-3 -: BANK_BITS]] <= 1'b0;
                            n_pre <= n_pre + 1;
                        end
                        default: ;
                    endcase
                end
            end

            // ── column command bus ─────────────────────────────────────────
            if (dfi_dword_valid) begin
                if (rd_pending) begin
                    rd_pending <= 1'b0;
                    n_rd       <= n_rd + 1;
                    if (!bank_open[rd_bank] || now < bank_ready[rd_bank]) begin
                        n_viol <= n_viol + 1;     // READ before tRCD, or to a closed bank
                    end
                    // Data lands TCL cycles later, two 128-bit words per AXI beat.
                    pipe_data[(now + TCL_CK) % 64]     <=
                        {mix(widx(rd_bank, bank_row[rd_bank], dfi_dword[COL_BITS-1:0], 1)),
                         mix(widx(rd_bank, bank_row[rd_bank], dfi_dword[COL_BITS-1:0], 0))};
                    pipe_vld [(now + TCL_CK) % 64]     <= 1'b1;
                    pipe_data[(now + TCL_CK + 1) % 64] <=
                        {mix(widx(rd_bank, bank_row[rd_bank], dfi_dword[COL_BITS-1:0], 3)),
                         mix(widx(rd_bank, bank_row[rd_bank], dfi_dword[COL_BITS-1:0], 2))};
                    pipe_vld [(now + TCL_CK + 1) % 64] <= 1'b1;
                end else if (dfi_dword[DWORD_BITS-1 -: 2] == D_RD) begin
                    rd_bank    <= dfi_dword[DWORD_BITS-3 -: BANK_BITS];
                    rd_pending <= 1'b1;
                end
            end

            // ── data return ────────────────────────────────────────────────
            dfi_rddata       <= pipe_data[now % 64];
            dfi_rddata_valid <= pipe_vld [now % 64];
            pipe_vld[now % 64] <= 1'b0;
        end
    end
endmodule

`default_nettype wire
