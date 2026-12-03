// hbm_ctrl_rd_tb — qualify the AXI4->DFI read controller with a hash oracle.
//
// Issues AXI read bursts through the controller against a JEDEC-timed DFI
// model, dumps every returned beat, and reports the cycle cost. The digest is
// taken outside, by sim/check_oracle.py, against the same mix() the model uses
// -- so a wrong bank, row or column returns correct data for the WRONG place
// and the digest says so immediately.

`default_nettype none

module hbm_ctrl_rd_tb;
    localparam int unsigned AXI_DATA_W = 256;
    localparam int unsigned AXI_ADDR_W = 33;
    localparam int unsigned AXI_ID_W   = 4;
    localparam int unsigned BURSTS     = 32;
    localparam int unsigned BEATS      = 8;     // ARLEN = BEATS-1

    logic clk = 0, rst_n = 0;
    always #1 clk = ~clk;

    logic                    arvalid, arready;
    logic [AXI_ADDR_W-1:0]   araddr;
    logic [7:0]              arlen;
    logic                    rvalid, rready, rlast;
    logic [AXI_DATA_W-1:0]   rdata;
    logic [1:0]              rresp;
    logic [AXI_ID_W-1:0]     rid;

    logic                    aw_v, dw_v, rd_v;
    logic [9:0]              aw;
    logic [7:0]              dw;
    logic [127:0]            rddata;
    int unsigned             n_act, n_pre, n_rd, n_viol;

    hbm_ctrl_rd #(.AXI_DATA_W(AXI_DATA_W), .AXI_ADDR_W(AXI_ADDR_W), .AXI_ID_W(AXI_ID_W))
    dut (.clk, .rst_n,
         .s_axi_arvalid(arvalid), .s_axi_arready(arready), .s_axi_araddr(araddr),
         .s_axi_arlen(arlen), .s_axi_arsize(3'd5), .s_axi_arburst(2'b01), .s_axi_arid('0),
         .s_axi_rvalid(rvalid), .s_axi_rready(rready), .s_axi_rdata(rdata),
         .s_axi_rlast(rlast), .s_axi_rresp(rresp), .s_axi_rid(rid),
         .dfi_aword_valid(aw_v), .dfi_aword(aw),
         .dfi_dword_valid(dw_v), .dfi_dword(dw),
         .dfi_rddata(rddata), .dfi_rddata_valid(rd_v));

    hbm4_dfi_model mem (.clk, .rst_n,
         .dfi_aword_valid(aw_v), .dfi_aword(aw),
         .dfi_dword_valid(dw_v), .dfi_dword(dw),
         .dfi_rddata(rddata), .dfi_rddata_valid(rd_v),
         .n_act, .n_pre, .n_rd, .n_viol);

    // The signature, computed in hardware at line rate. This is the check
    // that could run in silicon; everything else here is simulation scaffolding.
    logic [63:0] sig;
    misr #(.WIDTH(64), .DATA_W(AXI_DATA_W))
    u_misr (.clk, .rst_n, .en(rvalid && rready), .data(rdata), .sig(sig));

    int unsigned cycles = 0, beats_got = 0, bursts_done = 0;
    int          fh;

    always_ff @(posedge clk) if (rst_n) cycles <= cycles + 1;

    assign rready = 1'b1;

    // Dump every returned beat, most-significant word first, one per line.
    always_ff @(posedge clk) begin
        if (rst_n && rvalid && rready) begin
            $fwrite(fh, "%032x%032x\n", rdata[255:128], rdata[127:0]);
            beats_got <= beats_got + 1;
            if (rlast) bursts_done <= bursts_done + 1;
        end
    end

    initial begin
        fh = $fopen("sim/oracle_stream.hex", "w");
        if (fh == 0) begin $display("cannot open sim/oracle_stream.hex"); $finish; end
        arvalid = 0; araddr = '0; arlen = BEATS - 1;
        repeat (8) @(posedge clk);
        rst_n = 1;

        for (int unsigned i = 0; i < BURSTS; i++) begin
            @(posedge clk);
            araddr  <= i * BEATS * (AXI_DATA_W/8);
            arvalid <= 1'b1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            arvalid <= 1'b0;
            while (bursts_done != i + 1) @(posedge clk);
        end

        repeat (20) @(posedge clk);
        $fclose(fh);

        $display("");
        $display("=== hbm_ctrl_rd, against a JEDEC-timed DFI model ===");
        $display("  bursts            %0d x %0d beats = %0d beats", BURSTS, BEATS, beats_got);
        $display("  bytes returned    %0d", beats_got * (AXI_DATA_W/8));
        $display("  cycles            %0d", cycles);
        $display("  cycles per beat   %0.2f", real'(cycles) / real'(beats_got));
        $display("  ACTIVATE issued   %0d", n_act);
        $display("  PRECHARGE issued  %0d", n_pre);
        $display("  READ issued       %0d", n_rd);
        $display("  row hits          %0d", n_rd - n_act);
        $display("  row misses        %0d", n_act);
        $display("  timing violations %0d", n_viol);
        $display("  MISR signature    %016x", sig);
        $display("  stream written    sim/oracle_stream.hex");
        $display("");
        if (n_viol != 0) $display("  *** TIMING VIOLATIONS -- the controller read before tRCD ***");
        $finish;
    end
endmodule

`default_nettype wire
