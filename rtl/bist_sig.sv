// bist_sig — PRPG and MISR, the cheap way to make and check a huge stream.
//
// Signature analysis, as used in LBIST/MBIST: a PRPG manufactures a
// pseudo-random stream at line rate, the design under test carries it, and a
// MISR compacts every response into one word. Compare that word to a golden
// value and you have covered the whole run with a single comparison.
//
// This replaces a SHA-256 oracle used earlier in this project. The hash gave
// cryptographic collision resistance, which nobody needs to find their own
// address-decode bug, and it cost a full core that cannot run at memory
// bandwidth. A MISR aliases at about 2^-WIDTH -- 2^-64 here -- and costs a row
// of XOR gates. It also synthesises, so the same check runs in silicon rather
// than only in simulation, which is the whole point of built-in self-test.

`default_nettype none

// ── PRPG ────────────────────────────────────────────────────────────────────
// Fibonacci LFSR, maximal length. Produces the same sequence every run from
// the same seed, which is what makes the golden signature reproducible.
module prpg #(
    parameter int unsigned WIDTH = 64,
    // x^64 + x^63 + x^61 + x^60 + 1 -- a maximal-length polynomial for 64 bits.
    parameter logic [63:0] POLY = 64'hD800000000000000
)(
    input  var logic              clk,
    input  var logic              rst_n,
    input  var logic              en,
    input  var logic [WIDTH-1:0]  seed,
    input  var logic              load,
    output var logic [WIDTH-1:0]  q
);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)      q <= {WIDTH{1'b1}};      // never all-zero: it would lock
        else if (load)   q <= (seed == '0) ? {WIDTH{1'b1}} : seed;
        else if (en)     q <= {q[WIDTH-2:0], ^(q & POLY[WIDTH-1:0])};
    end
endmodule

// ── MISR ────────────────────────────────────────────────────────────────────
// Multiple Input Signature Register: shifts, feeds back on the polynomial, and
// XORs the whole data word in on every beat. Order matters -- the same words
// arriving in a different order give a different signature, which is what
// catches a controller that returns beats out of sequence.
module misr #(
    parameter int unsigned WIDTH = 64,
    parameter int unsigned DATA_W = 256,
    parameter logic [63:0] POLY = 64'hD800000000000000
)(
    input  var logic               clk,
    input  var logic               rst_n,
    input  var logic               en,
    input  var logic [DATA_W-1:0]  data,
    output var logic [WIDTH-1:0]   sig
);
    localparam int unsigned CHUNKS = DATA_W / WIDTH;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sig <= '0;
        end else if (en) begin
            automatic logic [WIDTH-1:0] s = sig;
            // Fold the beat in one WIDTH-sized chunk at a time, so a 256-bit
            // beat is four shifts of a 64-bit register and the signature
            // depends on the order of the chunks as well as their contents.
            for (int unsigned c = 0; c < CHUNKS; c++) begin
                s = {s[WIDTH-2:0], 1'b0}
                    ^ (s[WIDTH-1] ? POLY[WIDTH-1:0] : {WIDTH{1'b0}})
                    ^ data[c*WIDTH +: WIDTH];
            end
            sig <= s;
        end
    end
endmodule

`default_nettype wire
