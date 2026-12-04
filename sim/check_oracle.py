#!/usr/bin/env python3
"""The hash oracle for hbm_ctrl_rd.

Recomputes, independently of the RTL, what the memory SHOULD have returned for
the address stream the testbench requested, and compares SHA-256 digests.

The point of taking the digest rather than diffing word by word: a controller
that decodes the wrong bank, row or column gets CORRECT data from the WRONG
place. Every word looks plausible on its own. The digest does not.
"""
import hashlib
import sys

M64 = (1 << 64) - 1
BYTE_BITS, COL_BITS, BANK_BITS, ROW_BITS = 5, 5, 4, 14
COL_LSB  = BYTE_BITS
BANK_LSB = COL_LSB + COL_BITS
ROW_LSB  = BANK_LSB + BANK_BITS
BURSTS, BEATS, BYTES_PER_BEAT = 32, 8, 32


def mix(i: int) -> int:
    """Must match mix() in tb/hbm4_dfi_model.sv exactly, 64-bit wrapping."""
    x = (i + 0x9E3779B97F4A7C15) & M64
    x = ((x ^ (x >> 30)) * 0xBF58476D1CE4E5B9) & M64
    x = ((x ^ (x >> 27)) * 0x94D049BB133111EB) & M64
    return (x ^ (x >> 31)) & M64


def widx(bank, row, col, half):
    # Four 64-bit units per column: one READ returns two 128-bit DFI words.
    return ((((row << BANK_BITS) | bank) << COL_BITS) | col) * 4 + half


def expected_lines():
    for i in range(BURSTS):
        base = i * BEATS * BYTES_PER_BEAT
        for b in range(BEATS):
            a = base + b * BYTES_PER_BEAT
            col  = (a >> COL_LSB)  & ((1 << COL_BITS) - 1)
            bank = (a >> BANK_LSB) & ((1 << BANK_BITS) - 1)
            row  = (a >> ROW_LSB)  & ((1 << ROW_BITS) - 1)
            w0 = (mix(widx(bank, row, col, 1)) << 64) | mix(widx(bank, row, col, 0))
            w1 = (mix(widx(bank, row, col, 3)) << 64) | mix(widx(bank, row, col, 2))
            # The controller puts the SECOND DFI word in rdata[255:128].
            yield f"{w1:032x}{w0:032x}"


MISR_W, MISR_POLY = 64, 0xD800000000000000


def misr(lines, width=MISR_W, poly=MISR_POLY):
    """Model the hardware MISR in rtl/bist_sig.sv exactly.

    A beat is folded in `width`-sized chunks, low chunk first, so the signature
    depends on the ORDER of the chunks as well as their contents -- which is how
    it catches beats returned out of sequence.
    """
    m = (1 << width) - 1
    sig = 0
    for ln in lines:
        beat = int(ln.strip(), 16)
        nbits = len(ln.strip()) * 4
        for c in range(nbits // width):
            chunk = (beat >> (c * width)) & m
            top = (sig >> (width - 1)) & 1
            sig = ((sig << 1) & m) ^ (poly & m if top else 0) ^ chunk
    return sig


def digest(lines):
    h = hashlib.sha256()
    for ln in lines:
        h.update(ln.strip().encode())
    return h.hexdigest()


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "sim/oracle_stream.hex"
    try:
        got = [ln for ln in open(path, encoding="utf-8").read().split() if ln]
    except OSError as e:
        print(f"check_oracle: {e}", file=sys.stderr)
        return 2

    want = list(expected_lines())
    h_got, h_want = digest(got), digest(want)
    m_got, m_want = misr(got), misr(want)

    print("=== hash oracle ===")
    print(f"  beats expected    {len(want)}")
    print(f"  beats returned    {len(got)}")
    print(f"  expected digest   {h_want}")
    print(f"  returned digest   {h_got}")
    print(f"  expected MISR     {m_want:016x}")
    print(f"  returned MISR     {m_got:016x}")
    if h_got == h_want and len(got) == len(want):
        print("  RESULT            PASS -- every byte matched the independent model")
        return 0

    print("  RESULT            FAIL")
    if len(got) != len(want):
        print(f"  beat count differs: {len(got)} vs {len(want)}")
    bad = [k for k, (g, w) in enumerate(zip(got, want)) if g != w]
    if bad:
        print(f"  first wrong beat  #{bad[0]} of {len(want)}   ({len(bad)} wrong in total)")
        k = bad[0]
        print(f"    expected {want[k]}")
        print(f"    returned {got[k]}")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
