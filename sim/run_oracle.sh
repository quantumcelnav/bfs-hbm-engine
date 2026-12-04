#!/usr/bin/env bash
# Qualify hbm_ctrl_rd against a JEDEC-timed DFI model with a hash oracle.
#
#   sim/run_oracle.sh            build, run, check
#   sim/run_oracle.sh --mutate   seed a fault first, and prove the oracle fails
#
# The --mutate run is the negative control and it is not optional in spirit: a
# test that has only ever passed has not been shown to be capable of failing.
# It shifts the column field by one bit -- an ordinary address-map error -- and
# the point is what the counters do. They do not move. Cycles per beat, row
# hits, row misses and timing violations are all identical to the clean run.
# Only the digest changes. That is the whole argument for the method.
set -euo pipefail
cd "$(dirname "$0")/.."

MUTATE=0
[[ "${1:-}" == "--mutate" ]] && MUTATE=1

cleanup() { [[ -f /tmp/.ctrl.orig ]] && mv /tmp/.ctrl.orig rtl/hbm_ctrl_rd.sv || true; }
trap cleanup EXIT

if [[ $MUTATE -eq 1 ]]; then
  cp rtl/hbm_ctrl_rd.sv /tmp/.ctrl.orig
  python3 - <<'PY'
from pathlib import Path
p = Path("rtl/hbm_ctrl_rd.sv"); s = p.read_text(encoding="utf-8")
a = "        col  = addr[COL_LSB  +: COL_BITS];"
assert s.count(a) == 1, "mutation site not found"
p.write_text(s.replace(a, "        col  = addr[COL_LSB+1 +: COL_BITS];"), encoding="utf-8")
PY
  echo "*** SEEDED FAULT: column field shifted one bit ***"
  echo
fi

verilator --binary -Wno-fatal -Wno-DECLFILENAME --timing -j 4 \
  -o ctrl_sim --Mdir sim/obj -Irtl -Itb \
  tb/hbm_ctrl_rd_tb.sv rtl/hbm_ctrl_rd.sv rtl/bist_sig.sv tb/hbm4_dfi_model.sv > /dev/null

./sim/obj/ctrl_sim | sed -n '/===/,/stream written/p'
echo
python3 sim/check_oracle.py
