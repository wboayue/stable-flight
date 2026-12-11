#!/usr/bin/env bash
# Lists the firmware's largest stack frames, the bytes each function's prologue reserves
# (`sub`/`subw sp, #n`), from the release ELF, and the stack's room (`_stack_start` - `_stack_end`, as
# memory.x lays it out) left after the largest. With STACK_HEADROOM_BYTES set, exits 1 when
# that room is less.
#
# A frame is one function's own reservation, not a call chain's depth: RTIC's `init` holds the
# largest, and runs alone with interrupts off, so its frame is the boot stack's peak; the
# headroom is for the call chains and interrupts after boot, which this doesn't sum.
# Usage (from firmware/ark-fpv, after a release build): ./stack-frames.sh [count]
set -euo pipefail

count=${1:-10}
[ "$count" -ge 1 ] || count=1
# The ELF cargo built: under CARGO_TARGET_DIR when set (relative to this directory, as cargo
# reads it here), else ./target.
elf=${CARGO_TARGET_DIR:-target}/thumbv7em-none-eabihf/release/ark-fpv
if [ ! -f "$elf" ]; then
  echo "stack-frames: no ELF at $elf; build first (cargo build --release)" >&2
  exit 1
fi
bin="$(rustc --print sysroot)/lib/rustlib/$(rustc -vV | sed -n 's/^host: //p')/bin"
objdump="$bin/llvm-objdump"

frames=$("$objdump" -d -C --no-show-raw-insn "$elf" | awk '
  function hex(s,   i, n, c) {
    n = 0
    s = tolower(s)
    for (i = 3; i <= length(s); i++) {
      c = index("0123456789abcdef", substr(s, i, 1)) - 1
      n = n * 16 + c
    }
    return n
  }
  /^[0-9a-f]+ <.*>:$/ { fn = substr($0, index($0, "<") + 1); sub(/>:$/, "", fn); next }
  /\tsub(\.w|w)?\tsp, (sp, )?#0x[0-9a-f]+/ {
    match($0, /#0x[0-9a-f]+/)
    n = hex(substr($0, RSTART + 1, RLENGTH - 1))
    if (n > best[fn]) best[fn] = n
  }
  END { for (f in best) printf "%d\t%s\n", best[f], f }
' | sort -rn)

head -n "$count" <<< "$frames" | cut -c1-160
largest=$(head -n 1 <<< "$frames" | cut -f1)
if [ -z "$largest" ]; then
  echo "stack-frames: no frames found in $elf" >&2
  exit 1
fi
symbol() { "$bin/llvm-nm" "$elf" | awk -v name="$1" '$3 == name { print $1 }'; }
stack_start=$((16#$(symbol _stack_start)))
stack_end=$((16#$(symbol _stack_end)))
headroom=$((stack_start - stack_end - largest))
echo "stack: $((stack_start - stack_end)) B, largest frame $largest B, headroom $headroom B"
if [ -n "${STACK_HEADROOM_BYTES:-}" ] && [ "$headroom" -lt "$STACK_HEADROOM_BYTES" ]; then
  echo "::error::stack headroom $headroom B after the largest frame is under $STACK_HEADROOM_BYTES B"
  exit 1
fi
