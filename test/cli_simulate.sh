#!/bin/sh
# The binary against its own slave over a pseudo-terminal.
set -eu
BIN="$1"
OUT="$("$BIN" --simulate)"
echo "$OUT"
echo "$OUT" | grep -q 'failures=0' || { echo "the simulated run reported failures" >&2; exit 1; }
echo "$OUT" | grep -q 'crc_check=self-ok' || { echo "the CRC self-check failed" >&2; exit 1; }
echo "$OUT" | grep -q 'exceptions=1' || { echo "the out-of-range read did not raise exactly one exception" >&2; exit 1; }
echo "$OUT" | grep -q 'slave now holds 1234' || { echo "the write did not land" >&2; exit 1; }
