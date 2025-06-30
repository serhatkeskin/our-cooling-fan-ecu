#!/bin/bash
# Quality pipeline for the cooling fan ECU. Every stage must pass:
#   1. strict build (-Wall -Wextra -Wpedantic -Werror) and Clang static analyzer
#   2. SIL tests against an AddressSanitizer/UBSan build
#   3. source-based coverage gate on the ECU (lines >= 95 %, branches >= 90 %)
set -euo pipefail
cd "$(dirname "$0")"
python="${PYTHON:-python3}"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
flags=(-std=c++17 -Wall -Wextra -Wpedantic -Werror)

echo "[sim] strict build and static analysis"
c++ "${flags[@]}" -O2 can_ecu.cpp -o can_ecu
c++ "${flags[@]}" --analyze -Xclang -analyzer-output=text can_ecu.cpp -o /dev/null

echo "[sim] sanitizer build and SIL tests"
c++ "${flags[@]}" -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all can_ecu.cpp -o "$work/can_ecu_asan"
CAN_ECU="$work/can_ecu_asan" "$python" -m unittest -q test_can_ecu

echo "[sim] coverage gate"
c++ -std=c++17 -O0 -fprofile-instr-generate -fcoverage-mapping can_ecu.cpp -o "$work/can_ecu_cov"
LLVM_PROFILE_FILE="$work/%p.profraw" CAN_ECU="$work/can_ecu_cov" "$python" -m unittest -q test_can_ecu 2>/dev/null
xcrun llvm-profdata merge -o "$work/ecu.profdata" "$work"/*.profraw
xcrun llvm-cov report "$work/can_ecu_cov" -instr-profile="$work/ecu.profdata" | awk '
    /^TOTAL/ { lines = $10; branches = $13; sub("%", "", lines); sub("%", "", branches)
               printf "line coverage %s %%, branch coverage %s %%\n", lines, branches
               exit !(lines >= 95 && branches >= 90) }'
echo "[sim] passed"
