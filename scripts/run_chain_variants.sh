#!/bin/bash
# Run every chain_experiment_test variant, one process each, and tally.
#
# The test binary takes ONE variant per invocation and mutates parameters as
# it goes, so the variants cannot share a process. There is no "all" switch —
# the list is derived from the source so it can never drift from what the
# binary actually accepts, which is how a new variant silently stopped being
# run before.
#
#   ./run_chain_variants.sh [workspace] [output-root]
# Every invocation prints its own output directory under output-root.
# No `set -u`: the ROS setup scripts read unbound variables by design and
# would abort the run before a single variant started.
#
# The workspace defaults to this script's own location rather than a literal
# /ws, so ctest can invoke it with no arguments from a build directory. The
# literal is kept as the last resort for the container shell.
# A caller that passes a wrong path is corrected rather than obeyed: ctest
# drops an empty argument entirely, which shifts the positional args and made
# the outdir arrive here as the workspace.
WS=${1:-}
if [ -z "$WS" ] || [ ! -d "$WS/src" ]; then
  WS=$(cd "$(dirname "$0")/../../.." && pwd)
  [ -d "$WS/src" ] || WS=/ws
fi
OUT_ROOT=${2:-/tmp/chain_variants}
# The binary is supplied by CMake ($<TARGET_FILE:...>) so the sweep runs the
# artefact of the tree ctest was invoked in. It used to be hardcoded to
# $WS/install, which meant a ctest run over ANY other build tree silently
# swept the Release install instead: a sanitizer build reported 71/71 green
# while never executing an instrumented binary. Bare-shell callers still get
# the install path.
BIN=${3:-}
chain_use_workspace_setup=0
if [ -z "$BIN" ] || [ ! -x "$BIN" ]; then
  BIN=$WS/install/path_manager/lib/path_manager/chain_experiment_test
  chain_use_workspace_setup=1
fi
[ -x "$BIN" ] || { echo "ABORT: test binary not found: $BIN" >&2; exit 2; }
[[ "$BIN" = /* ]] || BIN=$PWD/$BIN
echo "binary: $BIN"
CFG=src/mmp_path_planning/src/path_manager/config/optimizer_params.yaml

# An explicit build binary uses the caller's overlay and matching messages.
if [ "$chain_use_workspace_setup" -eq 1 ]; then
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
fi
cd "$WS" || exit 1
SRC=$PWD/src/mmp_path_planning

# The caller can pass an existing folder, even the workspace. Never clear it
# or overwrite logs from another (possibly concurrent) sweep.
[[ "$OUT_ROOT" = /* ]] || OUT_ROOT=$PWD/$OUT_ROOT
mkdir -p -- "$OUT_ROOT" || exit 2
OUT=$(mktemp -d -- "$OUT_ROOT/run.XXXXXXXXXX") || exit 2
echo "output: $OUT"
set -o pipefail
grep -oE 'if \(v == "[a-z0-9_]+"\)' \
  "$SRC/src/path_manager/test/chain_experiment_test.cpp" |
  sed 's/.*"\(.*\)".*/\1/' | sort -u > "$OUT/variants.txt" || {
    echo "ABORT: could not extract variants from $SRC" >&2
    exit 2
  }
total=$(grep -c . "$OUT/variants.txt")
echo "$total variants"
# Zero variants used to be a PASS: the tally ended with pass=0, total=0 and
# `[ "$pass" = "$total" ]` is true. A moved source file, a renamed variant
# idiom, or a bad workspace path would report a green sweep that ran nothing —
# which is the exact failure this script exists to prevent.
if [ "$total" -lt 40 ]; then
  echo "ABORT: only $total variants found in $SRC — the list is derived by" >&2
  echo "  grepping the test source, so this means the source moved or the" >&2
  echo "  variant idiom changed. Refusing to report a sweep that ran nothing." >&2
  exit 2
fi

: > "$OUT/tally.txt"
while read -r v; do
  [ -z "$v" ] && continue
  timeout 900 "$BIN" "$CFG" 3 "$v" > "$OUT/$v.log" 2>&1
  rc=$?
  n=$(grep -cE '^\[FAIL\]' "$OUT/$v.log")
  if [ $rc -eq 0 ] && [ "$n" = "0" ]; then
    echo "PASS $v" >> "$OUT/tally.txt"
  else
    echo "FAIL $v rc=$rc fails=$n" >> "$OUT/tally.txt"
  fi
done < "$OUT/variants.txt"

pass=$(grep -c '^PASS' "$OUT/tally.txt")
echo "DONE $pass/$total" | tee -a "$OUT/tally.txt" || exit 2
[ "$pass" = "$total" ]
