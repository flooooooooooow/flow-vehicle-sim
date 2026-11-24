#!/bin/sh
# Run the real-car asset tests: tests/assets/test_asset_*.flow (each a program whose main returns 0
# on success) and the Python checks. Heavy compiles run under nice.
# Usage: tools/run_asset_tests.sh [name-substring]
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root" || exit 2
filter=${1:-}
pass=0
fail=0
if [ -z "$filter" ]; then
    if python3 -I tests/assets/check_published.py; then pass=$((pass + 1)); else fail=$((fail + 1)); fi
fi
for t in tests/assets/test_asset_*.flow; do
    [ -e "$t" ] || continue
    case "$t" in *"$filter"*) ;; *) continue ;; esac
    start=$(date +%s)
    out=$(nice -n 10 flow run "$t" 2>&1)
    rc=$?
    secs=$(( $(date +%s) - start ))
    if [ $rc -eq 0 ]; then
        pass=$((pass + 1))
        printf 'PASS  %-40s %3ss\n' "$t" "$secs"
    else
        fail=$((fail + 1))
        printf 'FAIL  %-40s %3ss (exit %s)\n' "$t" "$secs" "$rc"
        printf '%s\n' "$out" | grep -v "warning\|note:" | tail -n 25
    fi
done
echo "passed $pass, failed $fail"
[ "$fail" -eq 0 ]
