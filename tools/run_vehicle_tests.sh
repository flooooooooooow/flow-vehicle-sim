#!/bin/sh
# Run the vehicle tests (tests/vehicle/*.flow, except files starting with an underscore).
# Each is a program whose main returns 0 on success. Prints PASS or FAIL per test with the
# wall time, and the last lines of output for failures. Exit status is non-zero on any failure.
# Usage: tools/run_vehicle_tests.sh [name-substring]
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root" || exit 2
filter=${1:-}
pass=0
fail=0
failed=""
for t in tests/vehicle/*.flow; do
    [ -e "$t" ] || continue
    case "$t" in */_*) continue ;; esac
    case "$t" in *"$filter"*) ;; *) continue ;; esac
    start=$(date +%s)
    out=$(flow run "$t" 2>&1)
    rc=$?
    secs=$(( $(date +%s) - start ))
    if [ $rc -eq 0 ]; then
        pass=$((pass + 1))
        printf 'PASS  %-36s %3ss\n' "$t" "$secs"
    else
        fail=$((fail + 1))
        failed="$failed $t"
        printf 'FAIL  %-36s %3ss (exit %s)\n' "$t" "$secs" "$rc"
        printf '%s\n' "$out" | tail -n 25
    fi
done
echo "passed $pass, failed $fail"
[ $fail -gt 0 ] && { echo "failing:$failed"; exit 1; }
[ $pass -eq 0 ] && { echo "no tests ran"; exit 1; }
exit 0
