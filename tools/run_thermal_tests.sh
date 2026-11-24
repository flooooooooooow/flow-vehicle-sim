#!/bin/sh
# Run the thermal and electric tests (tests/thermal/thermal_*.flow, tests/electric/elec_*.flow),
# then check that no function or struct name in libraries/vehicle-sim/src/thermal or libraries/vehicle-sim/src/electric collides with a name
# defined elsewhere in src or third_party (all Flow modules share one C namespace).
# Each test is a program whose main returns 0 on success.
# Usage: tools/run_thermal_tests.sh [name-substring]
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root" || exit 2
filter=${1:-}
pass=0
fail=0
failed=""
for t in tests/thermal/thermal_*.flow tests/electric/elec_*.flow; do
    [ -e "$t" ] || continue
    case "$t" in *"$filter"*) ;; *) continue ;; esac
    start=$(date +%s)
    out=$(flow run "$t" 2>&1)
    rc=$?
    secs=$(( $(date +%s) - start ))
    if [ $rc -eq 0 ]; then
        pass=$((pass + 1))
        printf 'PASS  %-40s %3ss\n' "$t" "$secs"
    else
        fail=$((fail + 1))
        failed="$failed $t"
        printf 'FAIL  %-40s %3ss (exit %s)\n' "$t" "$secs" "$rc"
        printf '%s\n' "$out" | tail -n 25
    fi
done
# Name collision check.
tmp=$(mktemp -d)
pat='^(export )?(function|struct) [A-Za-z_0-9]+'
grep -hoE "$pat" libraries/vehicle-sim/src/thermal/*.flow libraries/vehicle-sim/src/electric/*.flow 2>/dev/null | awk '{print $NF}' | sort > "$tmp/mine"
find libraries apps -name '*.flow' -not -path 'libraries/vehicle-sim/src/thermal/*' -not -path 'libraries/vehicle-sim/src/electric/*' -not -path 'apps/drive/src/bundle/*' -exec grep -hoE "$pat" {} + \
    | awk '{print $NF}' | sort -u > "$tmp/others"
dups=$(uniq -d "$tmp/mine")
ours_only=$(sort -u "$tmp/mine" | comm -12 - "$tmp/others")
rm -rf "$tmp"
if [ -n "$dups" ]; then echo "COLLISION inside thermal/electric: $dups"; fail=$((fail + 1)); fi
if [ -n "$ours_only" ]; then echo "COLLISION with other trees:$ours_only"; fail=$((fail + 1)); fi
[ -z "$dups" ] && [ -z "$ours_only" ] && echo "PASS  name collision check"
echo "passed $pass, failed $fail"
[ $fail -gt 0 ] && { echo "failing:$failed"; exit 1; }
[ $pass -eq 0 ] && { echo "no tests ran"; exit 1; }
exit 0
