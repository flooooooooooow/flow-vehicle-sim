#!/bin/sh
# Run the audio tests (tests/audio/audio_test_*.flow). Each is a program whose main returns 0 on
# success and prints the measured numbers. Heavy steps run under nice. Prints PASS or FAIL per test
# with the wall time, and the last lines of output for failures. No audio device is opened.
# Usage: tools/run_audio_tests.sh [name-substring]
# Set AUD_VERBOSE=1 to print every check line.
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root" || exit 2
filter=${1:-}
pass=0
fail=0
failed=""
for t in tests/audio/audio_test_*.flow; do
    [ -e "$t" ] || continue
    case "$t" in *"$filter"*) ;; *) continue ;; esac
    start=$(date +%s)
    out=$(nice -n 10 flow run "$t" 2>&1)
    rc=$?
    secs=$(( $(date +%s) - start ))
    summary=$(printf '%s\n' "$out" | grep '^checks ' | tail -n 1)
    if [ $rc -eq 0 ]; then
        pass=$((pass + 1))
        printf 'PASS  %-44s %4ss  %s\n' "$t" "$secs" "$summary"
        [ -n "$AUD_VERBOSE" ] && printf '%s\n' "$out" | grep -E '^(ok|FAIL|   )'
    else
        fail=$((fail + 1))
        failed="$failed $t"
        printf 'FAIL  %-44s %4ss (exit %s)\n' "$t" "$secs" "$rc"
        printf '%s\n' "$out" | grep -E '^(FAIL|checks)|rror' | tail -n 25
    fi
done
echo "passed $pass, failed $fail"
[ $fail -gt 0 ] && { echo "failing:$failed"; exit 1; }
[ $pass -eq 0 ] && { echo "no tests ran"; exit 1; }
exit 0
