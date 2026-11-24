#!/bin/sh
# Run every tests/*.flow with `flow run`. A test is a program whose main
# returns 0 on success. Exit status is non-zero when any test fails.
# Usage: tools/run_tests.sh [name-substring]
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root" || exit 2
filter=${1:-}
pass=0
fail=0
failed=""
for t in tests/*.flow; do
    [ -e "$t" ] || continue
    case "$t" in *"$filter"*) ;; *) continue ;; esac
    start=$(date +%s)
    out=$(flow run "$t" 2>&1)
    rc=$?
    secs=$(( $(date +%s) - start ))
    if [ $rc -eq 0 ]; then
        pass=$((pass + 1))
        printf 'PASS  %-34s %3ss\n' "$t" "$secs"
    else
        fail=$((fail + 1))
        failed="$failed $t"
        printf 'FAIL  %-34s %3ss (exit %s)\n' "$t" "$secs" "$rc"
        printf '%s\n' "$out" | tail -n 25
    fi
done
echo "passed $pass, failed $fail"
if [ $fail -gt 0 ]; then
    echo "failing:$failed"
    exit 1
fi
if [ $pass -eq 0 ]; then
    echo "no tests ran"
    exit 1
fi
exit 0
