#!/bin/sh
# Runs every test in tests/deform/. Usage: tools/run_deform_tests.sh [name ...] (names without deform_)
# The tests print their numbers and a PASS or FAIL line. The softbody beam tests that the shell reuses run with
# tools/run_soft_tests.sh.
cd "$(dirname "$0")/.." || exit 1
if [ $# -gt 0 ]; then
    tests=""
    for n in "$@"; do tests="$tests tests/deform/deform_$n.flow"; done
else
    tests=$(ls tests/deform/deform_*.flow)
fi
pass=0
fail=0
for t in $tests; do
    name=$(basename "$t" .flow)
    out=$(nice -n 10 flow run "$t" 2>&1)
    echo "$out" | grep -v -E "^\s*$|ensure_flowc|warning|note:|\^|~|^ *[0-9]+ \||Running|Compiling|FLOW|Ready|Program finished|^-+$|Exit code"
    if echo "$out" | grep -q "^PASS $name" && echo "$out" | grep -q "Exit code: 0"; then
        echo "PASS  $name"
        pass=$((pass + 1))
    else
        echo "FAIL  $name"
        echo "$out" | grep -E "^FAIL|error:|Exit code" | head -8
        fail=$((fail + 1))
    fi
done
echo "$pass passed, $fail failed"
[ "$fail" -eq 0 ]
