#!/bin/sh
# Runs every test in tests/softbody/ except the benchmark. Usage: tools/run_soft_tests.sh [name ...] (names without soft_)
cd "$(dirname "$0")/.." || exit 1
if [ $# -gt 0 ]; then
    tests=""
    for n in "$@"; do tests="$tests tests/softbody/soft_$n.flow"; done
else
    tests=$(ls tests/softbody/soft_*.flow | grep -v soft_bench)
fi
pass=0
fail=0
for t in $tests; do
    name=$(basename "$t" .flow)
    out=$(nice -n 10 flow run "$t" 2>&1)
    echo "$out" | grep -E "^[a-z]+:" 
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
