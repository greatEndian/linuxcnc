#!/bin/bash
# the word M287 and the setups of configs/sim/axis/tp3_setups, without a window
rm -f sim.var
linuxcnc -r test.ini > test.out 2> test.err || echo "test: linuxcnc ended with an error"
cat test.out test.err >&2
grep "^part " test.out
grep -q "^Traceback" test.err && echo "test: a Python program ended with a traceback"
rm -f test.out test.err sim.var sim.var.bak
