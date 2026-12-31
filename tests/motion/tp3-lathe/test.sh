#!/bin/bash
# one start: a lathe with a simulated spindle that needs time for a new speed
rm -f sim.var
linuxcnc -r test.ini > test.out 2> test.err || echo "test: linuxcnc ended with an error"
cat test.out test.err >&2
grep '^part ' test.out
rm -f test.out test.err sim.var
