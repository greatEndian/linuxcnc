#!/bin/bash
# parts a, c, d, g and h on a plain XYZ machine, part b on one with a locking rotary axis
rm -f sim.var
for m in test locking; do
    linuxcnc -r $m.ini > $m.out 2> $m.err || echo "$m: linuxcnc ended with an error"
    cat $m.out $m.err >&2
    grep '^part ' $m.out
    rm -f $m.out $m.err
done
