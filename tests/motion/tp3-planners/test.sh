#!/bin/bash
# parts a, c, d, g, h and i on a plain XYZ machine, part b on one with a locking rotary axis,
# part j on the plain one with PLANNER_TYPE = 0, part k on it without this line and without jerk limits,
# part l on the plain one with jerk limits at the joints alone
rm -f sim.var
sed "s/^PLANNER_TYPE = 1/PLANNER_TYPE = 0/" test.ini > zero.ini
sed -E "/^(PLANNER_TYPE|MAX_JERK|MAX_LINEAR_JERK)/d" test.ini > old.ini
awk '/^\[/ {axis = /^\[AXIS_/} !/^MAX_LINEAR_JERK/ && !(axis && /^MAX_JERK/)' test.ini > joint.ini
for m in test locking zero old joint; do
    linuxcnc -r $m.ini > $m.out 2> $m.err || echo "$m: linuxcnc ended with an error"
    cat $m.out $m.err >&2
    grep '^part ' $m.out
    rm -f $m.out $m.err
done
rm -f zero.ini old.ini joint.ini
