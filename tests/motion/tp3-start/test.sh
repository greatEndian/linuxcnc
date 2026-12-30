#!/bin/bash
# start.ngc, then short-moves.ngc on the same machine with a higher jerk limit
trap 'rm -f short-moves.ini' EXIT
sed -E 's/^(MAX_JERK|MAX_LINEAR_JERK) = 2000$/\1 = 50000/' test.ini > short-moves.ini
linuxcnc -r test.ini && linuxcnc -r short-moves.ini && echo "Completed successfully" > result
