#!/bin/bash
# one start for each of the three files lib/hallib/tp3*.hal, and one with a
# move that is refused; tp3log writes one log for every program that runs
rm -rf sim.var logs
for s in strict rt-limit development refused; do
    linuxcnc -r $s.ini > $s.out 2> $s.err || echo "$s: linuxcnc ended with an error"
    cat $s.out $s.err >&2
    grep "^$s: " $s.out
    grep -ho '^tp3chk: mode [A-Z][A-Z]*' logs/session.txt
    cat logs/2*.txt >&2
    [ $s = refused ] || echo "logs with cycles over the limit: $(cat logs/2*.txt | grep -c '^realtime     cycles over the limit while the machine moved [1-9]')"
    sed -n 's|^NC program .*/\([^/]*\) (.*|\1|p; s|^RESULT  *\([^;]*\);.*|\1|p' logs/2*.txt | paste -d ' ' - -        # which program, and how it ended
    rm -rf logs
done
