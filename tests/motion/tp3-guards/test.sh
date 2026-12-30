#!/bin/bash
# The guards of the planner tp3 around a running program. One start that must
# be refused (part a), one start for part b, and three starts for the lock
# for real drives (part c).
unset DISPLAY                           # no window of tp3log
rm -rf sim.var logs

run() {                                 # name, CASE, sed command for the ini file
    sed -e "s/^CASE = .*/CASE = $2/" -e "${3:-}" test.ini > "run-$1.ini"
    timeout -k 5 80 linuxcnc -r "run-$1.ini" > "$1.out" 2>&1 < /dev/null || echo "$1: linuxcnc ended with an error" >&2
    cat "$1.out" >&2
}

run bad none 's/^#OVERRIDE_PERIOD/OVERRIDE_PERIOD = soon/'
run main main
# planner and checker without rights: this PC is not ready for real drives
(
    ulimit -r 0 -l 64
    run card card
    run unlocked card 's/^#LOCK/LOCK = 0/'
    run bare bare
)

if grep -qF '[TP3]OVERRIDE_PERIOD = "soon" must be a time in ms, 0 to 1000' bad.out && ! grep -q '^started:' bad.out &&
   grep -qF 'a changed override is taken over at most every 200 ms' main.out; then
    echo 'part a: ok'
else
    echo 'part a: FAIL'
fi
grep '^part b:' main.out
if grep -qx 'lock: stays off' card.out && grep -qx 'lock: on' unlocked.out && grep -qx 'lock: on' bare.out; then
    echo 'part c: ok'
else
    echo "part c: FAIL, $(grep -h '^lock:' card.out unlocked.out bare.out | paste -s -d ';')"
fi
rm -rf run-*.ini bad.out main.out card.out unlocked.out bare.out logs sim.var*
