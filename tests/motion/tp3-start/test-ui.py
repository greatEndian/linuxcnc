#!/usr/bin/env python3
# The split planner with nothing but [TRAJ]TPMOD and the two loadusr lines
# of lib/hallib/tp3.hal: a program with corners, an arc, short lines and a stop comes
# to its end twice, the machine stands where the program says, and neither
# LinuxCNC nor the planner reports an error (the notes of tp3log at the start
# are texts, no errors). The same with moves that are as short as one step.
# Then a feed knob near its end: at feed 0 it goes up for a moment and back to
# 0 while the axes stand. The program waits there, and goes on with the feed.

import linuxcnc
import linuxcnc_util
import hal
import os
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
name = "short-moves.ngc" if "short-moves" in os.environ["INI_FILE_NAME"] else "start.ngc"
END = (5.0, 5.0, 0.0)

h = hal.component("python-ui")
h.ready()

c = linuxcnc.command()
s = linuxcnc.stat()
e = linuxcnc.error_channel()
l = linuxcnc_util.LinuxCNC(command=c, status=s, error=e)
c.state(linuxcnc.STATE_ESTOP_RESET)
c.state(linuxcnc.STATE_ON)
c.home(-1)
c.wait_complete()
l.wait_for_home([1, 1, 1, 0, 0, 0, 0, 0, 0])


def wait(cond, what, timeout=30):
    end = time.time() + timeout
    while time.time() < end:
        s.poll()
        err = e.poll()
        if err and err[0] in (linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR):
            print("%s: %s" % (what, err[1]))
            sys.exit(1)
        if cond():
            return
        time.sleep(0.01)
    print("timed out waiting for %s, at X %.4f Y %.4f Z %.4f" % ((what,) + tuple(s.position[:3])))
    sys.exit(1)


def stand(what):
    """the feed is 0: until the axes stand"""
    last = [None]

    def same():
        before, last[0] = last[0], s.position
        return before == s.position
    time.sleep(0.05)
    wait(same, what)


def knob(up):
    """feed 0, up to 3 % for so many seconds, 0 again for longer than realtime waits for data (0.2 s), then on"""
    c.feedrate(0.0)
    stand("feed 0")
    c.feedrate(0.03)
    time.sleep(up)
    c.feedrate(0.0)
    stand("feed 0 again")
    at = s.position
    time.sleep(0.5)
    s.poll()
    if s.position != at or s.interp_state == linuxcnc.INTERP_IDLE or hal.get_value("tp3mod.faults") != 0:
        print("feed up for %.3f s and back to 0: %s" % (up, "the axes move at feed 0" if s.position != at else "the program does not wait any more"))
        sys.exit(1)
    c.feedrate(1.0)
    time.sleep(0.1)


c.mode(linuxcnc.MODE_AUTO)
c.wait_complete()
for run in (1, 2):
    c.program_open(os.path.join(here, name))
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, "run %d to start" % run)
    wait(lambda: s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos, "run %d to end" % run)
    off = max(abs(a - b) for a, b in zip(s.position[:3], END))
    if off > 1e-6:
        print("run %d ends %.6f mm beside X 5 Y 5 Z 0" % (run, off))
        sys.exit(1)
    faults = hal.get_value("tp3mod.faults")
    if faults != 0:
        print("run %d: tp3mod.faults %d" % (run, faults))
        sys.exit(1)
    print("%s, run %d: at its end, no fault" % (name, run))
if name == "start.ngc":
    c.program_open(os.path.join(here, name))
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, "the run with the knob to start")
    for up in (0.001, 0.0015, 0.002, 0.003, 0.005, 0.02):
        knob(up)
    wait(lambda: s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos, "the run with the knob to end")
    if max(abs(a - b) for a, b in zip(s.position[:3], END)) > 1e-6 or hal.get_value("tp3mod.faults") != 0:
        print("the run with the knob does not reach its end")
        sys.exit(1)
    print("%s with a feed knob near its end: at its end, no fault" % name)
