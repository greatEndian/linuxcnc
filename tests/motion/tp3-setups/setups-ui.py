#!/usr/bin/env python3
# The three setups of the split planner (lib/hallib/tp3*.hal): each runs a
# program to its end. With tp3-rt-limit.hal a realtime cycle over its limit
# while the machine moves stops the program on a safe stop, and after an
# abort the next program runs; the same after a move that is refused.

import linuxcnc
import linuxcnc_util
import hal
import os
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
setup = ini.find("TEST", "SETUP")
joints = int(ini.find("KINS", "JOINTS"))
END = (5.0, 5.0, 0.0)

h = hal.component("python-ui")
h.ready()

c = linuxcnc.command()
s = linuxcnc.stat()
e = linuxcnc.error_channel()
l = linuxcnc_util.LinuxCNC(command=c, status=s, error=e)


def on():
    c.state(linuxcnc.STATE_ESTOP_RESET)
    c.state(linuxcnc.STATE_ON)
    c.wait_complete()


on()
c.home(-1)
c.wait_complete()
l.wait_for_home([1] * joints + [0] * (9 - joints))


def fail(what):
    s.poll()
    print("%s: %s, at X %.4f Y %.4f Z %.4f" % ((setup, what) + tuple(s.position[:3])))
    sys.exit(1)


def wait(cond, what, timeout=30, errors=False):
    end = time.time() + timeout
    while time.time() < end:
        s.poll()
        err = e.poll()
        if err and err[0] in (linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR) and not errors:
            fail("%s: %s" % (what, err[1]))
        if cond():
            return
        time.sleep(0.01)
    fail("timed out waiting for " + what)


def start(name="start.ngc"):
    c.mode(linuxcnc.MODE_AUTO)
    c.wait_complete()
    c.program_open(os.path.join(here, name))
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, "the program to start", errors=True)


def to_its_end(faults):
    start()
    wait(lambda: s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos, "the program to end")
    off = max(abs(a - b) for a, b in zip(s.position[:3], END))
    if off > 1e-6:
        fail("the program ends %.6f mm beside its end" % off)
    if hal.get_value("tp3mod.faults") != faults:
        fail("%d faults instead of %d" % (hal.get_value("tp3mod.faults"), faults))


def clear():
    """Esc, machine on: what an operator does after a fault"""
    c.abort()
    c.wait_complete()
    while e.poll():
        pass
    on()


if setup == "refused":
    start("refused.ngc")                # a feed below the lowest speed of the planner
    wait(lambda: hal.get_value("tp3mod.faults") > 0, "the refusal", errors=True)
    wait(lambda: s.interp_state == linuxcnc.INTERP_IDLE, "the program to be ended", errors=True)
    time.sleep(0.5)
    print("%s: the program with the refused move is ended" % setup)
    clear()
    to_its_end(hal.get_value("tp3mod.faults"))
elif setup == "rt-limit":
    if not hal.get_value("tp3mod.cycle-limit-stops"):
        fail("cycle-limit-stops is off")
    hal.set_p("tp3mod.cycle-limit-ns", "100")           # no cycle is that short
    start()
    wait(lambda: hal.get_value("tp3mod.faults") > 0, "the stop", errors=True)
    wait(lambda: s.interp_state == linuxcnc.INTERP_IDLE, "the program to be ended", errors=True)
    time.sleep(0.5)
    s.poll()
    p = s.position[:3]
    time.sleep(0.2)
    s.poll()
    if p != s.position[:3]:
        fail("the machine still moves after the stop")
    if max(abs(a - b) for a, b in zip(p, END)) < 1e-6 or hal.get_value("tp3mod.cycles-over-limit") < 1:
        fail("the program was not stopped")
    print("%s: stopped on a cycle over the limit" % setup)
    hal.set_p("tp3mod.cycle-limit-ns", "100000000")     # and now every cycle is
    clear()
    to_its_end(hal.get_value("tp3mod.faults"))
else:
    if hal.get_value("tp3mod.cycle-limit-stops"):
        fail("cycle-limit-stops is on")
    hal.set_p("tp3mod.cycle-limit-ns", "100")           # only reported
    to_its_end(0)
    if hal.get_value("tp3mod.cycles-over-limit") < 1:
        fail("no cycle was counted")
print("%s: at its end" % setup)
