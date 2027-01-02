#!/usr/bin/env python3
# A limit of X is lowered by its pin while a program runs: the axes stop on
# the path, what is left is calculated again with the new limit, and the
# program goes on to its end.
# Each part prints "part x: ok" or "part x: FAIL, why".

import linuxcnc
import linuxcnc_util
import hal
import math
import os
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
P = 0.05                                # G64 P of shape.ngc
T = 0.001                               # the servo period

h = hal.component("python-ui")
sampler = hal.stream(h, hal.sampler_base, ini.find("TEST", "SAMPLE"))
h.ready()

c = linuxcnc.command()
s = linuxcnc.stat()
e = linuxcnc.error_channel()
l = linuxcnc_util.LinuxCNC(command=c, status=s, error=e)
samples = []


class Failed(Exception):
    pass


def check(cond, why):
    if not cond:
        raise Failed(why)


def drain():
    while sampler.readable:
        samples.append(sampler.read())


def messages():
    said = []
    while True:
        m = e.poll()
        if not m:
            return said
        if m[0] in (linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR):
            said.append(m[1])


def place():
    s.poll()
    return " ".join("%.4f" % v for v in s.position[:4])


def wait(cond, what, timeout=20):
    end = time.time() + timeout
    while time.time() < end:
        drain()
        s.poll()
        said = messages()
        check(not said, "%s: %s" % (what, said and said[0]))
        if cond():
            return
        time.sleep(0.005)
    raise Failed("timed out waiting for %s, at %s" % (what, place()))


def idle():
    return s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos


OLD = {"max_velocity": 200.0, "max_acceleration": 1500.0, "max_jerk": 20000.0}


def mode(m):
    s.poll()
    if s.task_mode != m:
        c.mode(m)
        c.wait_complete()


def limit(name, value):
    hal.set_p("ini.x." + name, str(value))


def usual():
    for name in OLD:
        limit(name, OLD[name])
    time.sleep(0.05)


def to_start():
    mode(linuxcnc.MODE_MDI)
    c.mdi("G0 X0 Y0 Z0")
    c.wait_complete()
    wait(idle, "the way back to the start")
    usual()


def start(program="shape.ngc"):
    mode(linuxcnc.MODE_AUTO)
    c.program_open(os.path.join(here, program))
    drain()
    del samples[:]
    hal.set_p("sampler.0.enable", "1")
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, "the program to start")


def rows():
    time.sleep(0.05)
    hal.set_p("sampler.0.enable", "0")
    drain()
    return list(samples)


def leg(x, y, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    u = min(max(((x - x0) * dx + (y - y0) * dy) / (dx * dx + dy * dy), 0), 1)
    return math.hypot(x - x0 - u * dx, y - y0 - u * dy)


def beside(x, y):
    """how far X Y is from the programmed lines and circles"""
    d = min(leg(x, y, 0, 0, 40, 0), leg(x, y, 40, 0, 40, 20), leg(x, y, 0, 40, 0, 0), abs(math.hypot(x - 20, y - 30) - 10))
    if x > 20 - 1 and y > 20 - 1:
        d = min(d, abs(math.hypot(x - 20, y - 20) - 20))
    k = int(math.floor((20 - x) / 0.4))     # the short lines: 0.2 long, up and down by 0.05
    for i in (k - 1, k, k + 1):
        if 0 <= i < 50:
            a = 20 - 0.4 * i
            d = min(d, leg(x, y, a, 40, a - 0.2, 40.05), leg(x, y, a - 0.2, 40.05, a - 0.4, 40))
    return d


def judge(what, r, edges, new):
    """the record of a run: its end, its path, its output, and X behind the last change inside the new limits"""
    check(max(abs(v) for v in r[-1][:3]) < 1e-6, "%s: it ends at %s" % (what, r[-1][:3]))
    far = max(beside(p[0], p[1]) for p in r)
    check(far <= P + 1e-6, "%s: %.6f mm beside the path" % (what, far))
    n = sum(a[3] != b[3] for a, b in zip(r, r[1:]))
    check(n == edges, "%s: the output switched %d times, not %d" % (what, n, edges))
    hop = max(abs(b[i] - a[i]) for a, b in zip(r, r[1:]) for i in (0, 1))
    check(hop <= OLD["max_velocity"] * T * 1.0001, "%s: a position jumps by %.4f mm" % (what, hop))
    k = next(i for i, p in enumerate(r) if p[4] == r[-1][4])
    while k + 1 < len(r) and r[k][:3] != r[k + 1][:3]:  # the count goes up at the end of the path, the position follows
        k += 1                                          # some cycles later: the stop still has the limits of before
    x = [p[0] for p in r[k:]]
    d = x
    for name in ("max_velocity", "max_acceleration", "max_jerk"):
        d = [(b - a) / T for a, b in zip(d, d[1:])]
        most = max(abs(v) for v in d)
        check(most <= new.get(name, OLD[name]) * 1.001 + 0.001, "%s: X with %s %.1f, the limit is %.1f" % (what, name, most, new.get(name, OLD[name])))


def changed(what, steps, edges):
    """run the program; steps: (seconds behind the start, name of the limit, its new value)"""
    to_start()
    n, faults = hal.get_value("tp3mod.calculated-again"), hal.get_value("tp3mod.faults")
    start()
    t0 = time.time()
    for at, name, value in steps:
        while time.time() - t0 < at:
            drain()
            time.sleep(0.001)
        limit(name, value)
    wait(idle, what)
    r = rows()
    check(hal.get_value("tp3mod.faults") == faults, what + ": a fault")
    check(1 <= hal.get_value("tp3mod.calculated-again") - n <= len(steps), what + ": it was not calculated again")
    judge(what, r, edges, {name: value for _, name, value in steps})


def part_a():
    global edges
    to_start()
    start()
    wait(idle, "the program without a change")
    r = rows()
    edges = sum(a[3] != b[3] for a, b in zip(r, r[1:]))
    check(edges > 4, "the output does not switch")
    judge("without a change", r, edges, {})
    prev = hal.get_value("tp3planner.axis-limits")
    hal.set_p("tp3planner.axis-limits", "0" if prev else "1")
    try:
        to_start()
        start()
        wait(idle, "the program with tp3planner.axis-limits switched")
        judge("with tp3planner.axis-limits switched", rows(), edges, {})
        check(hal.get_value("tp3mod.faults") == 0, "axis-limits pin switch caused a fault")
    finally:
        hal.set_p("tp3planner.axis-limits", "1" if prev else "0")


def part_b():
    kinds = (("max_velocity", 20.0), ("max_acceleration", 400.0), ("max_jerk", 5000.0))
    for k, at in enumerate((0.4, 0.75, 1.3, 2.2, 2.7, 3.1, 3.7, 4.4, 4.9)):            # on a line, before a corner, in the arc, in the two turns, in the short lines
        changed("%s %g after %g s" % (kinds[k % 3] + (at,)), [(at,) + kinds[k % 3]], edges)
    for k in range(8):                                  # around the place where the quarter becomes a full turn: the axes stand in front of it and behind it
        at = 1.66 + 0.03 * k
        changed("speed 20 after %.2f s" % at, [(at, "max_velocity", 20.0)], edges)


def part_c():
    changed("two changes, the second while the axes stop", [(1.0, "max_velocity", 100.0), (1.03, "max_velocity", 30.0)], edges)
    changed("two changes, the second behind the standstill", [(2.5, "max_velocity", 100.0), (2.7, "max_velocity", 30.0)], edges)


def part_d():
    """a Stop right behind a change, and a limit of 0"""
    to_start()
    start()
    time.sleep(1.0)
    limit("max_velocity", 50.0)
    time.sleep(0.03)
    c.abort()
    c.wait_complete()
    wait(idle, "the Stop")
    where = s.position
    time.sleep(0.5)
    s.poll()
    check(s.position == where, "the axes move behind a Stop")
    changed("the next program", [(1.0, "max_acceleration", 700.0)], edges)
    to_start()
    start()
    time.sleep(1.0)
    messages()
    limit("max_velocity", 0.0)
    end = time.time() + 5
    said = []
    while time.time() < end and not said:
        said = messages()
        time.sleep(0.01)
    usual()
    check(any("a limit is 0 now" in m for m in said), "a limit of 0: " + (said[0] if said else "no message"))
    c.abort()
    c.wait_complete()
    wait(idle, "the end behind a limit of 0")


def held(what, program):
    """a limit is lowered while the first line of a program still waits; the axes have to stay where they are"""
    start(program)
    time.sleep(0.5)
    n = hal.get_value("tp3mod.calculated-again")
    limit("max_velocity", 100.0)
    wait(lambda: hal.get_value("tp3mod.calculated-again") > n, what + ": the calculation again")
    time.sleep(0.5)
    s.poll()
    check(max(abs(v) for v in s.position[:3]) < 1e-6, "%s: the axes move, X is %.4f" % (what, s.position[0]))


def ended(what, edges):
    wait(idle, what)
    r = rows()
    check(max(abs(v) for v in r[-1][:3]) < 1e-6 and max(p[0] for p in r) > 39.9, "%s: it does not reach its end" % what)
    n = sum(a[3] != b[3] for a, b in zip(r, r[1:]))
    check(n == edges, "%s: the output switched %d times, not %d" % (what, n, edges))


def part_e():
    """a line that waits for the spindle is not left out, however short it is"""
    to_start()
    hal.set_p("spindle.0.at-speed", "0")
    try:
        held("before the spindle is at speed", "spindle.ngc")
    finally:
        hal.set_p("spindle.0.at-speed", "1")
    ended("behind the wait for the spindle", 0)


def part_f():
    """a line whose output has not switched yet is not left out either"""
    to_start()
    c.feedrate(0.0)
    try:
        held("with the feed at 0", "output.ngc")
    finally:
        c.feedrate(1.0)
    ended("behind feed 0", 2)


c.state(linuxcnc.STATE_ESTOP_RESET)
c.state(linuxcnc.STATE_ON)
c.home(-1)
c.wait_complete()
l.wait_for_home([1, 1, 1, 0, 0, 0, 0, 0, 0])
edges = 0
for name, part in (("a", part_a), ("b", part_b), ("c", part_c), ("d", part_d), ("e", part_e), ("f", part_f)):
    try:
        part()
        print("part %s: ok" % name)
    except Failed as why:
        print("part %s: FAIL, %s" % (name, why))
        c.abort()                       # the next part begins at a standstill
        c.wait_complete()
        time.sleep(0.5)
        messages()
    sys.stdout.flush()
