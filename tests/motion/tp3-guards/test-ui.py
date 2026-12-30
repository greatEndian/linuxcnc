#!/usr/bin/env python3
# The window of the test. [TEST]CASE says what it does:
#   none   nothing
#   main   b: a dragged feed slider
#   card   c: the lock, with a pin as a driver for real hardware has it
#   bare   c: the same without such a pin
# Each part prints "part x: ok" or "part x: FAIL, why".

import os
import sys
import time

import hal
import linuxcnc
import linuxcnc_util

here = os.path.dirname(os.path.abspath(__file__))
ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
case = ini.find("TEST", "CASE")
joints = int(ini.find("KINS", "JOINTS"))
T = 0.001                               # the servo period
F = 50.0                                # the feed of line.ngc, mm/s

h = hal.component("python-ui")
sampler = hal.stream(h, hal.sampler_base, "f")
h.ready()
print("started: " + case)
sys.stdout.flush()
if case == "none":
    sys.exit(0)
if case == "card":
    card = hal.component("lcec")        # the name of a driver for real hardware
    card.newpin("something", hal.HAL_BIT, hal.HAL_OUT)
    card.ready()

c = linuxcnc.command()
s = linuxcnc.stat()
e = linuxcnc.error_channel()
l = linuxcnc_util.LinuxCNC(command=c, status=s, error=e)
said = []


class Failed(Exception):
    pass


def check(cond, why):
    if not cond:
        raise Failed(why)


def listen():
    while True:
        m = e.poll()
        if not m:
            return
        said.append(m[1])
        print("message: " + m[1].strip(), file=sys.stderr)


def x():
    s.poll()
    return s.position[0]


def wait(cond, what, timeout=10):
    end = time.time() + timeout
    while time.time() < end:
        listen()
        s.poll()
        if cond():
            return
        time.sleep(0.005)
    raise Failed("timed out waiting for %s, at X %.4f" % (what, x()))


def idle():
    return s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos


def pin(name):
    try:
        return hal.get_value(name)
    except Exception:
        return None


def lock():
    wait(lambda: pin("tp3.ready"), "planner and checker", 15)
    time.sleep(0.3)
    c.state(linuxcnc.STATE_ESTOP_RESET)
    c.wait_complete(3)
    time.sleep(0.5)
    listen()
    c.state(linuxcnc.STATE_ON)
    c.wait_complete(3)
    end = time.time() + 1.0
    while time.time() < end:
        listen()
        time.sleep(0.02)
    s.poll()
    on = s.task_state == linuxcnc.STATE_ON and pin("motion.motion-enabled")
    if on:
        print("lock: on")
    elif any("the machine must stay off" in m for m in said):
        print("lock: stays off")
    else:
        print("lock: stays off without a sentence")


if case != "main":
    lock()
    sys.exit(0)


def on():
    c.state(linuxcnc.STATE_ESTOP_RESET)
    c.state(linuxcnc.STATE_ON)
    c.wait_complete(5)


def mode(m):
    s.poll()
    if s.task_mode != m:
        c.mode(m)
        c.wait_complete(3)


def run(name):
    mode(linuxcnc.MODE_AUTO)
    c.program_open(os.path.join(here, name))
    c.wait_complete(3)
    c.auto(linuxcnc.AUTO_RUN, 1)


def speeds():
    """the speed of X in each of some hundred servo cycles from now, mm/s"""
    while sampler.readable:
        sampler.read()
    hal.set_p("sampler.0.enable", "1")
    time.sleep(0.15)
    hal.set_p("sampler.0.enable", "0")
    time.sleep(0.02)
    rows = []
    while sampler.readable:
        rows.append(sampler.read()[0])
    check(len(rows) > 20, "no rows from the sampler")
    return [(b - a) / T for a, b in zip(rows, rows[1:])]


def all_at(want, what):
    v = speeds()
    worst = max(v, key=lambda a: abs(a - want))
    check(abs(worst - want) < 1e-4, "%s: %.4f mm/s and not %.4f" % (what, worst, want))


def dragged():
    c.feedrate(1.0)
    run("line.ngc")
    wait(lambda: x() > 10, "line.ngc to move")
    for i in range(1, 41):              # 100 % down to 50 %
        c.feedrate(1.0 - 0.5 * i / 40)
        time.sleep(0.01)
    time.sleep(0.5)
    all_at(F / 2, "half a second behind the drag")
    c.feedrate(0.8)
    c.feedrate(0.0)
    time.sleep(0.5)
    all_at(0.0, "half a second behind 0 %")
    c.feedrate(1.0)
    wait(idle, "line.ngc to end", 20)
    check(abs(x() - 150) < 1e-6, "line.ngc ends at X %.4f" % x())


on()
c.home(-1)
c.wait_complete(5)
l.wait_for_home([1] * joints + [0] * (9 - joints))
wait(lambda: pin("tp3.ready"), "planner and checker", 15)
bad = 0
for part, what in (("b", dragged),):
    t0 = time.time()
    try:
        c.abort()
        c.wait_complete(3)
        on()
        c.feedrate(1.0)
        what()
        print("part %s: ok" % part)
    except Failed as why:
        print("part %s: FAIL, %s" % (part, why))
        bad = 1
    print("part %s took %.1f s" % (part, time.time() - t0), file=sys.stderr)
    sys.stdout.flush()
sys.exit(bad)
