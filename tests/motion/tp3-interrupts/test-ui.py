#!/usr/bin/env python3
# The corner modes of the planner of tp3mod stay over machine off and on and
# over an E-stop: G64 P, G61 and G64 P E, each given once by MDI.
# Each part prints "part x: ok" or "part x: FAIL, why".

import linuxcnc
import linuxcnc_util
import hal
import os
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
joints = int(ini.find("KINS", "JOINTS"))
P, E = 0.01, 0.1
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


def at(*want):
    s.poll()
    return max(abs(a - b) for a, b in zip(s.position, want)) < 1e-6


def mode(m):
    s.poll()
    if s.task_mode != m:
        c.mode(m)
        c.wait_complete()


def on():
    c.state(linuxcnc.STATE_ESTOP_RESET)
    c.state(linuxcnc.STATE_ON)
    c.wait_complete()


def mdi(line, timeout=20):
    mode(linuxcnc.MODE_MDI)
    c.mdi(line)
    c.wait_complete()
    wait(idle, "MDI " + line, timeout)


def start(name):
    mode(linuxcnc.MODE_AUTO)
    c.program_open(os.path.join(here, name))
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, name + " to start")


def stop():
    """Stop, then wait until the machine stands"""
    c.abort()
    c.wait_complete()
    last = None
    end = time.time() + 10
    while time.time() < end:
        drain()
        s.poll()
        if s.interp_state == linuxcnc.INTERP_IDLE and s.position == last:
            break
        last = s.position
        time.sleep(0.1)
    messages()


class record:
    """the sampled rows of the servo cycles while inside"""
    def __enter__(self):
        drain()
        del samples[:]
        hal.set_p("sampler.0.enable", "1")
        return samples

    def __exit__(self, *a):
        time.sleep(0.05)
        hal.set_p("sampler.0.enable", "0")
        drain()


def off_on():
    c.state(linuxcnc.STATE_OFF)
    c.wait_complete()
    time.sleep(0.2)
    on()


def estop():
    c.state(linuxcnc.STATE_ESTOP)
    c.wait_complete()
    time.sleep(0.2)
    on()


def corner(what):
    """run corner.ngc and return its sampled rows"""
    with record() as rows:
        start("corner.ngc")
        wait(idle, what + ": corner.ngc to end")
    check(at(0, 0, 0, 0), what + ": ends at " + place())
    return list(rows)


def beside(x, y):
    """how far X Y is from the legs X0..10 at Y0 and Y0..10 at X10"""
    return min(((x - min(max(x, 0), 10)) ** 2 + y ** 2) ** 0.5,
               ((x - 10) ** 2 + (y - min(max(y, 0), 10)) ** 2) ** 0.5)


def kept(words):
    """the corner mode given by MDI is still there behind machine off and on,
    and behind an E-stop"""
    for name, interrupt in (("off and on", off_on), ("E-stop", estop)):
        stop()
        mdi(words)
        mdi("G0 X0 Y0 Z0 A0")
        interrupt()
        rows = corner(name)
        off = max(beside(r[0], r[1]) for r in rows)
        near = min(((r[0] - 10) ** 2 + r[1] ** 2) ** 0.5 for r in rows)
        # the corner from Y into a pure A turn: Y short of 10 while A turns
        short_turned = [(10 - r[1], r[3]) for r in rows if 10 - r[1] > 1e-9 and r[3] > 1e-9 and r[0] > 5]
        if words == "G61":
            check(off < 1e-6 and near < 1e-6 and not short_turned,
                  "G61 lost over %s: the corner is rounded by %.4f mm" % (name, max(off, near)))
        else:
            check(off <= P + 1e-6, "%s lost over %s: %.4f mm beside the path" % (words, name, off))
            check(near > 1e-4, "%s over %s: the corner is not rounded" % (words, name))
        if "E" in words:
            bad = [p for p in short_turned if p[0] > P + 1e-9 and p[1] > E + 1e-9]
            check(not bad, "E lost over %s: %.4f mm short with A at %.4f" % ((name,) + (bad[0] if bad else (0, 0))))
            check(short_turned, "E over %s: no blend into the A turn" % name)


on()
c.home(-1)
c.wait_complete()
l.wait_for_home([1] * joints + [0] * (9 - joints))
only = os.environ.get("PARTS", "").split()      # PARTS="g61" runs only that one
bad = 0
for name, words in (("g64-p", "G64 P0.01"), ("g61", "G61"), ("g64-e", "G64 P0.01 E0.1")):
    if only and name not in only:
        continue
    t0 = time.time()
    try:
        stop()
        on()
        messages()
        mdi("G21 G90 G94 G64 P0.01")
        kept(words)
        said = messages()
        check(not said, "message: %s" % (said and said[0]))
        check(hal.get_value("sampler.0.overruns") == 0, "the sampler lost rows")
        print("part %s: ok" % name)
    except Failed as x:
        print("part %s: FAIL, %s" % (name, x))
        bad = 1
    print("%s took %.1f s" % (name, time.time() - t0), file=sys.stderr)
    sys.stdout.flush()
sys.exit(bad)
