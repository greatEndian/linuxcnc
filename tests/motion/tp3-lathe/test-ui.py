#!/usr/bin/env python3
# Feed per revolution (G95): the tool goes with the spindle, also while the
# spindle is changing its speed. The spindle is simulated.
# Each part prints "part x: ok" or "part x: FAIL, why".

import linuxcnc
import linuxcnc_util
import hal
import math
import os
import shutil
import sys
import tempfile
import time

here = os.path.dirname(os.path.abspath(__file__))
ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
T = int(ini.find("EMCMOT", "SERVO_PERIOD")) * 1e-9    # the servo period
CUT = 8                                 # the line of the first cut in every program
X, Z, MEASURED, TRUE, COMMANDED, LINE = range(6)    # the columns of a sample: two speeds in rev/s, the commanded one in rev/min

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


def wait(cond, what, timeout=30):
    end = time.time() + timeout
    while time.time() < end:
        drain()
        s.poll()
        said = messages()
        check(not said, "%s: %s" % (what, said and said[0]))
        if cond():
            return
        time.sleep(0.002)
    raise Failed("timed out waiting for %s, at X %.3f Z %.3f" % (what, s.position[0], s.position[2]))


def idle():
    return s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos


def run(program, steps=(), lines=(CUT,)):
    """run a program; steps: (seconds behind the begin of the cut, what to do). The samples of the cut, 1 mm behind its begin and in front of its end, with the speed of the tool as last column"""
    c.mode(linuxcnc.MODE_AUTO)
    c.wait_complete()
    c.program_open(os.path.join(here, program))
    faults = hal.get_value("tp3mod.faults")
    drain()
    del samples[:]
    hal.set_p("sampler.0.enable", "1")
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.motion_line == CUT and s.current_vel > 1.0, "the cut")
    t0 = time.time()
    for at, step in steps:
        wait(lambda: time.time() - t0 >= at, "a step of the test")
        step()
    wait(idle, "the end of " + program)
    time.sleep(0.05)
    hal.set_p("sampler.0.enable", "0")
    drain()
    check(hal.get_value("tp3mod.faults") == faults, "a fault")
    rows = [tuple(b) + (math.hypot(b[X] - a[X], b[Z] - a[Z]) / T,) for a, b in zip(samples, samples[1:]) if b[LINE] in lines]
    way, at = 0.0, []
    for r in rows:
        way += r[-1] * T
        at.append(way)
    check(way > 10.0, "the cut is only %.3f mm long" % way)
    return [r for r, w in zip(rows, at) if 1.0 <= w <= way - 1.0]


def part_a():
    """constant surface speed: at every moment the chip is as thick as programmed. A cut that stands alone follows the spindle in every servo cycle"""
    cut = run("face.ngc")
    check(cut[-1][TRUE] > 2.0 * cut[0][TRUE], "the spindle does not speed up")
    off = max((r[-1] / (0.2 * r[TRUE]) - 1.0 for r in cut), key=abs)
    check(abs(off) < 0.015, "the chip is %+.1f %% off" % (100.0 * off))


def part_b():
    """a very quick spindle, half as fast and back again: the tool is never slower or faster than the spindle was in the last 20 ms"""
    hal.set_p("spindle-ramp.maxv", "100000")
    try:
        cut = run("turn.ngc", ((1.0, lambda: c.spindleoverride(0.5)), (2.5, lambda: c.spindleoverride(1.0))))
    finally:
        c.spindleoverride(1.0)
        hal.set_p("spindle-ramp.maxv", "3000")
    check(min(r[TRUE] for r in cut) < 26.0, "the spindle did not change its speed")
    for k, r in enumerate(cut):
        near = [q[TRUE] for q in cut[max(0, k - 20):k + 1]]
        check(0.097 * min(near) < r[-1] < 0.103 * max(near), "the tool goes %.3f mm/s, the spindle allows %.3f to %.3f" % (r[-1], 0.1 * min(near), 0.1 * max(near)))


def part_c():
    """the measured speed is lost: the tool stands, and goes on when it is back"""
    cut = run("turn.ngc", ((1.0, lambda: hal.set_p("spindle-lost.sel", "1")), (2.0, lambda: hal.set_p("spindle-lost.sel", "0"))))
    lost = [k for k, r in enumerate(cut) if r[MEASURED] == 0.0]
    check(len(lost) > 500, "the measured speed was not lost")
    check(max(r[-1] for r in cut[lost[0] + 200:lost[-1]]) == 0.0, "the tool does not stand")


def part_d():
    """from one diameter to another one: with the first rapid move the spindle gets the speed of the next cut, not the one of where X is"""
    run("two-cuts.ngc")
    way = [r for r in samples if CUT < r[LINE] < CUT + 4]
    check(len(way) > 100, "the way between the cuts was not seen")
    check(max(r[X] for r in way) > 21.0, "the tool does not go out")
    wanted = 150000.0 / (2.0 * math.pi * 8.0)
    off = max((r[COMMANDED] / wanted - 1.0 for r in way[10:]), key=abs)
    check(abs(off) < 0.01, "on the way the commanded speed is %+.1f %% off that of the next cut" % (100.0 * off))
    cut = [r for r in samples if r[LINE] == CUT][5:-5]      # the number of the line comes a cycle behind the speed
    check(max(abs(r[COMMANDED] * 2.0 * math.pi * r[X] / 150000.0 - 1.0) for r in cut) < 0.01, "in the cut the speed does not belong to X")


def part_e():
    """the same as part a in a contour, whose steps are made ahead for the speed the spindle will have"""
    cut = run("contour.ngc", (), (CUT, CUT + 1, CUT + 2))
    check(cut[-1][TRUE] > 2.0 * cut[0][TRUE], "the spindle does not speed up")
    off = max((r[-1] / (0.2 * r[TRUE]) - 1.0 for r in cut), key=abs)
    check(abs(off) < 0.05, "the chip is %+.1f %% off" % (100.0 * off))


def gap():
    """the measured speed is 0 for one servo cycle"""
    hal.set_p("spindle-gap-once.in", "0")
    time.sleep(0.01)
    hal.set_p("spindle-gap-once.in", "1")


def gaps(cut):
    """the cycles of a cut in which the measured speed was 0 while the spindle turned"""
    return [k for k, r in enumerate(cut) if r[MEASURED] == 0.0 and r[TRUE] > 1.0]


def part_f():
    """one servo cycle without a measured speed in a cut that stands alone: a spindle does not stop within a cycle, so the tool goes on"""
    cut = run("turn.ngc", ((1.0, gap),))
    lost = gaps(cut)
    check(len(lost) == 1, "the measured speed was 0 in %d cycles, not in one" % len(lost))
    slow = min(r[-1] / (0.1 * r[TRUE]) for r in cut)
    check(slow > 0.97, "the tool goes down to %.0f %% of its speed" % (100.0 * slow))


def part_g():
    """the same in a contour"""
    cut = run("contour.ngc", ((0.5, gap),), (CUT, CUT + 1, CUT + 2))
    lost = gaps(cut)
    check(len(lost) == 1, "the measured speed was 0 in %d cycles, not in one" % len(lost))
    off = max((r[-1] / (0.2 * r[TRUE]) - 1.0 for r in cut), key=abs)
    check(abs(off) < 0.05, "the chip is %+.1f %% off" % (100.0 * off))


def sparse():
    """from now on every second servo cycle reads 0 and the others twice the speed: an encoder with less than one count per cycle"""
    hal.set_p("spindle-sparse.sel", "1")


def sparse_cut(program, at, per, lines=(CUT,)):
    """the largest error of the chip, 0.3 s behind the begin of such a signal: by then the last 64 readings are all of that kind"""
    try:
        cut = run(program, ((at, sparse),), lines)
    finally:
        hal.set_p("spindle-sparse.sel", "0")
    first = next(k for k, r in enumerate(cut) if r[MEASURED] > 1.5 * r[TRUE])
    rest = cut[first + 300:]
    check(len(rest) > 300, "only %d cycles of the cut with such a signal" % len(rest))
    check(sum(1 for r in rest if r[MEASURED] == 0.0) > 0.4 * len(rest), "the signal is not 0 in every second cycle")
    return max((r[-1] / (per * r[TRUE]) - 1.0 for r in rest), key=abs)


def part_h():
    """a signal that is 0 in every second cycle while the spindle turns steadily: the zeros are readings, not gaps, and the tool goes with the mean of all of them"""
    off = sparse_cut("turn.ngc", 0.5, 0.1)
    check(abs(off) < 0.05, "the chip is %+.1f %% off" % (100.0 * off))


def part_i():
    """the same in a contour"""
    off = sparse_cut("contour.ngc", 0.3, 0.2, (CUT, CUT + 1, CUT + 2))
    check(abs(off) < 0.05, "the chip is %+.1f %% off" % (100.0 * off))


# rev/min, mm per revolution, seconds looked at. With 4000 counts per turn (1000 lines), 6 and 3 rev/min give 0.4 and 0.2 counts per 1 ms cycle, and 12 rev/min gives 0.1 counts per 125 us cycle
J_SPINDLE = ((12, 2.0, 9.0), (6, 2.0, 18.0), (3, 2.0, 28.0))


def way_of_one_turn(rows, per):
    """the longest way of the tool in one turn of the spindle, from any cycle on, in programmed ones; and the turns seen"""
    revs, way = [0.0], [0.0]
    for r in rows:
        revs.append(revs[-1] + r[TRUE] * T)
        way.append(way[-1] + r[-1] * T)
    most, j = 0.0, 1
    for i in range(len(revs)):
        end = revs[i] + 1.0
        while j < len(revs) and revs[j] < end:
            j += 1
        if j == len(revs):
            break
        at = way[j - 1] + (way[j] - way[j - 1]) * (end - revs[j - 1]) / (revs[j] - revs[j - 1])
        most = max(most, (at - way[i]) / per)
    return most, revs[-1]


def run_for(program, lines, seconds):
    """run a program until it ends, at most this long behind the begin of the cut; all samples of the cut from its first one, with the speed of the tool as last column"""
    c.mode(linuxcnc.MODE_AUTO)
    c.wait_complete()
    c.program_open(program)
    faults = hal.get_value("tp3mod.faults")
    drain()
    del samples[:]
    hal.set_p("sampler.0.enable", "1")
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.motion_line == CUT, "the cut")
    t0 = time.time()
    wait(lambda: idle() or time.time() - t0 >= seconds, "the end of " + program, seconds + 30)
    if not idle():
        c.abort()
        c.wait_complete()
        wait(idle, "the abort of " + program)
    time.sleep(0.05)
    hal.set_p("sampler.0.enable", "0")
    drain()
    check(hal.get_value("tp3mod.faults") == faults, "a fault")
    return [tuple(b) + (math.hypot(b[X] - a[X], b[Z] - a[Z]) / T,) for a, b in zip(samples, samples[1:]) if b[LINE] in lines]


def part_j():
    """an encoder of 4000 counts per turn at 12, 6 and 3 rev/min: gaps longer than 1 ms come behind every count, and in no turn the tool goes more than 5 % farther than programmed (it may stand)"""
    worst = []
    folder = tempfile.mkdtemp()
    hal.set_p("spindle-enc.sel", "1")
    try:
        for rpm, per, seconds in J_SPINDLE:
            program = os.path.join(folder, "j-%d.ngc" % rpm)
            with open(program, "w") as f:       # the first line of the cut is line CUT
                f.write("(part j)\nG21 G18 G90 G40 G49 G8\nG64 P0.01\nG0 X10 Z0\nG97 S%d M3\nG95 F%g\nG4 P0.2\nG1 Z-20\nG0 X20\nG94 F200\nM5\nM2\n" % (rpm, per))
            rows = run_for(program, (CUT,), seconds)
            ratio, turns = way_of_one_turn(rows, per)
            zeros = sum(r[MEASURED] == 0.0 for r in rows)
            sys.stderr.write("J rpm=%d ratio=%.4f turns=%.2f zero_cycles=%d cycles=%d way_mm=%.3f\n"
                             % (rpm, ratio, turns, zeros, len(rows), sum(r[-1] for r in rows) * T))
            check(turns >= 1.0, "less than one turn seen")
            worst.append((ratio, rpm))
    finally:
        hal.set_p("spindle-enc.sel", "0")
        shutil.rmtree(folder)
    ratio, rpm = max(worst)
    check(ratio <= 1.05, "at %d rev/min the tool goes %.3f times the programmed way in one turn" % (rpm, ratio))


c.state(linuxcnc.STATE_ESTOP_RESET)
c.state(linuxcnc.STATE_ON)
c.home(-1)
c.wait_complete()
l.wait_for_home([1, 1, 0, 0, 0, 0, 0, 0, 0])
for name, part in (("a", part_a), ("b", part_b), ("c", part_c), ("d", part_d), ("e", part_e), ("f", part_f), ("g", part_g), ("h", part_h), ("i", part_i), ("j", part_j)):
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
