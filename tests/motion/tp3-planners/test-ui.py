#!/usr/bin/env python3
# The two planners inside tp3mod: LinuxCNC's own drives where G64 R0, a locking
# rotary axis or a joint move ask for it, the split planner everything else.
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
inch = ini.find("TRAJ", "LINEAR_UNITS") == "inch"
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


def stands():
    s.poll()
    p = s.position
    time.sleep(0.3)
    s.poll()
    return p == s.position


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


def fresh():
    """every part begins the same way: machine on, standing at zero, spindle off"""
    stop()
    on()
    if joints == 3:                     # the machine with the simulated spindle
        hal.set_p("sim_spindle.scale", "0.01666667")
    c.feedrate(1.0)
    messages()
    mdi("M5")
    r3 = " R3" if ini.find("TRAJ", "MAX_LINEAR_JERK") and not inch else ""
    mdi("G20 G90 G94 G64 P0.001" if inch else "G21 G90 G94 G64 P0.01" + r3)


def main(parts):
    on()
    c.home(-1)
    c.wait_complete()
    l.wait_for_home([1] * joints + [0] * (9 - joints))
    only = os.environ.get("PARTS", "").split()      # PARTS="a g" runs only these
    bad = 0
    for name, run in parts:
        if only and name not in only:
            continue
        t0 = time.time()
        try:
            fresh()
            run()
            said = messages()
            check(not said, "message: %s" % (said and said[0]))
            check(hal.get_value("sampler.0.overruns") == 0, "the sampler lost rows")
            print("part %s: ok" % name)
        except Failed as x:
            print("part %s: FAIL, %s" % (name, x))
            bad = 1
        print("%s took %.1f s" % (name, time.time() - t0), file=sys.stderr)
        sys.stdout.flush()
    try:
        stop()
    except Failed:
        pass
    sys.exit(bad)


def changes():
    """a: G64 R0 and back in the middle of a program: the machine stands at
    each change, R0 runs without the jerk limit, the outputs M62 to M65 switch
    where the program says, and the program ends at its end"""
    mdi("G0 X0 Y0 Z0")
    mdi("M65 P0")
    mdi("M65 P1")
    with record() as rows:
        start("changes.ngc")
        wait(idle, "the program to end", 40)
    check(at(40, 5, 0), "ends at " + place())
    x = [r[0] for r in rows]
    for p in (10.0, 25.0):
        check(any(abs(a - p) < 1e-6 and abs(b - a) < 1e-6 for a, b in zip(x, x[1:])),
              "no standstill at the change at X%g" % p)

    def jerk(lo, hi):
        return max(abs(x[i + 3] - 3 * x[i + 2] + 3 * x[i + 1] - x[i]) / T ** 3
                   for i in range(len(x) - 3) if lo <= x[i] and x[i + 3] <= hi)
    check(jerk(10, 25) > 50000, "G64 R0 still limits the jerk (%.0f)" % jerk(10, 25))
    check(jerk(25, 35) < 20000, "no jerk limit after G64 R3 (%.0f)" % jerk(25, 35))
    for pin, want in ((3, [(1, 10), (0, 20), (1, 25), (0, 35)]), (4, [(1, 25), (0, 35)])):
        got = [(int(b[pin]), a[0]) for a, b in zip(rows, rows[1:]) if a[pin] != b[pin]]
        check(len(got) == len(want) and all(g[0] == w[0] and abs(g[1] - w[1]) < 0.1 for g, w in zip(got, want)),
              "output %d switched at %s" % (pin - 3, ["%d at X%.3f" % g for g in got]))


def joint_move():
    """c: one move in joint space, from rest to rest, all joints on one line"""
    mdi("G0 X0 Y0 Z0")
    with record() as rows:
        mdi("G53.4 G1 X10 Y20 Z5 F600")
    check(at(10, 20, 5), "ends at " + place())
    check(max(abs(v) for v in rows[0][:3]) < 1e-6, "did not start from rest at zero")
    off = max(max(abs(r[1] - 2 * r[0]), abs(r[2] - 0.5 * r[0])) for r in rows)
    check(off < 1e-6, "the joints leave the line by %.6f" % off)


def to_the_change(name, x):
    """start the program and return when the machine stands at X x with moves
    still waiting: the change from LinuxCNC's planner to the split one"""
    start(name)
    end = time.time() + 15
    while time.time() < end:
        s.poll()
        if abs(s.position[0] - x) < 1e-6 and s.queue > 0:
            time.sleep(0.003)
            s.poll()
            if abs(s.position[0] - x) < 1e-6:
                return True
        if idle():
            return False
        time.sleep(0.001)
    return False


def seen_at_the_change(name, x, what):
    """a few tries: on a busy PC the look can come behind the standstill"""
    for n in range(5):
        mdi("G0 X0 Y0 Z0")
        if to_the_change(name, x):
            return
        print("%s: try %d, the change was not seen" % (what, n), file=sys.stderr)
        stop()
        on()
    raise Failed("no standstill at the change (%s)" % what)


def at_a_change():
    """d: Pause and Stop at a change between the planners"""
    seen_at_the_change("at-change.ngc", 10, "Pause")
    c.auto(linuxcnc.AUTO_PAUSE)
    time.sleep(0.5)
    check(stands(), "moves on in Pause")
    check(10 <= s.position[0] < 30, "Pause stands at " + place())
    c.auto(linuxcnc.AUTO_RESUME)
    wait(idle, "the program to end after Pause")
    check(at(30, 0, 0), "after Pause ends at " + place())
    seen_at_the_change("at-change.ngc", 10, "Stop")
    stop()
    check(stands(), "moves on after Stop")
    on()
    mdi("G0 Y0")
    start("short.ngc")
    wait(idle, "the next program to end")
    check(abs(s.position[1]) < 1e-6, "the next program ends at " + place())


def words_after_stop():
    """f: the modal words LinuxCNC gives the interpreter back at a Stop are
    those of the last move that ran, also inside a change of the planner"""
    for n in range(20):
        fresh()
        mdi("G0 X0 Y0 Z0")
        if not to_the_change("words.ngc", 5):
            print("try %d: the change was not seen" % n, file=sys.stderr)
            stop()
            continue
        stop()
        if abs(s.position[0] - 5) > 1e-6:
            print("try %d: the Stop came late, at %s" % (n, place()), file=sys.stderr)
            continue                    # too late, the next part had started
        time.sleep(0.3)
        s.poll()
        words, feed = s.gcodes, s.settings[1]
        check(900 in words and 910 not in words and feed == 600,
              "after the Stop G9%d F%g instead of G90 F600" % (910 in words, feed))
        print("words read after %d tries" % (n + 1), file=sys.stderr)
        return
    raise Failed("the moment of the change was not hit in 20 tries")


def index_wait():
    """g: machine off, by motion.enable, while the planner of LinuxCNC waits for
    the spindle index; then on again: no message about an old wait comes"""
    mdi("G0 X0 Y0 Z0")
    hal.set_p("sim_spindle.scale", "0")            # the spindle stands: no index comes
    start("index.ngc")
    wait(lambda: hal.get_value("spindle.0.index-enable"), "the wait for the index")
    time.sleep(0.3)
    check(stands() and at(0, 0, 0), "does not wait at zero")
    hal.set_p("motion.enable", "0")
    time.sleep(0.3)
    hal.set_p("motion.enable", "1")
    time.sleep(0.3)
    on()
    stop()
    hal.set_p("sim_spindle.scale", "0.01666667")
    mdi("S600 M3")
    start("after-index.ngc")
    wait(idle, "the line behind G64 R0", 10)
    check(at(10, 0, 0), "ends at " + place())
    mdi("M5")


def reverse_left_over():
    """h: AUTO_REVERSE at rest behind a move of LinuxCNC's planner, a change of
    the mode, AUTO_FORWARD: the next joint move runs"""
    mdi("G0 X0 Y0 Z0")
    mdi("G64 P0.01 R0")
    mdi("G1 X5 F600")
    mode(linuxcnc.MODE_AUTO)
    c.auto(linuxcnc.AUTO_REVERSE)
    c.wait_complete()
    time.sleep(0.2)
    mode(linuxcnc.MODE_MANUAL)
    mode(linuxcnc.MODE_AUTO)
    c.auto(linuxcnc.AUTO_FORWARD)
    c.wait_complete()
    time.sleep(0.2)
    mdi("G53.4 G0 X0 Y5", timeout=10)
    check(at(0, 5, 0), "the joint move ends at " + place())


def by_number():
    """i: G64 R0 and R0.1 to R1 are LinuxCNC's own planners, R3 is the split one,
    and so is 1 at the pin of the machine file. Short lines in a row tell them
    apart: with limited jerk LinuxCNC's planner is slower at every joint, and
    R0.1 makes it slower still; the split planner runs over the joints"""
    took, jerk = {}, {}

    def row(what):
        mdi("G0 X0 Y0 Z0")
        with record() as rows:
            start("short-lines.ngc")
            wait(idle, "the short lines, " + what, 40)
        check(at(20, 0, 0), "%s ends at %s" % (what, place()))
        x = [r[0] for r in rows]
        moves = [i for i in range(1, len(x)) if abs(x[i] - x[i - 1]) > 1e-9]        # the record can begin with the last cycle of the move before: some 1e-11 mm
        took[what] = (moves[-1] - moves[0] + 1) * T
        jerk[what] = max(abs(x[i + 3] - 3 * x[i + 2] + 3 * x[i + 1] - x[i]) for i in range(len(x) - 3)) / T ** 3
        print("%s: %.3f s, jerk %.0f" % (what, took[what], jerk[what]), file=sys.stderr)

    for r in ("R3", "R1", "R0.1", "R0"):
        mdi("G64 P0.01 Q0 " + r)
        row(r)
    mdi("G64 P0.01 Q0 R3")
    for v in ("0", "1"):
        hal.set_p("ini.traj_planner_type", v)
        time.sleep(0.3)
        row("pin " + v)
    check(took["R1"] > 1.5 * took["R3"], "R1 is as fast as R3: %.3f and %.3f s" % (took["R1"], took["R3"]))
    check(took["R0.1"] > 1.5 * took["R1"], "R0.1 is as fast as R1: %.3f and %.3f s" % (took["R0.1"], took["R1"]))
    check(abs(took["pin 1"] - took["R3"]) < 0.05 * took["R3"], "1 at the pin is not R3: %.3f and %.3f s" % (took["pin 1"], took["R3"]))
    for r in ("R3", "pin 1"):
        check(jerk[r] < 20000, "no jerk limit with %s (%.0f)" % (r, jerk[r]))
    for r in ("R0", "pin 0"):
        check(jerk[r] > 50000, "%s still limits the jerk (%.0f)" % (r, jerk[r]))


def jerk(p):
    """the largest jerk of X and Y in the positions p, one for each servo cycle"""
    return max(abs(p[i + 3][k] - 3 * p[i + 2][k] + 3 * p[i + 1][k] - p[i][k])
               for i in range(len(p) - 3) for k in (0, 1)) / T ** 3


def stands_at(p, x, y):
    """where the axes come to a standstill at X x, Y y. Where one part of a path
    ends and the next begins, a position may change in its last digits; the
    shortest real step of a cycle, from rest with the lowest jerk, is 8e-7"""
    found, moved = [], False
    for i in range(1, len(p)):
        if max(abs(p[i][k] - p[i - 1][k]) for k in (0, 1)) > 1e-9:
            moved = True
        elif moved and max(abs(p[i][0] - x), abs(p[i][1] - y)) < 1e-6:
            found.append(i)
            moved = False
    return found


def two_ways():
    """j: a machine file with PLANNER_TYPE = 0: the split planner drives without
    a jerk limit from the start and with G64 R0, with one after R3. A change
    of the way is a stop, also when it comes while the axes move"""
    mdi("G0 X20 Y0 Z0")
    with record() as rows:
        start("ways.ngc")
        wait(idle, "the program to end", 40)
    check(at(40, 0, 0), "ends at " + place())
    p = [r[:2] for r in rows]
    cuts = stands_at(p, 20, 0)
    check(len(cuts) == 2, "%d stops at the changes instead of 2" % len(cuts))
    without, limited = jerk(p[:cuts[0]]), jerk(p[cuts[0]:cuts[1]])
    print("R0: jerk %.0f, R3: jerk %.0f" % (without, limited), file=sys.stderr)
    check(without > 50000, "R0 limits the jerk (%.0f)" % without)
    check(limited < 20000, "R3 does not limit the jerk (%.0f)" % limited)


def old_machine_file():
    """k: a machine file without PLANNER_TYPE and without jerk limits, as most of
    them are: a curve of short lines is driven at speed, not at a crawl"""
    mdi("G0 X20 Y0 Z0")
    with record() as rows:
        start("circle.ngc")
        wait(idle, "the program to end", 20)
    check(at(20, 0, 0), "ends at " + place())
    p = [r[:2] for r in rows]
    took = sum(a != b for a, b in zip(p, p[1:])) * T
    print("the circle takes %.2f s" % took, file=sys.stderr)
    check(took < 3.5, "126 mm take %.1f s" % took)


def limit_at_the_joints():
    """l: a machine file with jerk limits at the joints alone: they count"""
    mdi("G0 X20 Y0 Z0")
    with record() as rows:
        start("circle.ngc")
        wait(idle, "the program to end", 30)
    check(at(20, 0, 0), "ends at " + place())
    most = jerk([r[:2] for r in rows])
    print("limit at the joints: jerk %.0f" % most, file=sys.stderr)
    check(most < 20000, "the limit of the joints does not count (%.0f)" % most)


def locking_axis():
    """b: the locking rotary axis B never moves while it is locked, and no
    other axis moves while it is unlocked"""
    mdi("G0 X0 Y0 Z1")
    mdi("G0 B0")
    with record() as rows:
        start("indexer.ngc")
        wait(idle, "the program to end", 40)
    check(at(1, 1, 1, 0, 0, 0), "ends at " + place())
    unlocks, was, ref = 0, None, None
    for r in rows:
        if bool(r[4]) != was:            # a stretch begins: locked or unlocked
            unlocks += bool(r[4]) and was is not None
            was, ref = bool(r[4]), r
        if was:
            check(max(abs(a - b) for a, b in zip(r[:3], ref[:3])) < 1e-3, "X Y or Z moved while B was unlocked, at %s" % (r[:3],))
        else:
            check(abs(r[3] - ref[3]) < 0.01, "B moved while locked, at %.3f" % r[3])
    check(unlocks == 3, "%d unlocks instead of 3" % unlocks)


if ini.find("KINS", "JOINTS") == "4":
    main([("b", locking_axis)])
elif ini.find("TRAJ", "PLANNER_TYPE") == "0":
    main([("j", two_ways)])
elif not ini.find("TRAJ", "PLANNER_TYPE"):
    main([("k", old_machine_file)])
elif not ini.find("AXIS_X", "MAX_JERK"):
    main([("l", limit_at_the_joints)])
else:
    parts = [("a", changes), ("c", joint_move), ("d", at_a_change),
             ("g", index_wait), ("h", reverse_left_over), ("i", by_number)]
    # f is not part of the test: its Stop must hit a change of a few ms, and
    # 20 tries do not always do that. By hand: PARTS=f
    if "f" in os.environ.get("PARTS", "").split():
        parts.append(("f", words_after_stop))
    main(parts)
