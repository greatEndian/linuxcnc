#!/usr/bin/env python3
# M287 in a program: the moves behind it run with the limits of its setup, read
# from the positions of every servo cycle; the operator's choice counts again at
# the end; a setup the INI file does not have ends the program with a sentence.
# Also: a panel choice during a foreign M-code waits until the program ends; a
# failed or aborted M287 in MDI does not take effect once dynamics runs again,
# not during a later program either, and an immediate new M287 is never refused.
# Each part prints "part x: ok" or "part x: FAIL, why".

import linuxcnc
import linuxcnc_util
import hal
import os
import signal
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
T = 0.001                               # the servo period
ACC, JERK = 1000.0, 20000.0             # the machine file
ROUGH = ACC, JERK                       # MODE_1 = 100 100
SEMI = ACC, 0.5 * JERK                  # MODE_2 = 100 50
FINE = 0.5 * ACC, 0.1 * JERK            # MODE_3 = 50 10
CHOICE = 2                              # what the operator has chosen

h = hal.component("python-ui")
sampler = hal.stream(h, hal.sampler_base, "ffsss")
h.ready()

c = linuxcnc.command()
s = linuxcnc.stat()
e = linuxcnc.error_channel()
l = linuxcnc_util.LinuxCNC(command=c, status=s, error=e)
samples, said = [], []


class Failed(Exception):
    pass


def check(cond, why):
    if not cond:
        raise Failed(why)


def look():
    while sampler.readable:
        samples.append(sampler.read())
    s.poll()
    while True:
        m = e.poll()
        if not m:
            break
        if m[0] in (linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR):
            said.append(m[1])


def wait(cond, what, timeout=15):
    end = time.time() + timeout
    while time.time() < end:
        look()
        if cond():
            return
        time.sleep(0.005)
    raise Failed("timed out waiting for %s%s" % (what, said and ": " + said[0] or ""))


def idle():
    return s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos


def in_force(n):
    return hal.get_value("dynamics.active") == n and not hal.get_value("dynamics.waits")


def press(n):
    hal.set_p("dynamics.choose-%d" % n, "1")
    time.sleep(0.06)
    hal.set_p("dynamics.choose-%d" % n, "0")


def run(program, during=None):
    del samples[:], said[:]
    c.mode(linuxcnc.MODE_AUTO)
    c.wait_complete()
    c.program_open(os.path.join(here, program))
    hal.set_p("sampler.0.enable", "1")
    c.auto(linuxcnc.AUTO_RUN, 1)
    wait(lambda: s.interp_state != linuxcnc.INTERP_IDLE, "the program to start")
    if during:
        during()
    wait(idle, "the program to end")
    time.sleep(0.05)
    hal.set_p("sampler.0.enable", "0")
    look()
    check(hal.get_value("sampler.0.overruns") == 0, "samples are lost")
    check(hal.get_value("tp3mod.faults") == 0, "a fault of the planner")
    # for the reader of stderr, not judged: the realtime times while the axes moved
    rows = [b for a, b in zip(samples, samples[1:]) if a[:2] != b[:2]]
    print("%s: %d cycles in motion, tp3 cycle max %d ns, exec max %d ns"
          % (program, len(rows), max((r[2] for r in rows), default=0), max((r[3] for r in rows), default=0)), file=sys.stderr)


def most(axis, other):
    """the largest acceleration, jerk and active modes of an axis while it alone moves"""
    moving = [i for i in range(1, len(samples)) if samples[i][axis] != samples[i - 1][axis]]
    check(moving, "an axis does not move")
    x = [p[axis] for p in samples[moving[0] - 5:moving[-1] + 5]]
    y = [p[other] for p in samples[moving[0] - 5:moving[-1] + 5]]
    check(max(y) - min(y) < 1e-6, "both axes move at once")
    found = []
    for _ in range(3):
        x = [(b - a) / T for a, b in zip(x, x[1:])]
        found.append(max(abs(v) for v in x))
    return found[1], found[2], {samples[i][4] for i in moving}


def limits(axis, other, name, acc, jerk, least_acc, least_jerk, mode):
    a, j, active = most(axis, other)
    print("%s: acceleration %.0f of %.0f, jerk %.0f of %.0f, active %s"
          % (name, a, acc, j, jerk, sorted(active)), file=sys.stderr)
    check(active == {mode}, "%s: dynamics.active was %s, wanted [%d]" % (name, sorted(active), mode))
    check(a <= acc * 1.001 + 0.01, "%s: acceleration %.1f, the limit is %.1f" % (name, a, acc))
    check(j <= jerk * 1.001 + 0.1, "%s: jerk %.1f, the limit is %.1f" % (name, j, jerk))
    # and the limit is used, so it is this setup that ran and not a lower one
    check(a >= least_acc and j >= least_jerk, "%s: only acceleration %.1f and jerk %.1f" % (name, a, j))


def part_a():
    """part 1 of the program, along X, with the limits of roughing"""
    run("word.ngc")
    check(not said, said and said[0])
    check(max(abs(v) for v in samples[-1][:2]) < 1e-6, "it ends at %s" % (samples[-1][:2],))
    limits(0, 1, "roughing", *ROUGH, 0.9 * ROUGH[0], 0.9 * ROUGH[1], 1)


def part_b():
    """part 2, along Y, with the limits of finishing"""
    limits(1, 0, "finishing", *FINE, 0.8 * FINE[0], 0.9 * FINE[1], 3)


def part_c():
    """the program has ended: the operator's choice is in force again"""
    wait(lambda: in_force(CHOICE), "setup %d behind the program" % CHOICE, 5)


def part_d():
    run("wrong.ngc")
    wait(lambda: said, "the sentence", 3)
    want = "M287 on line 5 refused: the INI file has no [DYNAMICS]MODE_7"
    check(want in said[0], "the sentence is: " + said[0])
    far = max(p[0] for p in samples)
    print("wrong number: X came to %.4f, ends at %.4f" % (far, samples[-1][0]), file=sys.stderr)
    check(far <= 5 + 1e-6, "the move behind the word ran, X came to %.4f" % far)
    wait(lambda: in_force(CHOICE), "setup %d behind the refusal" % CHOICE, 5)


def part_e():
    """panel choice during a foreign M-code waits until the program ends"""
    wait(lambda: in_force(CHOICE), "setup %d before part e" % CHOICE, 5)
    def choose_while_m_waits():
        wait(lambda: s.exec_state == linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD, "M131 to wait", 5)
        press(3)
        wait(lambda: hal.get_value("dynamics.waits") or hal.get_value("dynamics.active") == 3,
             "dynamics to see choose-3", 2)
        check(s.exec_state == linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD, "M131 ended before choose-3 was seen")
    run("wait.ngc", during=choose_while_m_waits)
    check(not said, said and said[0])
    check(max(abs(v) for v in samples[-1][:2]) < 1e-6, "it ends at %s" % (samples[-1][:2],))
    moving = [i for i in range(1, len(samples)) if samples[i][0] != samples[i - 1][0]]
    check(moving and {p[4] for p in samples[:moving[-1] + 1]} == {CHOICE},
          "part e: active during wait.ngc was %s" % sorted({p[4] for p in samples[:moving[-1] + 1]}))
    limits(0, 1, "semi-finishing", *SEMI, 0.9 * SEMI[0], 0.9 * SEMI[1], CHOICE)
    wait(lambda: in_force(3), "finishing behind the program", 5)


def dynamics_pid():
    ini = ("INI_FILE_NAME=" + os.environ["INI_FILE_NAME"]).encode()
    found = []
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        try:
            with open("/proc/%s/cmdline" % name, "rb") as f:
                cmd = f.read().split(b"\0")
            with open("/proc/%s/environ" % name, "rb") as f:
                env = f.read().split(b"\0")
        except OSError:
            continue
        if any(a.endswith(b"/tp3_setups/dynamics") for a in cmd) and ini in env:
            found.append(int(name))
    check(len(found) == 1, "expected 1 dynamics process for this test, found %s" % (found,))
    return found[0]


def m130_exit_ok(pid):
    """True if M130 exited 0 (reaped or zombie exit_code 0), False if killed/nonzero, None if still running"""
    try:
        with open("/proc/%d/stat" % pid) as f:
            st = f.read()
    except OSError:
        return True
    rest = st.rsplit(")", 1)[1].split()
    if rest[0] == "Z":
        return int(rest[49]) == 0
    return None


def hold_before(label, pid, end_wait):
    c.mode(linuxcnc.MODE_AUTO)
    c.wait_complete()
    press(CHOICE)
    wait(lambda: in_force(CHOICE) and hal.get_value("dynamics.program") == 0,
         "%s: setup %d before" % (label, CHOICE), 5)
    c.mode(linuxcnc.MODE_MDI)
    c.wait_complete()
    del said[:]
    prev_asker = hal.get_value("dynamics.asker")
    os.kill(pid, signal.SIGSTOP)
    try:
        c.mdi("M287 P3")
        wait(lambda: s.exec_state == linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD
             and hal.get_value("dynamics.ask") == 3 and hal.get_value("dynamics.asker") != prev_asker,
             "%s: M130 waiting" % label, 5)
        end_wait()
        wait(lambda: idle() and s.exec_state != linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD,
             "%s: MDI idle" % label, 25)
    finally:
        os.kill(pid, signal.SIGCONT)
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        look()
        act = hal.get_value("dynamics.active")
        check(act == CHOICE, "%s: setup changed to %d after CONT" % (label, act))
        time.sleep(0.05)
    check(hal.get_value("dynamics.program") == 0 and in_force(CHOICE),
          "%s: program=%d active=%d waits=%s after 2 s"
          % (label, hal.get_value("dynamics.program"), hal.get_value("dynamics.active"), hal.get_value("dynamics.waits")))
    del samples[:]
    hal.set_p("sampler.0.enable", "1")
    c.mdi("G1 X10 F6000")
    wait(idle, "%s: move out" % label, 10)
    c.mdi("G1 X0 F6000")
    wait(idle, "%s: move back" % label, 10)
    time.sleep(0.2)
    hal.set_p("sampler.0.enable", "0")
    look()
    check(hal.get_value("tp3mod.faults") == 0, "%s: a fault of the planner" % label)
    check(hal.get_value("dynamics.program") == 0 and in_force(CHOICE),
          "%s: after move program=%d active=%d waits=%s"
          % (label, hal.get_value("dynamics.program"), hal.get_value("dynamics.active"), hal.get_value("dynamics.waits")))
    rows = [b for a, b in zip(samples, samples[1:]) if a[:2] != b[:2]]
    check(rows, "%s: no motion recorded" % label)
    check({r[4] for r in rows} == {CHOICE}, "%s: active during move was %s" % (label, sorted({r[4] for r in rows})))
    print("%s: %d cycles in motion, tp3 cycle max %d ns, exec max %d ns, active=%d program=%d"
          % (label, len(rows), max((r[2] for r in rows), default=0), max((r[3] for r in rows), default=0),
             hal.get_value("dynamics.active"), hal.get_value("dynamics.program")), file=sys.stderr)


def part_f():
    """failed or aborted M287 in MDI does not take effect once dynamics runs again"""
    pid = dynamics_pid()
    fails = []
    for label, end_wait in (("f1", lambda: None),
                            ("f2", lambda: (c.abort(), c.wait_complete()))):
        try:
            hold_before(label, pid, end_wait)
        except Failed as why:
            print("%s: FAIL, %s" % (label, why), file=sys.stderr)
            fails.append(str(why))
    check(not fails, "; ".join(fails))


def part_g():
    """timed-out MDI M287 while dynamics is halted does not take effect during a later program's M-code"""
    pid = dynamics_pid()
    c.mode(linuxcnc.MODE_AUTO)
    c.wait_complete()
    press(CHOICE)
    wait(lambda: in_force(CHOICE) and hal.get_value("dynamics.program") == 0,
         "g: setup %d before" % CHOICE, 5)
    c.mode(linuxcnc.MODE_MDI)
    c.wait_complete()
    del said[:]
    prev_asker = hal.get_value("dynamics.asker")
    os.kill(pid, signal.SIGSTOP)
    stopped = True
    try:
        c.mdi("M287 P3")
        wait(lambda: s.exec_state == linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD
             and hal.get_value("dynamics.ask") == 3 and hal.get_value("dynamics.asker") != prev_asker,
             "g: M130 waiting", 5)
        wait(lambda: idle() and s.exec_state != linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD,
             "g: M130 timeout", 25)
        def cont_during_m131():
            nonlocal stopped
            wait(lambda: s.exec_state == linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD, "g: M131 to wait", 5)
            os.kill(pid, signal.SIGCONT)
            stopped = False
            time.sleep(0.3)
            check(s.exec_state == linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD, "g: M131 ended before CONT polls")
        run("wait.ngc", during=cont_during_m131)
    finally:
        if stopped:
            os.kill(pid, signal.SIGCONT)
    check(not said, said and said[0])
    check(max(abs(v) for v in samples[-1][:2]) < 1e-6, "g: it ends at %s" % (samples[-1][:2],))
    check({p[4] for p in samples} == {CHOICE}, "g: active during wait.ngc was %s" % sorted({p[4] for p in samples}))
    limits(0, 1, "g-semi", *SEMI, 0.9 * SEMI[0], 0.9 * SEMI[1], CHOICE)
    check(hal.get_value("dynamics.program") == 0 and in_force(CHOICE),
          "g: program=%d active=%d waits=%s"
          % (hal.get_value("dynamics.program"), hal.get_value("dynamics.active"), hal.get_value("dynamics.waits")))


def part_h():
    """20 times in MDI: M287 P3 with abort 0..300 ms behind; aborted restores prior setup within 1 s, completed keeps 3"""
    delays_ms = [0, 5, 12, 18, 22, 26, 29, 33, 38, 43, 49, 57, 68, 81, 99, 121, 149, 187, 233, 289]
    aborted = ended = reverted = 0
    for dms in delays_ms:
        c.mode(linuxcnc.MODE_AUTO)
        c.wait_complete()
        wait(lambda: in_force(CHOICE) and hal.get_value("dynamics.program") == 0, "h: reset", 5)
        c.mode(linuxcnc.MODE_MDI)
        c.wait_complete()
        del said[:]
        prev_asker = hal.get_value("dynamics.asker")
        c.mdi("M287 P3")
        t0 = time.monotonic()
        seen_run = finished = saw_3 = False
        mpid = None
        while time.monotonic() - t0 < dms / 1000.0:
            look()
            cur_asker = hal.get_value("dynamics.asker")
            if mpid is None and cur_asker != prev_asker:
                mpid = cur_asker
            if hal.get_value("dynamics.active") == 3:
                saw_3 = True
            if s.interp_state != linuxcnc.INTERP_IDLE or s.exec_state == linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD:
                seen_run = True
            elif seen_run and idle():
                finished = True
                break
            time.sleep(0.002)
        look()
        c.abort()
        c.wait_complete()
        wait(lambda: idle() and s.exec_state != linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD, "h: idle after abort", 5)
        cur_asker = hal.get_value("dynamics.asker")
        if mpid is None and cur_asker != prev_asker:
            mpid = cur_asker
        if finished:
            ended_well = True
        elif mpid is None:
            ended_well = False
        else:
            res = None
            end_w = time.monotonic() + 0.5
            while time.monotonic() < end_w:
                res = m130_exit_ok(mpid)
                if res is not None:
                    break
                time.sleep(0.005)
            check(res is not None, "h(%dms): M130 pid %d still running after abort" % (dms, mpid))
            ended_well = bool(res) and not said
        if ended_well:
            ended += 1
            wait(lambda: in_force(3) and hal.get_value("dynamics.program") == 3,
                 "h(%dms): setup 3 after M130 ended well" % dms, 1)
        else:
            aborted += 1
            if saw_3:
                reverted += 1
            wait(lambda: in_force(CHOICE) and hal.get_value("dynamics.program") == 0,
                 "h(%dms): setup %d within 1 s after abort" % (dms, CHOICE), 1)
    print("h: 20 shots (aborted=%d, reverted_from_3=%d, ended_well=%d)" % (aborted, reverted, ended), file=sys.stderr)
    check(aborted >= 3 and ended >= 3, "h: expected both outcomes, got aborted=%d ended=%d" % (aborted, ended))


def part_i():
    """20 times in MDI: M287 P3, abort, at once M287 P1: second one is never refused and is in force"""
    delays_ms = [0, 3, 7, 11, 15, 19, 23, 29, 33, 37, 41, 45, 50, 55, 6, 14, 21, 27, 35, 43]
    for k, dms in enumerate(delays_ms):
        c.mode(linuxcnc.MODE_AUTO)
        c.wait_complete()
        wait(lambda: in_force(CHOICE) and hal.get_value("dynamics.program") == 0, "i: reset", 5)
        c.mode(linuxcnc.MODE_MDI)
        c.wait_complete()
        del said[:]
        c.mdi("M287 P3")
        if dms:
            time.sleep(dms / 1000.0)
        c.abort()
        c.wait_complete()
        del said[:]
        c.mdi("M287 P1")
        rc = c.wait_complete(5)
        wait(lambda: idle() and s.exec_state != linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD, "i[%d]: M287 P1" % k, 5)
        look()
        check(rc == linuxcnc.RCS_DONE and not said, "i[%d]: M287 P1 refused (rc=%s, said=%s)" % (k, rc, said))
        check(in_force(1) and hal.get_value("dynamics.program") == 1,
              "i[%d]: active=%d waits=%s program=%d"
              % (k, hal.get_value("dynamics.active"), hal.get_value("dynamics.waits"), hal.get_value("dynamics.program")))
    print("i: 20 of 20 M287 P1 in force, 0 refused", file=sys.stderr)


c.state(linuxcnc.STATE_ESTOP_RESET)
c.state(linuxcnc.STATE_ON)
c.wait_complete()
wait(lambda: in_force(0), "dynamics")
hal.set_p("dynamics.select", str(CHOICE))
wait(lambda: in_force(CHOICE), "the operator's choice")

for name, part in (("a", part_a), ("b", part_b), ("c", part_c), ("d", part_d), ("e", part_e),
                   ("f", part_f), ("g", part_g), ("h", part_h), ("i", part_i)):
    try:
        part()
        print("part %s: ok" % name, flush=True)
    except Failed as why:
        print("part %s: FAIL, %s" % (name, why), flush=True)
