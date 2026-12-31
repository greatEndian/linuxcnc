#!/usr/bin/env python3
# A program that has ended with an error must not keep the next one from
# starting: nobody closes LinuxCNC for that. The error here: the process that
# checks the motion gets no computing time at the start of a program (a PC that
# swaps or hangs), and after two seconds the program ends with a message. Then
# the next one runs from its start to its end, behind Stop, behind machine off
# and on, and when it is simply started. Nothing moves in between.

import linuxcnc
import linuxcnc_util
import hal
import os
import signal
import subprocess
import sys
import time

here = os.path.dirname(os.path.abspath(__file__))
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


def fail(text):
    checker(signal.SIGCONT)
    print(text)
    sys.exit(1)


def checker(sig):
    for pid in subprocess.run(["pidof", "tp3chk"], stdout=subprocess.PIPE).stdout.split():
        os.kill(int(pid), sig)


def message():
    err = e.poll()
    return err[1] if err and err[0] in (linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR) else None


def idle():
    s.poll()
    return s.interp_state == linuxcnc.INTERP_IDLE and s.queue == 0 and s.inpos


def start():
    c.mode(linuxcnc.MODE_AUTO)
    c.wait_complete()
    c.program_open(os.path.join(here, "start.ngc"))
    c.auto(linuxcnc.AUTO_RUN, 1)


def good(what):
    """the program runs from its start to its end, without a message"""
    start()
    end = time.time() + 30
    begun = False
    while time.time() < end:
        text = message()
        if text:
            fail("%s: %s" % (what, text))
        if not begun:
            s.poll()
            begun = s.interp_state != linuxcnc.INTERP_IDLE
        elif idle():
            off = max(abs(a - b) for a, b in zip(s.position[:3], END))
            if off > 1e-6:
                fail("%s ends %.6f mm beside X 5 Y 5 Z 0" % (what, off))
            print("%s: at its end" % what)
            return
        time.sleep(0.01)
    fail("%s: not at its end after 30 s, at X %.4f Y %.4f Z %.4f" % ((what,) + tuple(s.position[:3])))


def error():
    """a program that ends with an error; the axes stand, and stay there"""
    checker(signal.SIGSTOP)
    start()
    end = time.time() + 6
    text = None
    while time.time() < end and not text:
        text = message()
        time.sleep(0.01)
    checker(signal.SIGCONT)
    if not text:
        fail("the checker was stopped for 6 s, and nobody has said so")
    end = time.time() + 5
    while not idle():
        if time.time() > end:
            fail("the program with the error does not end")
        time.sleep(0.01)
    at = s.position
    time.sleep(1.0)
    while message():
        pass
    s.poll()
    if max(abs(a - b) for a, b in zip(s.position, at)) > 1e-9:
        fail("the axes move after the program has ended with an error")


good("the first program")
error()
c.abort()
c.wait_complete()
good("the next one behind Stop")
error()
c.state(linuxcnc.STATE_OFF)
c.wait_complete()
c.state(linuxcnc.STATE_ON)
c.wait_complete()
good("the next one behind machine off and on")
error()
good("the next one, simply started")
