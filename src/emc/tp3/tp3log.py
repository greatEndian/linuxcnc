#!/usr/bin/env python3
# Helper of the split planner tp3 (lib/hallib/tp3*.hal starts it). It takes no
# part in the motion: without it a program runs just the same.
#
# 1. One log for every NC program that runs, in linuxcnc/tp3-logs of the home
#    folder ([TP3]LOG_DIR; LOG = 0: none; LOG_KEEP: so many stay, 100):
#    what ran, on which machine and in which setup, what happened when and at
#    which line, how it ended, and below that every message of planner and
#    checker.
# 2. What this PC lacks for a machine is said when the machine is switched on.
# 3. Pins tp3.*: ready, setup, warnings, running, reports, refusals, faults,
#    cycles-over-limit, reserve-ms.
# 4. The pin tp3.machine-ok, for the E-stop chain of a machine
#    (tp3-machine.hal): planner and checker run, broken rules stop the program,
#    and this PC lacks nothing. In a chain, the reason is told when it is false.
#    It keeps a machine from being switched on and never falls in motion.
# 5. Real drives: with the pins of a driver for hardware there, that pin goes
#    onto LinuxCNC's input motion.enable by itself when the E-stop is released
#    (F1): the machine stays off as long as this PC lacks something. Was F2
#    faster than this look, it goes off again, but only while the axes stand.
#    A window says what is missing, and offers the script that prepares the PC.
#    [TP3]LOCK = 0: no lock.

import atexit
import hashlib
import os
import re
import shutil
import signal
import subprocess
import sys
import time

import hal
import linuxcnc

NAMES = ("tp3planner", "tp3chk")
SESSION = "session.txt"
GONE = "tp3: %s has ended. Please close LinuxCNC and start it again"
COUNTS = ("faults", "cycles-over-limit", "cycle-longest-ns", "aborts", "calculated-again", "cycle-limit-ns")     # pins of tp3mod; the last value stays when LinuxCNC is gone
SETUPS = {1: "a broken rule stops the program", 2: "a broken rule or a realtime cycle over its limit stops the program", 3: "development: broken rules are only reported"}
FAULTS = {1: "a piece of the path was refused", 2: "the planner stopped", 3: "no checked continuation of the motion", 4: "a value on the path is not a number", 5: "a position is not a number",
          6: "planner, checker or realtime ended the program", 7: "a realtime cycle took longer than its limit"}
OURS = re.compile(r"^\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d_.*\.txt$")
MOTION = re.compile(r"(?i)[XYZABCUVW]\s*[-+.\d#\[]")
# messages for the developers: only in the list at the end of a log
DETAIL = re.compile(r"^(#|\s|tp3\w*\.c:\d+ |[A-Z][A-Z0-9]*_[A-Z0-9_]+|tp3\w*: ([A-Z][A-Z0-9]*_[A-Z0-9_]+|-g|-G|need gate|legacy|L_max source|messages of|the zero point|"
                    r"starvation fallbacks|loop message|portion|nRT affinity|cycle \d|SCHED_FIFO|exit drain|the cell table|section sid|short lines:|blends between|joints of|angular tolerance|at most|amount of work))")
# figures that go into the logs as before and no longer onto LinuxCNC's own output (DETAIL above never reaches it either)
FIGURES = re.compile(r"^tp3\w*: (job \d+: limits axis by axis|limits axis by axis|mode [A-Z]|\[TP3\]AXIS_LIMITS \d:)")
REFUSAL = re.compile(r'^tp3chk: why rec \d+ .* at (\S+) part "(.*?)" L \S+ \(([^)]*)\) R \S+ \(([^)]*)\)')
WORDS = (("c->J", "jerk along the path"), ("c->A", "acceleration along the path"), ("c->V", "speed along the path"), ("x4_vmax", "speed against the feed slider"))

# pins of the drivers for real hardware: EtherCAT, Mesa, the parallel port and the other ones of LinuxCNC
CARDS = re.compile(r"(lcec|hm2_\w+|parport|ppmc|gm|opto_ac5|hal_gpio|hal_pi_gpio|bb_gpio)\.")
# what the script tp3-machine-setup can put right
CURABLE = ("no realtime kernel", "no isolated", "only one isolated", "no realtime priority", "memory not locked")

ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])
end = False


def stop(*_):
    global end
    end = True


def folder():
    return os.path.expanduser(ini.find("TP3", "LOG_DIR") or "~/linuxcnc/tp3-logs")


def say(text):
    sys.stderr.write(text + "\n")
    sys.stderr.flush()


def value(pin, default=0):
    try:
        return hal.get_value(pin)
    except Exception:
        return default


def read(path):
    try:
        with open(path, errors="replace") as f:
            return f.read().strip()
    except OSError:
        return ""


def processes():
    """planner, checker and LinuxCNC's realtime process: name -> pid"""
    r = {}
    for p in filter(str.isdigit, os.listdir("/proc")):
        name = read("/proc/%s/comm" % p)
        if name in NAMES or name.startswith("rtapi_app"):
            r[name.split(":")[0]] = int(p)
    return r


def cpus(p, name):
    try:
        return ",".join(map(str, sorted(os.sched_getaffinity(p[name]))))
    except (KeyError, OSError):         # not there, or it has just ended
        return "-"


def realtime(tid, unknown=True):
    try:
        return os.sched_getscheduler(tid) & 0xff in (os.SCHED_FIFO, os.SCHED_RR)
    except OSError:
        return unknown                  # gone, or not ours to see: no warning


def missing(p, strict=False):
    """what this PC lacks for a machine, in plain words; strict: what cannot be seen is missing too"""
    r = []
    if read("/sys/kernel/realtime") != "1" and not re.search("PREEMPT[ _]RT", os.uname().version, re.I):    # not every kernel has the file; LinuxCNC looks at the name
        r.append("no realtime kernel")
    if not read("/sys/devices/system/cpu/isolated"):
        r.append("no isolated processors")
    low = [n for n in NAMES if n in p and not realtime(p[n], not strict)]
    if "rtapi_app" in p:
        try:                            # the realtime threads of LinuxCNC have names: rtapi_app:T#0, T#1, ...
            cycles = [int(t) for t in os.listdir("/proc/%d/task" % p["rtapi_app"])
                      if read("/proc/%d/task/%s/comm" % (p["rtapi_app"], t)).startswith("rtapi_app:T#")]
        except OSError:
            cycles = []
        if not all(realtime(t, not strict) for t in cycles) if cycles else strict:
            low.append("the servo cycle")
    elif strict:
        low.append("the servo cycle")
    if low:
        r.append("no realtime priority for " + ", ".join(low))
    locked = {n: re.search(r"^VmLck:\s*(\d+) kB", read("/proc/%d/status" % p[n]), re.M) for n in NAMES if n in p}
    loose = [n for n, m in locked.items() if (int(m.group(1)) == 0 if m else strict)]
    if loose:
        r.append("memory not locked for " + ", ".join(loose))
    return r


def bars(c, p):
    """what keeps the pin machine-ok false, in plain words"""
    r = missing(p, True)
    if not all(n in p for n in NAMES):    # not c["ready"]: a component gives its method ready() under that name
        r.insert(0, "planner and checker do not run")
    if c["setup"] == 3:
        r.append("in this setup broken rules are only reported")
    alone = set()                       # the isolated cores; two threads of one core count once
    for part in filter(None, read("/sys/devices/system/cpu/isolated").split(",")):
        a, _, b = part.partition("-")
        for cpu in range(int(a), int(b or a) + 1):
            alone.add(read("/sys/devices/system/cpu/cpu%d/topology/thread_siblings_list" % cpu) or str(cpu))
    if len(alone) == 1:
        r.append("only one isolated core: the servo cycle needs one for itself, the planner another one")
    cores = len(set(filter(None, (read("/sys/devices/system/cpu/%s/topology/thread_siblings_list" % n) for n in os.listdir("/sys/devices/system/cpu")))))
    if cores < 4:
        r.append("%d processor cores: with real drives tp3 needs 4" % cores)
    return r


def card():
    """the driver for real hardware that is loaded, by its pins, or nothing"""
    return next((m.group(1) for m in (CARDS.match(p["NAME"]) for p in hal.get_info_pins()) if m), "")


def lock():
    """machine-ok onto LinuxCNC's own input motion.enable: while it is false the machine cannot be switched on. False: the machine file uses that input itself"""
    chain = next((s["NAME"] for s in hal.get_info_signals() if s["DRIVER"] == "tp3.machine-ok"), None)
    if not chain:
        hal.new_sig("tp3-lock", hal.Type.BOOL)
    if hal.connect("motion.enable", chain or "tp3-lock"):       # true is an error: it is linked already
        return False
    return bool(chain) or not hal.connect("tp3.machine-ok", "tp3-lock")


def offer(barred, driver):
    """a window of its own beside LinuxCNC's: what is missing, and the script that prepares the PC"""
    import tkinter
    script, terminal = shutil.which("tp3-machine-setup"), shutil.which("x-terminal-emulator")
    text = "%sThis PC is not ready for real drives with tp3, so the machine must stay off. Missing:\n\n%s\n\n" % (
        "A driver for real drives is loaded (%s). " % driver if driver else "", "\n".join("  - " + b for b in barred))
    few = any("processor cores" in b for b in barred)
    if few:
        text += "No setting can replace processor cores. LinuxCNC's own planner can drive this machine: take the lines of tp3 out of the INI file."
    else:
        text += "The script tp3-machine-setup can prepare it. It shows its plan first, changes something only after you have typed yes, and can take it back. Then the PC has to be restarted."
    text += "\n\nA simulation, without the driver, runs as before. The card is there for something else than drives: [TP3]LOCK = 0 in the INI file takes this lock away."
    w = tkinter.Tk()
    w.title("tp3: this PC is not ready for real drives")
    tkinter.Label(w, text=text, justify="left", wraplength=580, padx=20, pady=14).pack()
    row = tkinter.Frame(w, pady=10)
    row.pack()

    def go():
        subprocess.Popen([terminal, "-e", "bash", script, "--offer"], start_new_session=True)
        w.destroy()
    if script and terminal and not few:
        tkinter.Button(row, text="Prepare this PC ...", command=go).pack(side="left", padx=8)
    tkinter.Button(row, text="Close", command=w.destroy).pack(side="left", padx=8)
    try:
        w.mainloop()
    except KeyboardInterrupt:           # LinuxCNC is being closed
        pass


def tell(text):
    """on the terminal and in the window"""
    say("WARNING: " + text)
    try:
        c = linuxcnc.command()
        c.text_msg(text[:250])
        c.wait_complete(1)
    except Exception:
        pass


def plain(line):
    """a refusal in words, every other message as it is"""
    if not line.startswith("tp3chk: why rec"):
        return line
    m = REFUSAL.match(line)
    if not m:
        return "the checker refuses motion, see the list below"
    what = next((w for k, w in WORDS if k in m.group(2)), None)
    if not what:
        return "the checker refuses motion: rule %s: %s, %s (%s)" % (m.group(2), m.group(3), m.group(4), m.group(1))
    return "the checker refuses motion: %s: found %s, allowed %s (%s)" % (what, m.group(3), m.group(4), m.group(1))


class Session:
    """the messages of planner and checker, as they come"""

    def __init__(self, path):
        self.path, self.at, self.rest, self.mark = path, 0, b"", b""
        # Line 1 of the file says when the checker began it: "session <ms since the PC was started> <boot id>". The checker is
        # started behind this helper: an older line, another boot id or none is a file of the run before, which is not read
        with open("/proc/self/stat") as f:
            self.since = int(f.read().rpartition(")")[2].split()[19]) * 1000 // os.sysconf("SC_CLK_TCK")
        with open("/proc/sys/kernel/random/boot_id", "rb") as f:
            self.boot = f.read().strip()

    def lines(self):
        try:
            with open(self.path, "rb") as f:
                mark = f.readline(128)
                w = mark.split()
                if not (mark.endswith(b"\n") and len(w) == 3 and w[0] == b"session" and w[1].isdigit() and int(w[1]) >= self.since and w[2] == self.boot):
                    return []
                if mark != self.mark:
                    self.mark, self.at, self.rest = mark, len(mark), b""    # begun anew
                f.seek(self.at)
                t = f.read(1 << 22)
        except OSError:
            return []
        self.at += len(t)
        t = self.rest + t
        k = t.rfind(b"\n") + 1
        self.rest = t[k:]
        return t[:k].decode(errors="replace").splitlines()


class Program:
    """the log of one NC program"""

    MOST = 5                            # of one kind of message in a row; the list at the end has them all

    def __init__(self, s, name, count, setup, lacks, where, first):
        self.t0, self.raw = time.time(), []
        self.reports = self.refusals = 0
        self.least = None
        self.guests = 0
        self.kind, self.many = None, 0
        self.first = first = dict(first)        # the counts before it started: a program can be refused at once
        first["aborts"] = value("tp3mod.aborts")  # but every change of the mode counts as an operator's stop, also the one to automatic just before the start
        self.over, self.stopped, self.off = 0.0, False, False
        self.last = dict(first)         # kept, for LinuxCNC may be gone when the log is closed
        self.seen = (s.feedrate, s.rapidrate, s.paused)
        self.slide, self.was, self.slid = None, s.feedrate, 0.0     # the feed slider: a value that waits for its line; the one of the last line, and when that was
        # Which program is it? At rest LinuxCNC names the opened one, while a move runs the file of that move, which can be a subprogram's. A script can open and
        # start a program between two looks: then the name is here still the one before, and ends() finds the right one. LinuxCNC counts its commands: when only the
        # start itself came since the last look at rest, nothing else can have been opened
        self.file, self.line = "", 0    # the move that runs
        self.moved = {}                 # file: its last and its highest line with a move that ran, and how often it was seen
        self.serial, self.sure, self.right = 0, s.echo_serial_number - count == 1, ""
        self.base = os.path.join(folder(), time.strftime("%Y-%m-%d_%H-%M-%S_"))
        self.begin(name or s.file, "\n".join([
            "started      %s" % time.strftime("%Y-%m-%d %H:%M:%S %Z"),
            "LinuxCNC     %s, machine file %s" % (linuxcnc.version, os.environ["INI_FILE_NAME"]),
            "machine      %s, unit %s, kinematics %s, servo period %s ns, Task cycle %s s" % (
                ini.find("EMC", "MACHINE") or "-", "mm" if abs(s.linear_units - 1.0) < 1e-6 else "inch", ini.find("KINS", "KINEMATICS") or "-",
                ini.find("EMCMOT", "SERVO_PERIOD") or "-", ini.find("TASK", "CYCLE_TIME") or "-"),
            "setup        %d (%s)" % (setup, SETUPS[setup]),
            "processors   %s" % where,
            "this PC      %s" % ("was not looked at yet" if lacks is None else "lacks for a machine: " + ", ".join(lacks) if lacks else "has what a machine needs of it"),
            "sliders      feed %.0f %%, rapid %.0f %%" % (100 * s.feedrate, 100 * s.rapidrate),
            "", ""]))

    def begin(self, name, text):
        """the file: the program in its first line, then the text"""
        self.name, self.motion, self.probes = name, 0, False
        try:
            with open(name, "rb") as f:
                code = f.read()
            about = "%d bytes, sha256 %s" % (len(code), hashlib.sha256(code).hexdigest()[:16])
            code = code.decode(errors="replace").splitlines()
            code = [re.sub(r"\(.*?\)|;.*", "", l) for l in code]
            self.motion = max([k + 1 for k, l in enumerate(code) if MOTION.search(l)] or [0])
            self.probes = any(re.search(r"(?i)G\s*38", l) for l in code)
            about = "%d lines, %s" % (len(code), about)
        except OSError:
            about = "could not be read"
        base = self.base + (re.sub(r"[^\w.-]+", "_", os.path.basename(name))[:100] or "program")
        self.path, n = base + ".txt", 1
        while os.path.exists(self.path):
            n += 1
            self.path = "%s_%d.txt" % (base, n)
        os.makedirs(folder(), exist_ok=True)
        self.f = open(self.path, "w")
        self.f.write("NC program   %s (%s)\n%s" % (name, about, text))
        self.f.flush()

    def write(self, text):
        self.f.write(text + "\n")
        self.f.flush()

    def event(self, text, kind=None):
        self.many = self.many + 1 if kind and kind == self.kind else 1
        self.kind = kind
        if self.many <= self.MOST:
            where = "%-7d" % self.line if self.file in ("", self.name) else "%d of %s " % (self.line, os.path.basename(self.file))
            self.write("%9.2f s  line %s %s" % (time.time() - self.t0, where, text))
        elif self.many == self.MOST + 1:
            self.write("%28s... more of these: see the list below" % "")

    def look(self, s, lines, reserve):
        if s.interp_state != linuxcnc.INTERP_IDLE:
            self.serial = s.echo_serial_number
            if s.motion_type:           # a move runs: the status names its file and line
                self.file = s.file
        if self.file and s.motion_line:                     # at rest again this is still the line of the last move
            self.line = s.motion_line
            top, n = self.moved.get(self.file, (0, 0, 0))[1:]
            self.moved[self.file] = (self.line, max(self.line, top), n + (s.motion_type != 0))
        if reserve >= 0 and time.time() - self.t0 > 0.6 and (self.least is None or reserve < self.least):    # the pin looks back half a second
            self.least = reserve
        now = (s.feedrate, s.rapidrate, s.paused)
        if now[0] != self.seen[0]:
            self.slide = now[0]
        if self.slide is not None and (self.slide == 0 or self.was == 0 or time.time() - self.slid >= 0.5):     # dragged: a line every half second; 0 and the first value behind it always
            self.event("feed %.0f %%" % (100 * self.slide))
            self.slide, self.was, self.slid = None, self.slide, time.time()
        if now[1] != self.seen[1]:
            self.event("rapid %.0f %%" % (100 * now[1]), "rapid")
        if now[2] != self.seen[2]:
            self.event("pause" if now[2] else "goes on")
        self.seen = now
        # tp3mod.state is 0 while tp3 has nothing to drive: when the axes move all the same, LinuxCNC's own planner drives them
        guest = s.motion_type != 0 and s.current_vel > 0 and value("tp3mod.state") == 0
        self.guests = self.guests + 1 if guest else 0
        if self.guests == 3:            # three looks in a row, 60 ms: not only the moment between two moves
            self.event("LinuxCNC's own planner drives here: G64 R0 to R1, a probe move, a locking axis or a move in joint space", "guest")
        self.hear(lines)
        now = {p: value("tp3mod." + p, v) for p, v in self.last.items()}
        if now["calculated-again"] > self.last["calculated-again"]:
            self.event("a limit was lowered: the axes stopped on the path, what was left was calculated again with the new limit", "again")
        if now["faults"] > self.last["faults"]:
            for _ in range(5):          # the reason comes a cycle later than the count
                why = value("tp3mod.fault-why")
                if why:
                    break
                time.sleep(0.004)
            self.event("FAULT%s: %s. The axes stop on the path" % (" %s" % why if why else "", FAULTS.get(why, "the messages around this line say why")))
        self.last = now

    def hear(self, lines):
        for l in lines:
            self.raw.append("%9.2f  %s" % (time.time() - self.t0, l))
            self.reports += l.startswith("tp3chk: REPORT")
            self.refusals += l.startswith("tp3chk: why rec")
            if not DETAIL.match(l):
                self.event(plain(l), re.sub(r"[\d.]+", "", l)[:40])

    def ends(self, s=None):
        """at the first look after it (none: the next program runs already): how it ended, and which one it was"""
        self.over = time.time()
        stops, now, sure = self.last["aborts"] - self.first["aborts"], None, False
        if s is not None:
            self.off = s.task_state != linuxcnc.STATE_ON
            stops -= s.task_mode != linuxcnc.MODE_AUTO      # a change of the mode in the same moment is not its own
            now, sure = s.file, s.echo_serial_number == self.serial                 # no command since the last look
        self.stopped = stops > 0
        if self.sure or self.name in self.moved or self.name == now:
            self.right = self.name
        elif now and (sure or now in self.moved or not self.moved):
            self.right = now
        else:
            self.right = max(self.moved, key=lambda f: self.moved[f][2], default=self.name)

    def close(self, gone=False):
        if not self.over:
            self.ends()
        if self.right != self.name:
            self.f.close()
            old = self.path
            with open(old) as f:
                f.readline()
                text = f.read()
            self.begin(self.right, text)
            os.remove(old)
        if self.slide is not None:
            self.event("feed %.0f %%" % (100 * self.slide))
        line, top = self.moved.get(self.name, (0, 0, 0))[:2]
        faults, over = [self.last[p] - self.first[p] for p in ("faults", "cycles-over-limit")]
        longest = self.last["cycle-longest-ns"]
        if faults:
            how = "STOPPED on a fault"
        elif self.off:
            how = "the machine was switched off"
        elif gone:
            how = "LinuxCNC was closed while it ran"
        elif self.stopped and self.probes and self.motion and top >= self.motion:
            how = "ended in its last motion (a probe contact counts like a stop)"
        elif self.stopped:
            how = "stopped by the operator, or by LinuxCNC after an error"
        elif self.motion and top >= self.motion:
            how = "ran to its end"
        else:
            how = "ended"               # by M2 further up, by an error in the program, in a subprogram, or by the operator while it stood
        t = self.over - self.t0
        self.write("")
        self.write("RESULT       %s; the last motion was at line %d, the last line with motion in the file is %d" % (how, line, self.motion))
        self.write("time         %.1f s" % t)
        self.write("counted      faults %d, steps refused by the checker %d, reports of the checker %d" % (faults, self.refusals, self.reports))
        if over or self.last["cycle-limit-ns"] > 0:
            self.write("realtime     cycles over the limit while the machine moved %d, the longest %s" % (
                over, "%d ns" % longest if longest > self.first["cycle-longest-ns"] else "not above %d ns, the longest since LinuxCNC's start" % longest))
        self.write("reserve      %s" % ("not seen" if self.least is None else "at least %.0f ms of calculated motion were left when the next came" % self.least))
        self.write("")
        self.write("All messages of planner and checker, with the second at which they were read:")
        for l in self.raw:
            self.f.write(l + "\n")
        self.f.close()
        say("tp3log: %s %s, %.1f s, faults %d, reports %d: %s" % (os.path.basename(self.name), how, t, faults, self.reports, self.path))


def tidy(keep):
    """only logs of this helper, the oldest first"""
    try:
        for n in sorted(filter(OURS.match, os.listdir(folder())))[:-keep]:
            os.remove(os.path.join(folder(), n))
    except OSError:
        pass


def main():
    global end
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    c = hal.component("tp3log", "tp3")
    for name in ("ready", "running", "machine-ok"):
        c.newpin(name, hal.Type.BOOL, hal.HAL_OUT)
    for name in ("setup", "warnings", "reports", "refusals", "faults", "cycles-over-limit"):
        c.newpin(name, hal.Type.SINT, hal.HAL_OUT)
    c.newpin("reserve-ms", hal.Type.REAL, hal.HAL_OUT)
    c["setup"], c["reserve-ms"] = 1, -1.0
    c.ready()

    def allow(ok):
        """machine-ok: down only while the machine is off. In motion it would take the stop on the path away from the drives, at rest one wrong look would be enough"""
        if ok or not value("motion.motion-enabled", 1):
            c["machine-ok"] = ok

    def stands():
        """the machine is off, or nothing moves in it and no program runs: only then the lock may take it off. On and speed are realtime's own pins, for the status is older"""
        try:
            s.poll()
        except linuxcnc.error:
            return False
        return not value("motion.motion-enabled", 1) or s.interp_state == linuxcnc.INTERP_IDLE and not value("motion.current-vel")

    def off():
        try:
            allow(False)
        except Exception:               # the component is gone
            pass
    atexit.register(off)                # also when this helper ends on an error
    logs = (ini.find("TP3", "LOG") or "1").strip() != "0" and os.environ.get("TP3_LOG") != "0"
    try:
        keep = max(1, int(ini.find("TP3", "LOG_KEEP") or 100))
    except ValueError:
        keep = 100
    session, program, s = Session(os.path.join(folder(), SESSION)), None, None
    told, lacks, p, k = False, None, {}, 0
    barred, seen = [], None             # what was told last about machine-ok; what the last look found
    locks, held, state, window = (ini.find("TP3", "LOCK") or "1").strip() != "0", "", None, None      # the lock is wanted; the driver it holds for; the machine at the last look; the offer
    due = False                         # the lock has to be looked at
    on, name, count, waits = None, "", 0, False     # when the machine was switched on; the opened program and LinuxCNC's count of commands at the last look at rest; the end of the program is read
    before = {n: 0 for n in COUNTS}     # the counts while no program ran
    had, ended = {}, set()              # planner and checker as they were seen running; the ones that are gone, and said
    faulted = 0                         # the count of faults at the last look

    def setup():
        line = read("/proc/%d/cmdline" % p.get("tp3chk", 0))
        if line:                        # without the checker the setup stays as it was
            c["setup"] = 3 if "\0--dev\0" in line + "\0" else 2 if value("tp3mod.cycle-limit-stops") else 1
        return c["setup"]

    def news():
        """what planner and checker have said since the last look: counted, and shown when it is for the user"""
        new = session.lines() if logs else []
        for l in new:
            # Into the window too, once in a session each. Most old
            # machine files have no PLANNER_TYPE and no jerk limit: they
            # hear of that on the terminal and in the log only
            if (l.startswith(("tp3: this PC is slow ", "tp3: the jerk limits of "))
                    or l.startswith("tp3: this machine file has no jerk limit")
                    and (ini.find("TRAJ", "PLANNER_TYPE") or "").split()[:1] == ["1"]):
                tell(l)
            elif not l.startswith("terminal: ") and not DETAIL.match(l) and not FIGURES.match(l):
                say(plain(l))
            c["reports"] += l.startswith("tp3chk: REPORT")
            c["refusals"] += l.startswith("tp3chk: why rec")
        return new

    while not end:
        # behind the end of a program closer: a script can open and start the next one at once, but LinuxCNC's Python interface waits 10 ms after each command
        time.sleep(0.005 if program is not None and program.over else 0.02)
        if k % 100 == 0:                 # every two seconds
            p = processes()
            had.update((n, p[n]) for n in NAMES if n in p)
            both = all(n in p for n in NAMES)
            c["ready"] = both           # never read again: a component gives its method ready() under that name
            setup()
            found = bars(c, p)
            allow(not found)
            if both:
                lacks = missing(p)
            steady, seen = found == seen, found         # the same in two looks: not only planner and checker still starting
        if k % 25 == 0 and not all(read("/proc/%d/comm" % p.get(n, 0)) == n for n in NAMES):
            allow(False)                # planner or checker has ended: told to the chain within half a second
        if k % 25 == 0:
            for n in set(had) - ended:
                if read("/proc/%d/stat" % had[n]).rpartition(")")[2].split()[:1] in ([], ["Z"]):
                    ended.add(n)
                    if any(read("/proc/%s/comm" % q) == "milltask" for q in os.listdir("/proc") if q.isdigit()):    # not while LinuxCNC is being closed: it ends Task first
                        tell(GONE % n)
        k += 1
        lines = news()
        now = {n: value("tp3mod." + n) for n in COUNTS}
        c["faults"] = now["faults"]
        c["cycles-over-limit"] = now["cycles-over-limit"]
        c["reserve-ms"] = value("tp3planner.reserve-ms", -1.0)
        try:
            if s is None:
                s = linuxcnc.stat()
            s.poll()
        except linuxcnc.error:
            continue                    # LinuxCNC itself is not up yet
        was, state = state, s.task_state
        due |= state == linuxcnc.STATE_ESTOP_RESET != was       # F1, or the machine went off: F2 comes next. Not earlier: LinuxCNC reads the HAL files of the machine and of its window behind the start of Task
        due |= state == linuxcnc.STATE_ON and was not in (state, linuxcnc.STATE_ESTOP_RESET)        # F2 was faster than this look
        if due and stands():
            p = processes()
            seen = bars(c, p)
            driver = held or (card() if locks else "")
            if stands():                # again: the lines above take some hundredths of a second
                due = False
                if driver:
                    c["machine-ok"] = not seen                  # F2 was faster: off again
                else:
                    allow(not seen)
                if driver and not held:                         # behind the value, for the pin brings it along
                    held = driver
                    if not lock():
                        tell("tp3: a driver for real drives is loaded (%s), but the machine file uses motion.enable itself, so tp3 cannot keep the machine off on a PC that is not ready. Please put the pin tp3.machine-ok into its chain" % held)
                steady, barred = True, []                       # said again
        if steady and seen != barred and hal.pin_has_writer("tp3.machine-ok"):
            barred = seen
            if barred:
                tell("tp3: the machine must stay off: " + "; ".join(barred))
            few = any("processor cores" in b for b in barred)
            if few or any(b.startswith(CURABLE) for b in barred):
                script = shutil.which("tp3-machine-setup")
                if script and not few:
                    tell("tp3: to prepare this PC close LinuxCNC, then type in a terminal: bash \"%s\" --offer" % script)
                if window is None and os.environ.get("DISPLAY"):
                    window = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--offer", held] + barred)
        if s.interp_state == linuxcnc.INTERP_IDLE:
            name, count = s.file, s.echo_serial_number
        if on is None and s.task_state == linuxcnc.STATE_ON:
            on = time.time()
        if not told and on is not None and time.time() - on > 1.0:          # not in the same moment as the window's own commands
            told = True
            lacks = missing(p)
            c["warnings"] = len(lacks)
            text = ["tp3 is a test release, tried on simulated axes only. Do not connect it to a machine"]
            if lacks:
                text.append("tp3: good enough for a simulation, not for a machine: " + "; ".join(lacks))
            for t in text:
                tell(t)
        auto = s.task_mode == linuxcnc.MODE_AUTO
        runs = auto and s.interp_state != linuxcnc.INTERP_IDLE
        if runs and not c["running"] or now["faults"] > faulted and not (runs or c["running"]):
            for n in ended:             # a program that is started now waits, or ends, for this reason. It can be over before anyone looks: then the count of faults tells of it
                tell(GONE % n)
        faulted = now["faults"]
        c["running"] = runs
        if not logs:
            continue
        behind, waits = waits, runs and s.interp_state == linuxcnc.INTERP_WAITING
        begins = runs or auto and s.file and now["faults"] > before["faults"]       # or it was refused before anyone could look
        try:
            if program is not None and (program.over and begins or behind and s.interp_state == linuxcnc.INTERP_READING):
                program.close()         # the next one has begun. Behind its last line a program only waits: when it reads, the end of one and the start of the next fell between two looks
                before, program = program.last, None
            if program is None and begins:
                where = "planner %s, checker %s, isolated %s" % (*(cpus(p, n) for n in NAMES), read("/sys/devices/system/cpu/isolated") or "none")
                program = Program(s, name or s.file, count, setup(), lacks, where, before)
            if program is None:
                before = now
            elif program.over:
                program.hear(lines)     # the last messages
                if time.time() - program.over > 0.2:
                    program.close()
                    program = None
                    tidy(keep)
            else:
                program.look(s, lines, c["reserve-ms"])
                if not runs:
                    program.ends(s)
                    before = program.last                   # what is counted now belongs to the next one
        except OSError as x:
            say("tp3log: no more logs: %s" % x)
            logs, program = False, None
    off()
    if window is not None and window.poll() is None:
        window.terminate()
    if program is not None:
        try:
            program.close(not program.over)
        except OSError as x:
            say("tp3log: the last log is not complete: %s" % x)
    c.exit()


if sys.argv[1:2] == ["--offer"]:
    offer(sys.argv[3:], sys.argv[2])
else:
    main()
