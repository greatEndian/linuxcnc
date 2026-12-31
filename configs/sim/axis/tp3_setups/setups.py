#!/usr/bin/env python3
"""setups: a read-only page in the AXIS window: what each setup of [DYNAMICS] does.
INI  [DISPLAY] EMBED_TAB_NAME = Setups
     EMBED_TAB_COMMAND = python3 /path/setups.py {XID} [TABLE JOB [TOLERANCE [OVERRIDE]]]
     [DYNAMICS] NATURAL_FREQUENCY_HZ = 50, and MODE_1 to MODE_9 as the part "dynamics" reads them
It reads the pins dynamics.active and dynamics.waits and writes no pin."""
import csv, math, os, signal, sys, time
import tkinter as tk
from tkinter import font as tkfont
import hal, linuxcnc

INK, GREY, LINE, BLUE, ORANGE, WARN = "#191919", "#666666", "#cccccc", "#257de0", "#f47230", "#fbb315"
UNITS = {"mm": 1.0, "metric": 1.0, "1": 1.0, "1.0": 1.0, "in": 25.4, "inch": 25.4, "imperial": 25.4}
NOTE = ("The estimates come from simulated axes with one natural frequency, 3% damping and no cutting force, "
        "so actual vibration and workpiece accuracy can differ.")

def read_ini():
    """the rows, the heading, and one sentence for every thing that is missing"""
    ini = linuxcnc.ini(os.environ["INI_FILE_NAME"])

    def number(section, key):
        try:
            v = float(ini.find(section, key))
        except (TypeError, ValueError):
            return None
        return v if 0 < v < 1e9 else None
    coords = (ini.find("TRAJ", "COORDINATES") or "").lower()
    axis = next((a for a in "xyzuvw" if a in coords), "x").upper()
    unit = UNITS.get((ini.find("TRAJ", "LINEAR_UNITS") or "").lower())
    accel, jerk = number("AXIS_" + axis, "MAX_ACCELERATION"), number("AXIS_" + axis, "MAX_JERK")
    freq, word = number("DYNAMICS", "NATURAL_FREQUENCY_HZ"), ini.find("DYNAMICS", "NATURAL_FREQUENCY_HZ")
    faults, modes = [], [(0, 1.0, 1.0, "machine file")]
    lines = [(n, ini.find("DYNAMICS", "MODE_%d" % n)) for n in range(1, 10)]
    for n, line in ((n, line) for n, line in lines if line is not None):
        words = line.split()
        try:
            a, j = float(words[0]) / 100, float(words[1]) / 100
        except (ValueError, IndexError):
            a = j = 0
        if 0.01 <= a <= 1 and 0.01 <= j <= 1:
            modes.append((n, a, j, " ".join(words[2:]) or "mode %d" % n))
        else:
            why = ("has no second number (the jerk in per cent)" if len(words) < 2
                   else "is not two numbers from 1 to 100 (acceleration and jerk in per cent)")
            faults.append("[DYNAMICS] MODE_%d = %s %s, so this setup is not shown." % (n, line, why))
    if word is None and all(line is None for _, line in lines):
        faults.append("The INI file has no section [DYNAMICS] with MODE_1 to MODE_9 and NATURAL_FREQUENCY_HZ, "
                      "so only the machine's own limits are shown, without estimates.")
    elif freq is None:
        faults.append(("The INI file has no [DYNAMICS] NATURAL_FREQUENCY_HZ" if word is None else
                       "[DYNAMICS] NATURAL_FREQUENCY_HZ = %s is not a number above 0" % word)
                      + ", so bend and vibration cannot be estimated.")
    if unit is None:
        faults.append("[TRAJ] LINEAR_UNITS is missing or is not mm or inch, so no estimate is possible.")
    for v, key, lost in ((accel, "MAX_ACCELERATION", "bend"), (jerk, "MAX_JERK", "vibration")):
        if v is None:
            faults.append("[AXIS_%s] has no %s, so %s cannot be estimated." % (axis, key, lost))
    w, rows = 2 * math.pi * freq if freq else None, []
    for n, pa, pj, name in modes:
        a = accel * pa * unit if accel and unit else None           # mm/s2
        j = max(1.0, jerk * pj) * unit if jerk and unit else None   # mm/s3, lowest value as in "dynamics"
        rows.append({"n": n, "name": name, "pct": "acc %g %%, jerk %g %%" % (100 * pa, 100 * pj), "a": a, "j": j,
                     "bend": 1000 * a / w ** 2 if a and w else None,
                     "vib": 6200 * j / w ** 3 if j and w else None, "time": None, "path": None})
    shown = ["%g" % round(v, 3) if v else "?" for v in (freq, accel and unit and accel * unit, jerk and unit and jerk * unit)]
    head = "axis %s, %s Hz, machine: %s mm/s², %s mm/s³" % (axis, *shown)
    return rows, head, faults

def read_table(rows, faults, path, job, tolerance, override):
    """time and path deviation from a table of runs: same job, limits, tolerance and override"""
    try:
        with open(path, newline="") as f:
            table = [(r["program"], float(r["acceleration"]), float(r["jerk"]), r["tolerance"].partition("P")[2],
                      float(r["override"]), float(r["time_s"]), float(r["path_max_um"]))
                     for r in csv.DictReader(f, delimiter="\t")]
        tol, ovr = float(tolerance), float(override)
        for row in (r for r in rows if r["a"] and r["j"]):
            for program, a, j, p, o, seconds, um in table:
                if (program == job and o == ovr and p and float(p) == tol
                        and math.isclose(a, row["a"], rel_tol=1e-3) and math.isclose(j, row["j"], rel_tol=1e-3)):
                    row["time"], row["path"] = seconds, um
                    break
    except (OSError, KeyError, ValueError, TypeError, AttributeError) as e:
        faults.append("The table %s cannot be read (%s): time and path say run needed." % (path, type(e).__name__))

class Page:
    def __init__(self, root, args):
        self.rows, head, self.faults = read_ini()
        job = "no result table named"
        if len(args) >= 2:
            table, name, tol, ovr = args[:4] + ["0.02", "100"][len(args[2:4]):]
            read_table(self.rows, self.faults, table, name, tol, ovr)
            job = "job %s, G64 P%s, override %s %%" % (name, tol, ovr)
        self.head = job + "   |   " + head
        self.root, self.comp, self.state = root, None, None
        self.canvas = tk.Canvas(root, width=400, height=300, bg="white", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self.draw())
        self.poll()

    def poll(self):
        try:
            if self.comp is None:       # a part without any pin: it only opens HAL for reading
                self.comp = hal.component("setups-page-%d" % os.getpid())
                self.comp.ready()
            state = hal.get_value("dynamics.active"), hal.get_value("dynamics.waits")
        except Exception:               # HAL or "dynamics" is not there: try again at the next turn
            state = None
        if state != self.state:
            self.state = state
            self.draw()
        self.root.after(200, self.poll)

    def draw(self):
        c, rows = self.canvas, self.rows
        width, height = c.winfo_width(), c.winfo_height()
        if width < 100 or height < 100:
            return
        c.delete("all")
        fs = max(9, min(24, int(min((width - 100) / 48, height / 23))))
        big = tkfont.Font(family="DejaVu Sans", size=-fs, weight="bold")

        def text(x, y, s, f=None, fill=INK, anchor="w", wrap=0):
            item = c.create_text(x, y, text=s, font=f or plain, fill=fill, anchor=anchor, width=wrap)
            return c.bbox(item)[3]
        y = text(8, 6, "Setups:  " + self.head, big, anchor="nw", wrap=width - 16)
        lost = ["Setup status unavailable: the HAL part dynamics is not loaded (no pin dynamics.active)."]
        for s in self.faults + (lost if self.state is None else []):
            y = text(8, y + 4, "⚠ " + s, big, anchor="nw", wrap=width - 16)
        # names and figures as large as the headings (24 px in a 1600 x 820 window) while every setup has room for 3 lines
        rowfs = max(8, min(fs, int((height - y - 5.5 * fs - 8) / len(rows) / 3.6)))
        plain = tkfont.Font(family="DejaVu Sans", size=-rowfs)
        bold = tkfont.Font(family="DejaVu Sans", size=-rowfs, weight="bold")
        first = 28 + max(bold.measure("%d  %s" % (r["n"], r["name"])) for r in rows)    # as wide as the longest name
        first = max(first, 28 + max(plain.measure(r["pct"]) for r in rows), 20 + bold.measure("IN FORCE, change waits"))
        rest = width - 8 - first
        x = [8, first, first + int(rest * .22), first + int(rest * .72), width - 8]
        y += fs
        for i, title in enumerate(("Setup", "Cycle time, s", "Accuracy, µm", "Vibration, µm")):
            text(x[i], y, title, big)
        y += int(1.3 * fs)
        text(x[1], y, "from the table", fill=GREY)
        text(x[3], y, "estimate", fill=GREY)
        key = x[2]
        for label, colour in (("bend est.", BLUE), ("path from the table", ORANGE)):
            self.bar(key, y - rowfs // 2, rowfs, rowfs, colour)
            text(key + rowfs + 4, y, label, fill=GREY)
            key += rowfs + 10 + plain.measure(label)
        y += fs
        rowh = min(8 * rowfs, (height - y - int(2.2 * fs) - 8) / len(rows))
        longest = {k: max([r[k] for r in rows if r[k] is not None], default=0) for k in ("time", "bend", "path", "vib")}
        longest["bend"] = longest["path"] = max(longest["bend"], longest["path"])
        room = {1: x[2] - x[1] - plain.measure("000.0 s  "), 2: x[3] - x[2] - plain.measure("000.0 bend  "),
                3: x[4] - x[3] - plain.measure("0000.0  ")}

        def value(col, key, mid, bh, colour, row, form, missing):
            v = row[key]
            end = x[col]
            if v is not None:
                end += max(2, int(room[col] * v / longest[key])) if longest[key] else 2
                self.bar(x[col], mid - bh // 2, end - x[col], bh, colour)
            text(end + 6, mid, missing if v is None else form % v, fill=GREY if v is None else INK)
        for i, row in enumerate(rows):
            top = y + i * rowh
            mid, step = int(top + rowh / 2), int(1.2 * rowfs)
            bh = max(4, int(min(rowh * .3, 1.4 * rowfs)))
            c.create_line(8, top, width - 8, top, fill=LINE)
            text(x[0] + 4, mid - step, "%d  %s" % (row["n"], row["name"]), bold)
            text(x[0] + 4, mid, row["pct"], fill=GREY)
            if self.state is not None and self.state[0] == row["n"]:
                c.create_rectangle(4, top + 2, width - 4, top + rowh - 2, outline=INK, width=3)
                s = "IN FORCE" + (", change waits" if self.state[1] else "")
                badge = c.create_text(x[0] + 6, mid + step, text=s, font=bold, fill=INK, anchor="w")
                if self.state[1]:
                    c.tag_lower(c.create_rectangle(*c.bbox(badge), fill=WARN, outline=INK), badge)
            value(1, "time", mid, bh, BLUE, row, "%.1f s", "run needed")
            value(2, "bend", mid - bh // 2 - 2, bh, BLUE, row, "%.1f bend", "bend unavailable")
            value(2, "path", mid + bh // 2 + 2, bh, ORANGE, row, "%.1f path", "path: run needed")
            value(3, "vib", mid, bh, BLUE, row, "%.1f", "unavailable")
        for i in (1, 2, 3):
            c.create_line(x[i] - 1, y, x[i] - 1, y + rowh * len(rows), fill=GREY)
        text(8, height - 4, NOTE, tkfont.Font(family="DejaVu Sans", size=-max(9, fs - 6)), GREY, "sw", width - 16)

    def bar(self, x, y, w, h, colour):
        """solid; the orange one light with slanted strokes, so that the two are told apart without colour"""
        hatch = colour == ORANGE
        self.canvas.create_rectangle(x, y, x + w, y + h, fill="white" if hatch else colour, outline=colour)
        for s in range(int(x - h), int(x + w), 6) if hatch else ():
            a, b = max(s, x), min(s + h, x + w)
            if a < b:
                self.canvas.create_line(a, y + h - (a - s), b, y + h - (b - s), fill=colour, width=2)

if __name__ == "__main__":
    xid, root, last = (sys.argv + ["0"])[1], None, time.monotonic() + 20
    while root is None:     # AXIS may not yet have sent its new, empty tab window to the screen: try again
        try:
            root = tk.Tk(use=None if xid == "0" else xid)
        except tk.TclError:
            if time.monotonic() > last:
                raise
            time.sleep(0.1)
    page = Page(root, sys.argv[2:])
    signal.signal(signal.SIGTERM, lambda *_: (page.comp and page.comp.exit(), sys.exit(0)))  # AXIS closes: SIGTERM
    root.mainloop()
