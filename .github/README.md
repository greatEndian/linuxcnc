# LinuxCNC with tp3

This is [LinuxCNC](https://github.com/LinuxCNC/linuxcnc) with one large addition: **tp3**, a trajectory planner with limited jerk.
An ordinary process works out the motion before the axes need it. A second process checks every step. The realtime part only plays what has passed.

It stands on the work of others. LinuxCNC comes from its many authors. Parts of the geometry, the roundings, the limit projection and the spindle follower come from **tpnext by [Luca Toniolo](https://github.com/grandixximo/linuxcnc)**, and `G64 E` is based on his work too.

> **Simulation only.** tp3 has never moved a real machine. Do not connect it to one. This is a test version, and we want to hear what goes wrong.

[Build and start](../MANIFEST-tp3.md#build-and-start) | [Which setting does what](#which-setting-does-what) | [All words in detail](../MANIFEST-tp3.md) | [Known issues](../KNOWN-ISSUES-tp3.md)

## What it does for you

| You want | You get | Word |
|---|---|---|
| smooth starts and stops | limited jerk on all nine axes, X Y Z A B C U V W | `MAX_JERK` |
| fast corners that stay accurate | rounding by tolerance or by distance | `G64 P`, `G64.1` |
| CAM programs with thousands of short lines | one smooth curve through them, inside the tolerance | works by itself |
| each axis used up to its own limit | speed worked out axis by axis along the real path | works by itself |
| a stop that is always ready | a complete stop stored behind every step | works by itself |
| a second opinion | a separate checker for every step and every stop | works by itself |
| threads and rigid taps | limited jerk up to the spindle speed, several starts | `G33`, `G76`, `G33.1` |
| four and five axes | a tolerance of its own for the turning axes, slow motion close to a pole | `G64 E`, `POLE` |
| to see what happened | one log for every program, a report packed by one command | `tp3-report` |
| LinuxCNC's own planner for one part | the program chooses, line by line | `G64 R` |

## Corners: which word does what

| Word | What happens at a corner | Good for |
|---|---|---|
| `G61.1` | the axes stop at the end of every line | sharp edges |
| `G61` | they stop where the direction changes and run on where the path goes straight on | the exact path |
| `G64 P0.02` | the corner is rounded and stays within 0.02 of the path | milling, the usual choice |
| `G64 P0.02 E0.1` | the same, and A B C stay within 0.1 degree | four and five axes |
| `G64 P0.05 Q0.005` | the same as `P0.05`, but points of the program are left out only within 0.005 | CAM programs whose points count |
| `G64.1 P2` | the rounding begins at most 2 before the corner, whatever the tolerance is | roughing, handling |
| `G64.1 P2 Q5` | the same, and 5 between two rapid moves | short ways in the air |
| `G64` | no tolerance, unless the INI file sets a default: a rounding may take up to half of a line | only where nothing is in the way |

All lengths are in the units of the program, mm or inch. LinuxCNC itself leaves out points that lie within `P` of one straight line, for every planner and before the corners are rounded: such a point can be up to twice `P` away from the path. A small `Q` keeps the points.

The same corner with different words, and what a larger tolerance saves:

![One corner with G61, G64 P0.02, G64 P0.1, G64 P0.5, G64.1 P2 and G64](tp3/corner-words.png)

![Time that one corner costs with G64 P0.02 and G64 P0.1](tp3/corner-time.png)

**The shape of a rounding** is chosen in the INI file with `[TP3]BLEND_SHAPE`. The default is the smoothest one:

| Shape | Curve | Length |
|---|---|---|
| `q7f` (default) | degree 7: no step in the jerk where the rounding begins and ends | chosen for each corner, the fastest wins |
| `h7` | degree 7 | fixed |
| `q5f` | degree 5: no step in the acceleration | chosen for each corner |
| `h5` | degree 5 | fixed |

Where an arc or a thread meets the corner, the curve always has degree 5.

**Many short lines** in X, Y and Z become one curve that stays inside the tolerance on both sides. `[TP3]SHORT_LINES = 0` rounds every corner on its own instead.

**A line that runs into an arc** has no corner, but the curvature jumps there. `[TP3]TANGENT_TOLERANCE` allows these places a tolerance of their own.

## Which setting does what

Every axis has three limits: `MAX_VELOCITY`, `MAX_ACCELERATION` and `MAX_JERK`. The tolerance comes from the program (`G64 P`). In short: **the tolerance comes from the part, the jerk from the machine, and the acceleration only has to be as high as the short ways can use.**

The graphs show 196 setups of six programs, measured with tp3 on a simulated machine. The vibration is calculated from the motion, for a machine with one frequency of its own; no real machine was measured.

### Jerk: the switch between fast and calm

The jerk says how fast the acceleration may change. The vibration grows in step with it, and the time saved gets smaller and smaller:

![Machining time and vibration for different jerk limits](tp3/jerk.png)

### Which jerk fits a machine

A start value: **jerk = frequency³ × vibration ÷ 25**, with the lowest frequency at which your machine swings, in Hz, and the vibration you accept, in µm.

| The machine swings at | Finishing, 2 µm | Semi-finishing, 10 µm | Roughing, 25 µm |
|---|---|---|---|
| 25 Hz | 1,250 mm/s³ | 6,250 mm/s³ | 15,625 mm/s³ |
| 50 Hz | 10,000 mm/s³ | 50,000 mm/s³ | 125,000 mm/s³ |
| 100 Hz | 80,000 mm/s³ | 400,000 mm/s³ | 1,000,000 mm/s³ |

![Which jerk fits a machine, by its frequency and the vibration it may have](tp3/which-jerk.png)

The hint that stood here before update 4, acceleration × frequency, gives far too much jerk for a machine that swings slowly.

### Acceleration: only as much as the jerk can use

![Machining time and vibration for different acceleration limits](tp3/acceleration.png)

### Tolerance: the first 0.02 mm save most

With short lines a larger tolerance saves the most time up to about 0.02 mm. In both CAM programs the vibration at 50 Hz fell as well, by 35 and 43 % between 0.002 and 0.02 mm; above that it changed less. At sharp corners a tolerance below about 0.01 mm is slower than an exact stop (`G61`).

![Machining time and distance from the path for different tolerances](tp3/tolerance.png)

### Jerk and tolerance together

![Time and vibration of one program for six jerk limits and five tolerances](tp3/jerk-and-tolerance.png)

### Three setups, as an example

![Roughing, semi-finishing and finishing with one program: time, distance from the path, vibration](tp3/three-setups.png)

### Every axis up to its own limit

With `[TP3]AXIS_LIMITS = 1` (the default) every axis is used up to its own limit along the real path, not one common limit for all. It needs a machine without kinematics and a processor with AVX2 and FMA, which most PCs have since 2013:

![Extra machining time without limits axis by axis](tp3/axis-limits.png)

## While a program runs

- **Feed, rapid and velocity sliders, `M52`:** they act inside the line that is running, without a stop. When you drag a slider, the newest value counts and the last one is never lost (`[TP3]OVERRIDE_PERIOD`).
- **Pause, feed hold, 0 % and Stop:** the axes begin to stop within 26 ms (27 ms at a few servo periods), with limited jerk, and stay on the path.
- **A limit is lowered** (HAL pins `ini.*`, for example by a PLC): the axes stop on the path, what is left is calculated again with the new limit, and the program goes on by itself, in our tests mostly after about 0.1 s. A thread or a rigid tap that runs is finished first.
- **Outputs in step with the motion:** `M62`, `M63` and `M67`.
- **After an error:** the next program starts, LinuxCNC need not be closed. The few exceptions are in the [known issues](../KNOWN-ISSUES-tp3.md).

How much a higher feed brings depends on the path:

![Time at 50 % and at 200 % feed for six programs](tp3/feed.png)

Behind every step a complete stop is stored:

![Behind every step a complete stop is stored](tp3/stored-stop.png)

## Threads, taps and arcs

| Word | What it does |
|---|---|
| `G33`, `G76` | threads that follow the spindle; `D` sets the start angle, for threads with several starts |
| `G33.1` | rigid tapping |
| `G95` | feed per revolution |
| `M54 P1`, `P2`, `P0` | with cutter compensation the feed on arcs is that of the cutting edge: on all arcs, on inside arcs only, off |

## Four and five axes

- A turning axis can move alone or together with X Y Z. `G64 E` or `[TP3]ANGULAR_TOLERANCE` gives it a tolerance; without one the axes stop where it changes its speed.
- Machines with kinematics keep the limits of every joint. Close to a pole the tool slows down (`[TP3]POLE = creep`), or the move is refused with a message (`refuse`).
- An example with a tilting table is included: `configs/sim/axis/vismach/5axis/table-rotary-tilting/xyzac-trt-tp3.ini`.

## Which planner drives

| Word in the program | Who drives from here on |
|---|---|
| no `R` | the same planner as before; after the start of LinuxCNC that is tp3 |
| `G64 R0` | LinuxCNC's own planner without a jerk limit |
| `G64 R0.1` to `R1` | LinuxCNC's own S-curve planner, with this part of its corner speed |
| `G64 R3` | tp3 again |

At a change between the two the axes stand for a moment. Probing, locking turning axes and moves in joint space are always driven by LinuxCNC's own planner. It does not know `G64.1` and stops at such corners.

## What watches over it

| HAL file | What happens when a rule is broken |
|---|---|
| `tp3.hal` (default) | the program ends with the stop that is stored |
| `tp3-rt-limit.hal` | the same, also when a realtime cycle takes longer than you allow (`[TP3]CYCLE_LIMIT`) |
| `tp3-development.hal` | it is only reported and the program goes on; a stop that is not complete still ends it |

- `tp3log` writes one log for every program into `linuxcnc/tp3-logs` in your home folder. `tp3-report` packs log, machine file and program into one ZIP file. Nothing is sent.
- The pins `tp3.*` show the state in HAL: ready, running, warnings, refusals, faults and the reserve in milliseconds.
- With a driver for real hardware loaded, the machine stays off as long as the PC is not ready for it (`[TP3]LOCK`).

## The PC

- Debian 12 or 13 on a 64 bit PC with four processor cores or more. `scripts/tp3-install` installs the packages that the build needs and builds LinuxCNC in one folder.
- Servo periods from 62.5 µs to 2 ms, see the table below.
- On a slow PC the planner takes less computing time by itself. A dense program then lasts a little longer. With only two processor cores (simulation) 27 programs took 0.4 % longer on average, 8 % in the worst case, and the motion is less smooth.
- `scripts/tp3-machine-setup` prepares a PC for realtime. It shows its plan first and can take everything back. `scripts/tp3-machine-check` says what is missing.
- `[TASK]LINES_PER_COMMAND`: up to eight lines of a program go to the motion part at once, so dense programs do not wait for the next line.

**Servo periods that were tested**

| Servo period | LinuxCNC on the real clock | Simulator |
|---|---|---|
| 62.5 µs | one servo cycle missed in 111 s: only to try it out | to the end |
| 100, 125 and 250 µs | clean | to the end |
| 150, 200, 300, 333.333, 400, 500, 600, 750 and 800 µs | not driven | to the end |
| 1 ms | clean | to the end |
| 1.05, 1.25, 1.5 and 1.75 ms | not driven | to the end |
| 2 ms | clean | to the end |

*Clean:* two programs, 111 s of motion, no fault, no step refused, no servo cycle missed.
*To the end:* five programs of [`nc_files/tp3`](../nc_files/tp3/README.md) each, and no step refused.
A program takes nearly the same time at every period. Only very short lines (`fine-spiral.ngc`, 0.1 mm) take 2 % less time below 0.5 ms, and 4 to 9 % more from 1.75 ms up.

## Try it

```
wget https://raw.githubusercontent.com/greatEndian/linuxcnc/tp3-test/scripts/tp3-install
bash tp3-install
cd ~/linuxcnc-tp3
. scripts/rip-environment
linuxcnc configs/sim/axis/axis_mm_tp3.ini
```

Your own simulated machine needs three lines in its INI file:

```
[TRAJ]
TPMOD = tp3mod
PLANNER_TYPE = 1

[HAL]
HALFILE = tp3.hal
```

Something went wrong? Run `scripts/tp3-report`, look into the file, and send it with a few words to the [LinuxCNC forum](https://forum.linuxcnc.org) or as an [issue](https://github.com/greatEndian/linuxcnc/issues) here.

## What it does not do yet

Limits axis by axis do not work with kinematics, with `G95` and in threads. There is no running backwards along the path and no change of the kinematics inside a running program. ARM, 32 bit and RTAI build LinuxCNC without tp3. The whole list with ways around it: [known issues](../KNOWN-ISSUES-tp3.md).

## Licence

GNU General Public License, version 2, as LinuxCNC. There is no warranty. The README of LinuxCNC itself is [here](../README.md).
