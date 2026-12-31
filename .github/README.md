# LinuxCNC with tp3

This is [LinuxCNC](https://github.com/LinuxCNC/linuxcnc) with one large addition: **tp3**, a trajectory planner with limited jerk.
An ordinary process works out the motion before the axes need it. A second process checks every step. The realtime part only plays what has passed.

It stands on the work of others. LinuxCNC comes from its many authors. Parts of the geometry, the roundings, the limit projection and the spindle follower come from **tpnext by [Luca Toniolo](https://github.com/grandixximo/linuxcnc)**, and `G64 E` is based on his work too.

> **Simulation only.** tp3 has never moved a real machine. Do not connect it to one. This is a test version, and we want to hear what goes wrong.

[Build and start](#try-it) | [What is new](#what-is-new) | [Which setting does what](#which-setting-does-what) | [Lathes](#lathes) | [Servo periods](#the-pc) | [All words in detail](../MANIFEST-tp3.md) | [Known issues](../KNOWN-ISSUES-tp3.md)

## What is new

| Update | What it brought |
|---|---|
| 6 | On a lathe a straight cut with `G95` follows the measured speed of the spindle in every servo cycle, also when it changes suddenly: the largest error of one turn fell from 5 to 0.4 % when the override is moved in one step, and from 14 to 1 % when the drive of the spindle goes off and on (the graph under "Lathes"; in the worst of all tests from 24 to 2 %) |
| 5 | On a lathe the feed per revolution follows the spindle while its speed changes, also with fast spindles, and on rapid moves the spindle gets the speed of the next cut at once. When a limit is lowered while a program runs, the axes stop on the path and the program goes on; only where that is not possible from this place it still ends. 18 servo periods from 100 µs to 2 ms driven on the real clock without a missed cycle |
| 4 | Behind an error the next program starts, LinuxCNC need not be closed. A program that ends in a chain of very short moves reaches its end. The graphs for every setting |
| 3 | `G64 R3` switches back to tp3. On a slow PC the planner takes less computing time by itself. No crawl with an old machine file. At feed 0 a program waits as long as you like |
| 2 | A dragged slider is taken over evenly. Real drives stay off until the PC is ready for them |
| 1 | Dense programs run faster: up to eight lines at once. A dragged feed slider no longer stops the axes |

You have it already? In its folder type `git pull --ff-only`, then `bash scripts/tp3-install "$PWD"`.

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
| a lathe with an even chip | the feed follows the spindle, also while it speeds up or slows down | `G95`, `G96` |
| four and five axes | a tolerance of its own for the turning axes, slow motion close to a pole | `G64 E`, `POLE` |
| drives that answer late | they are told in advance what comes (feedforward) | [`axis_mm_tp3_servo.ini`](../configs/sim/axis/axis_mm_tp3_servo.ini) |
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

With `[TP3]AXIS_LIMITS = 1` (the default) every axis is used up to its own limit along the real path, not one common limit for all. It needs a machine without kinematics and a processor with the instructions AVX2 and FMA (which ones have them: [The PC](#the-pc)):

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
| `G95` | feed per revolution, with the measured speed of the spindle: see [Lathes](#lathes) |
| `M54 P1`, `P2`, `P0` | with cutter compensation the feed on arcs is that of the cutting edge: on all arcs, on inside arcs only, off |

## Lathes

At constant surface speed (`G96`) the spindle changes its speed all the time while the tool goes to a smaller diameter. With `G95` the feed has to go with it, or the chip gets thicker and thinner.

**A straight cut that stands alone** (facing, roughing, a groove, drilling: the tool stands in front of it and behind it) follows the measured speed of the spindle in every servo cycle since update 6, as with LinuxCNC's own planner, but with limited jerk. So it also follows a sudden change, as far as the jerk limit of the machine allows it: the spindle override moved in one step, or the drive of the spindle off and on again.

![A cut follows the spindle in every servo cycle: override moved in one step, drive of the spindle off and on](tp3/lathe-sudden.png)

**A contour** (lines, arcs and rounded corners without a stop) is worked out some hundredths of a second ahead. There tp3 uses the speed that the spindle **will** have then: the measured speed, carried on, and always between the measured and the commanded one.

![Facing with constant surface speed: spindle speed, and how far every turn is off](tp3/lathe-chip.png)

![The largest error of one turn for four spindle ramps, before and since update 5](tp3/lathe-ramps.png)

- **On rapid moves** the spindle already goes to the speed that the next cut needs. Before, its speed followed the diameter at which the tool was at that moment. So the axes wait less in front of the cut, and a move far out no longer slows the spindle down.
- **What it needs:** the measured speed at `spindle.N.speed-in`, in revolutions per second, and `spindle.N.at-speed`. In front of every cut that begins behind a rapid move, a start of the spindle or a new speed the axes wait for `at-speed`, as in LinuxCNC. Inside a cut nothing can wait; there the feed follows.
- **A sudden new speed in a contour** (the spindle override moved in one step): nobody can know how fast the spindle will follow before it begins. In our tests the tool then went up to 5 % too far or not far enough in one turn, for about 0.05 s. When the drive of the spindle was switched off and on again in the cut, it was up to 24 %.
- **The measured speed is 0 or no number:** the tool stands.
- **The signal of an encoder:** at servo periods below 1 ms tp3 takes the mean of the last millisecond. For a slow spindle connect the speed of the HAL component (`encoder.N.velocity`), which is smooth, not the difference of two counts: with that, one turn was up to 17 % off in our test at 100 rev/min and a servo period of 125 µs.
- **How far down the surface speed can hold** depends on the spindle alone. Facing with 200 m/min and `F0.25`, a spindle that gains 2,000 rev/min per second keeps up down to a diameter of about 26 mm, one with 6,000 rev/min per second down to about 18 mm. Below that the surface speed falls, but the chip stays even.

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
- `[TP3]DISCREPANCY_TIME` tells tp3 how long your safety system waits before it acts by itself. A time that is too short for tp3 is refused at the start.

## The PC

- Debian 12 or 13 on a 64 bit PC with four processor cores or more. `scripts/tp3-install` installs the packages that the build needs and builds LinuxCNC in one folder.
- **Processor:** tp3 runs on every 64 bit PC. One function, every axis up to its own limit, also needs the instructions **AVX2 and FMA**. Most desktop processors since 2015 have them, and small PCs with an N95 or N100. Small PCs with a J1900, J4125 or N5105 and most low-cost desktop processors from before the end of 2020 do not: there one common limit along the path counts, and everything else works the same. `grep -c -w avx2 /proc/cpuinfo` prints 0 when they are missing.
- Servo periods from 62.5 µs to 2 ms, see the table below.
- On a slow PC the planner takes less computing time by itself. A dense program then lasts a little longer. With only two processor cores (simulation) 27 programs took 0.4 % longer on average, 8 % in the worst case, and the motion is less smooth.
- `scripts/tp3-machine-setup` prepares a PC for realtime. It shows its plan first and can take everything back. `scripts/tp3-machine-check` says what is missing.
- `[TASK]LINES_PER_COMMAND`: up to eight lines of a program go to the motion part at once, so dense programs do not wait for the next line.

**Servo periods that were tested**

| Servo period | LinuxCNC on the real clock | Simulator |
|---|---|---|
| 62.5 µs | two servo cycles missed in the first of two runs: only to try it out | to the end |
| 100, 125, 150, 200, 250, 300, 333.333, 400, 500, 600, 750 and 800 µs | clean | to the end |
| 1, 1.05, 1.25, 1.5, 1.75 and 2 ms | clean | to the end |

*Clean:* two programs (`adaptive-milling`, `slot-around-a-cylinder`), 109 s of motion at every period, no fault, no step refused, no servo cycle missed. Driven with update 5 on one PC with a realtime kernel and simulated axes.
*To the end:* five programs in a simulator that works out the motion without LinuxCNC and without a real clock: `adaptive-milling`, `fine-spiral`, `slot-around-a-cylinder` and `arcs-and-lines` from [`nc_files/tp3`](../nc_files/tp3/README.md), and the first 20 s of `3D_Chips`. No step was refused.
A program takes nearly the same time at every period. Only very short lines (`fine-spiral.ngc`, 0.1 mm) take 2 % less time below 0.5 ms, and 4 to 9 % more from 1.75 ms up.

## Try it

```
wget https://raw.githubusercontent.com/greatEndian/linuxcnc/tp3-test/scripts/tp3-install
bash tp3-install
cd ~/linuxcnc-tp3
. scripts/rip-environment
linuxcnc configs/sim/axis/axis_mm_tp3.ini
```

Eight tests of our own show whether everything works on your PC. They take about seven minutes; close LinuxCNC first:

```
runtests tests/motion/tp3-*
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
