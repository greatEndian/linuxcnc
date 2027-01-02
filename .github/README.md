# LinuxCNC with tp3

This is [LinuxCNC](https://github.com/LinuxCNC/linuxcnc) with one large addition: **tp3**, a trajectory planner with limited jerk.
An ordinary process works out the motion before the axes need it. A second process checks every step. The realtime part plays what has passed. Threads, taps and straight cuts with `G95` it drives itself, along a path that was checked before.

It stands on the work of others. LinuxCNC comes from its many authors. Parts of the geometry, the roundings, the limit projection and the spindle follower come from **tpnext by [Luca Toniolo](https://github.com/grandixximo/linuxcnc)**, and `G64 E` is based on his work too.

> **Simulation only.** tp3 has never moved a real machine. Do not connect it to one. This is a test version, and we want to hear what goes wrong.

**New here?** [tp3 step by step](../GUIDE-tp3.md) leads you from an empty PC to your own program. It shows at every step what you should see.

[Step by step](../GUIDE-tp3.md) | [Build and start](#try-it) | [What is new](#what-is-new) | [Which setting does what](#which-setting-does-what) | [Lathes](#lathes) | [Servo periods](#the-pc) | [How much PC it needs](../REPORT-tp3-small-PCs.md) | [Light mode](#light-mode-less-work-for-the-pc) | [All words in detail](../MANIFEST-tp3.md) | [Known issues](../KNOWN-ISSUES-tp3.md)

## What is new

| Update | What it brought |
|---|---|
| 9 | **Light mode by one switch:** up to 63 % less computing for a slow or busy PC, by one line in the machine file or by a HAL pin while LinuxCNC runs. A checked stop stays ready behind every step; a program can take up to 38 % longer (five programs, i5-8500): [Light mode](#light-mode-less-work-for-the-pc). **`M62`, `M63` and `M67` switch at the programmed point:** until now they waited for the end of a rounding. In our test that was up to 6 mm too late (`G64 P0.01` to `P0.5`), and 2.4 mm where a line runs into an arc in a cutting program (`P0.1`, 3000 mm/min); now they are at most 0.06 mm beside it (202 places, i5-7500, servo period 1 ms, simulated axes). That matters for a laser, a torch or glue. **A Stop ends cleanly:** its last step is given out, so the motors keep their jerk limit there too, in all 96 Stops of our test. **In both modes:** a program that begins with a very dense piece stands there for a shorter time, 37 instead of 83 ms on average in our test program (five runs each, i5-8500) |
| 8 | **Very fine CAM paths run faster, and evenly:** in our test a circle of 30 mm radius in lines of 0.005 mm, with `G64 P0.01 Q0` so that LinuxCNC keeps every point, took 5.2 s instead of 19.2 s (i5-6500T, servo period 1 ms, simulated axes), and the speed no longer goes up and down. With a small `Q` or without the word it took 1.9 s before already. A surface in short rows took 22 to 43 % less time (60 rows of 5 and 10 mm in lines of 0.05 mm, `G64 P0.01 Q0`, two machines, in the simulator). **Lathes:** one lost reading of the spindle's encoder no longer stops a contour, and an encoder with few counts no longer makes the tool too fast. Both come from [zmrdko](https://github.com/zmrdko), who tests this version. Thank you! **Every 64 bit processor:** limits axis by axis now also work without AVX2 and FMA. **Clear messages** for three mistakes in a machine file that were silent before |
| 7 | **Roughing or finishing by one word in the program:** `M287 P1` for roughing, `P2` for semi-finishing, `P3` for finishing, each a percentage of the acceleration and the jerk of the machine file. An example machine has it, with buttons and a tab that shows which one is in force: [Three setups](#three-setups-as-an-example). **Long even curves shake less:** on a helix, a circle and a spiral the vibration fell by 33 to 90 % in our tests; `[TP3]BEND_MOTION` and a HAL pin choose between calm and fast: [Long even curves](#long-even-curves-calm-or-fast). **You choose how often a braking track is calculated:** behind every step (the default), or one for every discrepancy time of your safety system: [`STOP_EVERY`](#what-watches-over-it); `[TP3]DISCREPANCY_TIME` may now be as low as 3 ms. For a contour on a lathe whose spindle changes its speed suddenly there is a way with LinuxCNC's own planner: [Lathes](#lathes) |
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

All lengths are in the units of the program, mm or inch. LinuxCNC itself leaves out points that lie within `Q` of one straight line, or within `P` when there is no `Q`, for every planner and before the corners are rounded: with `P` alone such a point can be up to twice `P` away from the path. A small `Q` keeps the points.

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

**One word in the program chooses the setup:** `M287 P1` for roughing, `M287 P2` for semi-finishing, `M287 P3` for finishing. A setup is a percentage of the acceleration and the jerk of the machine file, never above them. It changes only while the axes stand, which takes 0.1 to 0.2 s. An example machine has it built in, with buttons and a tab that shows which setup is in force:

```
linuxcnc configs/sim/axis/axis_mm_tp3_setups.ini
```

![The tab "Setups" in AXIS: finishing is in force, with the estimates of accuracy and vibration for each setup](tp3/setups-in-axis.png)

Then open `nc_files/tp3/rough-then-finish.ngc`. For a machine file of your own copy one folder and three blocks of lines: [how to do it](../configs/sim/axis/tp3_setups/README.md).

### Every axis up to its own limit

With `[TP3]AXIS_LIMITS = 1` (the default, except on PCs with two processors and without AVX2) every axis is used up to its own limit along the real path, not one common limit for all. It needs a machine without kinematics:

![Extra machining time without limits axis by axis](tp3/axis-limits.png)

### Long even curves: calm or fast

On a helix, a circle or a spiral at high speed the jerk of the axes is at its limit all the time, and behind every step a complete stop still has to fit in. Since update 7 tp3 finds that stop more often, and the motion stays even:

![Vibration on a helix, a circle and a spiral with update 6 and with update 7](tp3/calm-curves.png)

Where the speed changes all the time, as in most milling programs, the vibration comes from the accelerations. There it is as before: over 18 whole programs within 2 % at 25 and 50 Hz. The jerk limit is what changes it.

`[TP3]BEND_MOTION` says what happens on arcs and helices that are longer than the way tp3 looks ahead:

| Word | What it does |
|---|---|
| `CALM` (default) | keeps a small reserve of speed, so that the motion stays even |
| `FAST` | gives this reserve up. In our tests a full circle took up to 2 % less time, and a helix 6 % less where one axis has half the limits of the others. On these curves the machine shook 1.5 to 4.5 times as much |

The HAL pin `tp3planner.calm-motion` changes it while a program runs, for example for roughing.

## While a program runs

- **Feed, rapid and velocity sliders, `M52`:** they act inside the line that is running, without a stop. When you drag a slider, the newest value counts and the last one is never lost (`[TP3]OVERRIDE_PERIOD`).
- **Pause, feed hold, 0 % and Stop:** the axes begin to stop within a few milliseconds, with limited jerk, and stay on the path (within `[TP3]DISCREPANCY_TIME` when you have chosen one braking track for that time). This is the stop of a program, not an emergency stop: that has to be hardware.
- **A limit is lowered** (HAL pins `ini.*`, for example by a PLC): the axes stop on the path, what is left is calculated again with the new limit, and the program goes on by itself, in our tests mostly after about 0.1 s. A thread or a rigid tap that runs is finished first.
- **Outputs in step with the motion:** `M62`, `M63` and `M67` switch at the programmed point: at a rounded corner, or where a line runs smoothly into an arc, in the middle of the rounding, and inside a curve of many short lines between the two lines. In our test they were at most 0.06 mm beside the place nearest to the point (202 places, i5-7500, servo period 1 ms, simulated axes).
- **After an error:** the next program starts, LinuxCNC need not be closed. The few exceptions are in the [known issues](../KNOWN-ISSUES-tp3.md).

How much a higher feed brings depends on the path:

![Time at 50 % and at 200 % feed for six programs](tp3/feed.png)

Behind every step a complete stop is stored:

![Behind every step a complete stop is stored](tp3/stored-stop.png)

### Why a complete stop lies ready behind every step

Somebody presses Stop, or the planner is late for once. LinuxCNC's own planner then brakes by itself inside realtime, with one common limit along the path. Could tp3 do that too and save the stored stops? We compared both in a calculation before building anything.

![Somebody presses Stop: with the stop that lies ready, and without](tp3/light-two-stops.png)

On this straight both are the same. In and behind curves the axes are already driven at their own limits, and a simple brake finds no clean way any more. At the worst place of this harmless program the tool would run **backwards for 0.8 s** in the calculation, with up to 3.7 times the allowed jerk. The stop that lies ready brings it to rest in 59 ms, inside all limits.

![Moments in which a Stop without a stored stop goes over the limit of an axis](tp3/light-over-the-limit.png)

| | The stop lies ready (tp3 as it is) | Realtime brakes by itself |
|---|---|---|
| Moments in which a Stop goes over the limit of an axis | 0 of 348,783 | 0.3 to 43 % on the example machine, 9 to 86 % on a faster one |
| Planner and checker, ms of one core for each ms of motion, example machine | 0.11 to 0.38 | 17 to 41 % less |

**How it was tested:** five programs of this repository on two simulated machines (30.48 mm/s and 508 mm/s², 500 mm/s and 2000 mm/s², both 10,000 mm/s³). The motion was recorded in LinuxCNC, and every one of its 348,783 milliseconds was taken as one Stop and calculated both ways, the second with the part of tp3 that drives threads. Nobody has driven such a Stop.

**Less computing without that risk:** `[TP3]AXIS_LIMITS = 0`, one common limit for the whole path. It saves more in three of the five programs, about as much in a fourth, and keeps the stored stop. Programs take 0 to 38 % longer on the example machine. All figures: [How much PC does tp3 need?](../REPORT-tp3-small-PCs.md)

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
- **A sudden new speed in a contour** (the spindle override moved in one step): nobody can know how fast the spindle will follow before it begins. In our tests the tool then went up to 5 % too far or not far enough in one turn, for about 0.05 s. When the drive of the spindle was switched off and on again in the cut, it was up to 24 %. If your spindle does that, let LinuxCNC's own planner drive such a contour: `R1` on the `G64` line in front of it and `R3` behind it. It takes the speed of the spindle anew in every servo cycle, and in our test the largest error of one turn was 0.6 % in both cases. The price: at sharp corners up to twice the jerk of the machine file, no stops that are checked in advance, and about 0.02 s of standstill at each change.
- **The measured speed is 0 or no number:** for at most 1 ms that counts as a gap in the signal, and the cut goes on. After that the tool stands.
- **The signal of an encoder:** at servo periods below 1 ms tp3 takes the mean of the last millisecond. When zeros come again and again, as from an encoder with few counts at a low speed, the tool goes slower than programmed, not faster. For a slow spindle connect the speed of the HAL component (`encoder.N.velocity`), which is smooth, not the difference of two counts: with that, one turn was up to 17 % off in our test at 100 rev/min and a servo period of 125 µs.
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
| `G64 R0.1` to `R1` | LinuxCNC's own S-curve planner. The number is the part of the possible corner speed that it uses: `R1` all of it, a lower one goes round corners more gently |
| `G64 R3` | tp3 again |

At a change between the two the axes stand for a moment. Probing, locking turning axes and moves in joint space are always driven by LinuxCNC's own planner. It does not know `G64.1` and stops at such corners.

## What watches over it

| HAL file | What happens when a rule is broken |
|---|---|
| `tp3.hal` (default) | the program ends with the stop that is stored |
| `tp3-rt-limit.hal` | the same, also when a realtime cycle takes longer than you allow (`[TP3]CYCLE_LIMIT`) |
| `tp3-development.hal` | it is only reported and the program goes on; a stop that is not complete still ends it |

- `tp3log` writes one log for every program into `linuxcnc/tp3-logs` in your home folder. `tp3-report` packs log, machine file and program into one ZIP file. Nothing is sent.
- The pins `tp3.*` show the state in HAL: ready, running, warnings, refusals, and faults. `tp3planner.reserve-ms` shows how far the calculation is ahead: the least time of ready motion that was left when the next came.
- With a driver for real hardware loaded, the machine stays off as long as the PC is not ready for it (`[TP3]LOCK`). This says only that the PC is ready, not that tp3 is released for a machine.
- `[TP3]DISCREPANCY_TIME` tells tp3 how long your safety system waits before it acts by itself. A time that is too short for tp3 is refused at the start. With `[TP3]STOP_EVERY = DISCREPANCY` tp3 calculates one braking track for every such time and not one behind every step. That is about 20 % less computing on average, but in larger portions: smooth curves at high speed shake more, and on PCs that were too slow for a program the data came late more often in our tests. On a slow PC keep the default.

## The PC

- Debian 12 or 13 on a 64 bit PC (x86_64). Two processor cores are enough to try it with simulated axes; with real drives tp3 asks for four or more. `scripts/tp3-install` installs the packages that the build needs and builds LinuxCNC in one folder.
- **Processor:** every 64 bit PC with x86_64, with the same functions on all of them. Where the processor does not have the instructions AVX2 and FMA, tp3 takes another version of the same calculation by itself. It drives the same motion and needs up to 1.3 times the computing. What four PCs from 2008 to 2018 could carry: [How much PC does tp3 need?](../REPORT-tp3-small-PCs.md)
- Servo periods from 62.5 µs to 2 ms, see the table below.
- On a slow PC the planner takes less computing time by itself. A dense program then lasts a little longer. With only two processor cores (simulation) 27 programs took 0.4 % longer on average, 8 % in the worst case, and the motion is less smooth.
- `scripts/tp3-machine-setup` prepares a PC for realtime. It shows its plan first and can take everything back. `scripts/tp3-machine-check` says what is missing.
- With tp3 up to eight lines of a program go to the motion part at once, one for every 125 µs of the servo period, so dense programs do not wait for the next line. `[TASK]LINES_PER_COMMAND` sets another number (1 to 8).

### How slow may the PC be?

![Computing for one millisecond of motion on four PCs](tp3/computing-by-pc.png)

![Program time and late data when planner and checker are 1 to 6 times slower](tp3/slower-pc.png)

| Planner and checker slower by | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Late data, every axis up to its own limit, six cases | 0 | 0 | 1 | 1 | 5 | 1142 |
| Late data, one common limit (`AXIS_LIMITS = 0`), three cases | not run | not run | not run | 0 | 0 | 0 |
| The five cases without the dense circle take longer by at most | | 1 % | 3 % | 3 % | 6 % | 8 %, and one hardly moves |

*Late data:* the next step was not ready when the axes needed it; they stand for a moment and go on. The single ones at 3 and 4 lie near the end of the circle in lines of 0.005 mm. That circle itself needs 6 s at 1, 25 s at 4 and 33 s at 5.

**What it means:** with planner and checker four times slower than on an i5-7500 ordinary programs still ran as they should in these simulations; only very dense ones get slow. When the terminal says `motion data came late`, switch to [light mode](#light-mode-less-work-for-the-pc), one common limit along the path: in the three cases that we ran with it at 4 to 6 nothing came late. The program can take longer then, and the stored stops stay.

**How it was tested:** LinuxCNC on the real clock, simulated axes, servo period 1 ms, no window. Four PCs: Core2 Duo E8500 (2008, two cores, no AVX2), i5-6500T, i5-7500 and i5-8500. For the second graph a brake in all calculating threads of planner and checker spent their time again on the i5-7500, without AVX2; the rest of the PC stayed as fast as it is. Four programs of this repository, one of them also on the faster machine, and a circle of 30 mm radius in lines of 0.005 mm, one run each; two programs were cut after 40 s, for them the way in that time counts. Every table and how to repeat it: [How much PC does tp3 need?](../REPORT-tp3-small-PCs.md)

### Light mode: less work for the PC

On a PC that only just keeps up, or that has other work to do, tp3 can calculate less. The program may then take longer. Nothing else changes: there is one line in the machine file, and one HAL pin while LinuxCNC runs.

| | Fast | Light |
|---|---|---|
| Machine file, section `[TP3]` | `AXIS_LIMITS = 1` | `AXIS_LIMITS = 0` |
| HAL pin `tp3planner.axis-limits` | `TRUE` | `FALSE` |
| Speed in curves and corners | where it saves time, every axis up to its own limit | one common limit along the path, which no axis exceeds in any direction |
| A complete, checked stop behind every step | yes | **yes** |
| Tolerance of the path, limits of the machine, the second check | the same | the same |

Without the line in the machine file tp3 takes the fast mode; on a PC with two processors and without AVX2 it takes the light one.

![Computing and program time in fast and in light mode, five programs: adaptive-milling 0.38 and 0.14 ms, 38 % longer; rosette 0.26 and 0.13, 10 % longer; 3D_Chips 0.19 and 0.11, 7 % longer; arcs-and-lines 0.14 and 0.10, 3 % longer; fine-spiral 0.11 and 0.11, the same](tp3/light-mode.png)

**What was measured:** five programs of this repository on an i5-8500, servo period 1 ms, simulated axes, LinuxCNC on the real clock, three runs each, the middle one counts. *Computing* is the processor time of the planner and the checker together for each millisecond of motion. `rosette` and `fine-spiral` ran whole; the others were cut after 40 s of motion, and the time for the same way is compared. Light mode took up to 63 % less computing, and the programs took up to 38 % longer. In `fine-spiral` both are the same.

**While LinuxCNC runs** the pin can be changed at any time, also in the middle of a program. It starts with the value of the machine file:

```
halcmd setp tp3planner.axis-limits FALSE
```

A change counts from the next start out of standstill; when that start is already prepared, from the one after it. So nothing changes in the middle of a move. Where the pin is connected to a signal, change the signal instead. After a restart of LinuxCNC the machine file counts again.

In the test the pin was changed 20 times in each of two running programs: no extra stop, no late motion data, no fault. On a machine with switchable kinematics the mode counts where the axes are simply the joints (identity); while the kinematics calculates there is always one common limit, and the pin changes nothing.

**Why the stored stop stays in light mode too:** leaving it out would save about as much, but then a Stop behind a curve can go over the limits of the axes. The measurement with pictures is in the [report](../REPORT-tp3-small-PCs.md).

**Servo periods that were tested**

| Servo period | LinuxCNC on the real clock | Simulator |
|---|---|---|
| 62.5 µs | two servo cycles missed in the first of two runs: only to try it out | to the end |
| 100, 125, 150, 200, 250, 300, 333.333, 400, 500, 600, 750 and 800 µs | clean | to the end |
| 1, 1.05, 1.25, 1.5, 1.75 and 2 ms | clean | to the end |

*Clean:* two programs (`adaptive-milling`, `slot-around-a-cylinder`), 109 s of motion at every period, no fault, no step refused, no servo cycle missed. Driven with update 5 on one PC with a realtime kernel and simulated axes. Update 8 was driven again at 62.5, 100, 125, 250, 333.333 and 500 µs, 1 and 2 ms, with a circle in lines of 0.005 mm: no motion data came late, and from 100 µs up no servo cycle was missed (i5-6500T).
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

Nine tests of our own show whether everything works on your PC. They take about eight minutes; close LinuxCNC first:

```
runtests tests/motion/tp3-*
```

Every step with pictures, and what to do when something is not right: [tp3 step by step](../GUIDE-tp3.md).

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
