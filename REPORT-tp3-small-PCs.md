# How much PC does tp3 need?

*A measurement report on computing time, stops, processor cores and the instructions AVX2 and FMA. tp3 update 7 (commit `73946966a1`); the calculation without AVX2 is the one of update 8. LinuxCNC 2.10.0~pre2, 1 January 2027. Simulated axes throughout: nothing here says how a real machine behaves.*

## Summary

- **Four cores are not a hard requirement for a simulation.** With one common limit no PC had late data in our runs, also not one with two cores from 2008. Limits axis by axis ran without late data on a PC from 2018 that was held on two of its cores (two programs, one run each). On the PC from 2008 they were too much for one of five programs, and in a second one (`rosette`) one single piece of motion data came late in 3 of 27 runs. So from update 8 on a PC with two processors and without AVX2 takes the common limit by itself, as before; `[TP3]AXIS_LIMITS = 1` in the machine file changes that.
- **AVX2 and FMA are not needed.** The same calculation for every x86_64 processor drives the same motion when the amount of work is held fixed (five programs, one PC), and needs 1.14 to 1.28 times the computing (three programs, two PCs). From update 8 on tp3 picks it by itself.
- **The stop behind every step** takes 21 to 27 % of the computing with one common limit and 36 to 39 % with limits axis by axis, the checks of the stops included (two programs on one PC, test bench).
- **The cheap setting costs time:** programs took 0 to 38 % longer on our example machine and 43 to 79 % longer on a faster one. The commanded path is the same to 0.0001 mm.
- **All axes were simulated, and there was one PC of each kind.** For real drives we still ask for four cores.

## 1. The questions

They came up when [Luca Toniolo](https://github.com/grandixximo/linuxcnc), whose work on tpnext is part of tp3, looked at its design:

1. Are four processor cores a hard requirement?
2. Behind every step a complete stop is calculated. Is that too much, and what would a lighter way save?
3. What does a processor without AVX2 and FMA lose?
4. How much slower may a PC be before the motion suffers?
5. What does somebody give up who chooses the cheapest setting?

## 2. Background

LinuxCNC's own planners calculate the motion inside the realtime thread, in every servo cycle, and brake along the queued path when somebody presses Stop. tp3 separates the two: an ordinary process, the *planner*, calculates the motion ahead; a second process, the *checker*, calculates every step and every stop once more; the realtime thread executes only motion that the checker has accepted. As the realtime thread does not calculate how to stop, a complete stop has to lie ready behind every step that it plays. The idea that a system may only go on while a verified way to a safe standstill exists is known from the motion planning of vehicles and robots, where it is called a fail-safe trajectory [1].

Two ways of using the limits of the axes are compared. *One common limit*: along the path one acceleration and one jerk are allowed that no axis exceeds in any direction. *Axis by axis*: at every place the speed is as high as the limits of the single axes along the real path allow, a problem of the kind treated in [2], here with limited jerk [3] added. The second way is faster on curves and needs far more computing.

| Name here | In the machine file | Meaning |
|---|---|---|
| **common** | `[TP3]AXIS_LIMITS = 0` | one common limit along the path |
| **axes** | `[TP3]AXIS_LIMITS = 1`, `STOP_EVERY = PERIOD` | every axis up to its own limit, a stop behind every step of 1 ms. The default on processors with AVX2 and FMA |
| **axes, 26 ms** | `[TP3]AXIS_LIMITS = 1`, `STOP_EVERY = DISCREPANCY` | the same, but one stop for every 26 ms |

## 3. Method

**PCs.** Four ordinary desktop PCs, each with a PREEMPT_RT kernel:

| Processor | Cores | Clock | Year | AVX2 and FMA | Kernel |
|---|---|---|---|---|---|
| Intel Core2 Duo E8500 | 2 | 3.16 GHz | 2008 | no | 6.12 rt |
| Intel i5-6500T | 4 | 2.5 GHz | 2015 | yes | 6.1 rt |
| Intel i5-7500 | 4 | 3.4 GHz | 2017 | yes | 6.12 rt |
| Intel i5-8500 | 6 | 3.0 GHz | 2018 | yes | 6.12 rt |

**Programs.** Five programs that lie in this repository, so that everybody can repeat the runs: `adaptive-milling` (a slot cut in loops), `rosette` (an engraving in lines of 0.2 to 0.5 mm), `arcs-and-lines` (a pocket in zigzag with half circles), `fine-spiral` (a spiral in lines of 0.1 mm), all in `nc_files/tp3`, and the first 60 s of `nc_files/3D_Chips.ngc` (a 3D surface). Machine: the example `configs/sim/axis/axis_mm_tp3.ini` with 30.48 mm/s, 508 mm/s² and 10,000 mm/s³ for every axis; the "faster machine" in section 4.5 has 500 mm/s, 2000 mm/s² and the same jerk. Servo period 1 ms, feed 100 %.

**Runs.** LinuxCNC on the real clock, no graphical window, nothing else running on the PC. Planner and checker run with realtime priority (SCHED_FIFO 19 to 21), each on an isolated core of its own where the PC has enough of them. Linux's limit for realtime programs, 950 ms in each second, was in force on the i5-6500T and the i5-7500 and switched off on the i5-8500. On the oldest PC every case was driven three times, in changing order, so that a drift of the PC would show: the computing of the three runs differed by 2 % at most. So the other PCs got fewer repeats; the tables say how many. The figures are means.

**What was measured.**

- *Computing*: processor time of all threads of a process, as the kernel counts it, divided by the time of the motion. 0.25 ms per ms means: one core is busy a quarter of the time. 1 ms per ms would be one core with nothing left.
- *Late data*: how often the next checked step was not there when the realtime part needed it. The axes then stop on the path and go on. Counted from the messages in the log. Before the runs the planner was held for 60 ms on purpose to show that the counter counts.
- *Program time*: from the first to the last motion.
- *Vibration*: the recorded commanded position of every servo cycle is given to a calculated machine with one own frequency (25, 50 and 100 Hz, damping 3 %). We give the root mean square of its swing over the whole program. This compares two motions with each other; it does not say how much a real machine shakes.

**Without AVX2 and FMA.** The same source, built with a small change that uses only what every 64 bit processor has. On a PC with AVX2 both builds drive the same motion to the last bit when the amount of work is held fixed (section 4.3), so their times can be compared.

**A slower PC.** A brake in planner and checker makes them slower by a factor. Realtime, the memory and the rest of the PC stay as fast as they are, so it is friendlier than a PC that is really that slow.

**Where the time goes.** For this question a build with timers inside was used. Its motion was the same to the last bit as without them.

## 4. Results

### 4.1 Computing and late data

![Computing for one millisecond of motion on four PCs](.github/tp3/computing-by-pc.png)

Planner and checker together, ms of one core for each ms of motion:

| Program | Core2 Duo E8500 common / axes | i5-6500T common / axes | i5-7500 common / axes | i5-8500 common / axes |
|---|---|---|---|---|
| adaptive-milling | 0.19 / 0.68 | 0.17 / 0.48 | 0.11 / 0.32 | 0.15 / 0.40 |
| rosette | 0.17 / 0.51 | 0.15 / 0.32 | 0.10 / 0.22 | 0.14 / 0.28 |
| 3D_Chips | 0.14 / 0.33 | 0.13 / 0.23 | 0.08 / 0.16 | 0.11 / 0.20 |
| arcs-and-lines | 0.11 / 0.25 | 0.11 / 0.16 | not measured | 0.10 / 0.14 |
| fine-spiral | 0.18 / 0.31 | 0.16 / 0.16 | not measured | 0.14 / 0.14 |
| Runs of each case | 3 | 2 | 1 or 2 | 1 |

The Core2 Duo has no AVX2 and ran the calculation for every processor; the other three used AVX2. The smallest supply of checked motion at normal speed was 21 to 24 ms on these three and 6 ms on the Core2 Duo (axes).

Late data, as the number in all runs of a setting at normal speed (the runs of section 4.3 are in it; of the 9 runs with one common limit on the i5-7500 two were slowed down):

| Setting | Core2 Duo E8500 | i5-6500T | i5-7500 | i5-8500 |
|---|---|---|---|---|
| common | 0 in 15 runs | 0 in 10 | 0 in 9 | 0 in 9 |
| axes | **27 in 15** | 0 in 29 | 0 in 16 | 0 in 9 |
| axes, 26 ms | **499 in 15** | not measured | not measured | not measured |

**Where the 27 come from.** All of them lie in `3D_Chips`, nine in each run, always at the same nine places: the turns at the row ends, half circles of 1.25 mm radius made of 16 lines of about 0.25 mm. On the straight rows planner and checker need 1.5 to 3.5 ms of every 10 ms. In front of a turn and in it they need 8.3 to 9.4 ms for about 0.1 s, and on this PC both share one core. The supply of checked motion drops from 26 ms to between 10 and 14 ms. Then the next step arrives late, and the axes stand for about 10 ms. With 80 % feed it happened at one of seven turns.

**One stop for every 26 ms did not help on the Core2 Duo.** It takes work from the planner (0.18 instead of 0.22 ms for each ms, mean of the five programs) and gives more to the checker (0.28 instead of 0.20). Together that is more, not less.

### 4.2 How many cores

One PC with six cores, `adaptive-milling` and `3D_Chips`, the whole of LinuxCNC held on some of them, one run each:

| Cores | Late data common / axes | adaptive-milling, axes |
|---|---|---|
| 2 | 0 / 0 | 82.4 s |
| 3 | 0 / 0 | 82.4 s |
| all 6 | 0 / 0 | 82.2 s |

With two and three cores planner and checker share one. The planner notices that and takes a little less work for every step, as its log says; we take that for the reason of the 0.2 s.

### 4.3 Without AVX2 and FMA

The same amount of work, two rounds of three programs on two PCs, 24 runs, no late data:

| Times the computing | i5-7500 | i5-6500T |
|---|---|---|
| planner | 1.23 to 1.37 | 1.18 to 1.29 |
| planner and checker | 1.18 to 1.28 | 1.14 to 1.22 |

The motion was the same to the last bit in all five programs (i5-7500, test bench). Both comparisons need a test switch that holds the amount of work fixed: tp3 measures how fast the PC is and takes less work on a slow one, so without the switch two runs of one and the same version can differ a little. We fell into that trap ourselves: a first comparison gave 1.06 times, because the slower version had simply done less.

### 4.4 A slower PC

**All calculating threads slowed down.** On the i5-7500 a brake was built into the three threads that calculate: the one that takes the program lines in, the one that makes the steps, and the checker. Each spends the processor time that it has used once more, so that it needs 1 to 6 times as long; tp3 sees that as it sees a slow PC and takes less work for every step by itself. Without AVX2, one run for each case and factor, 45 runs: four programs of this repository, `rosette` also on the faster machine, and a circle of 30 mm radius in lines of 0.005 mm. `adaptive-milling` and `3D_Chips` were cut after 40 s; for them the way in that time counts.

![How tp3 bends when the calculation gets slower](.github/tp3/slower-pc.png)

| Slower by | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Late data, axes, all six cases | 0 | 0 | 1 | 1 | 5 | 1142 |
| of them rosette on the faster machine | 0 | 0 | 0 | 0 | 2 | 1074 |
| of them 3D_Chips | 0 | 0 | 0 | 0 | 2 | 57 |
| of them adaptive-milling / rosette / fine-spiral | 0 | 0 | 0 | 0 | 0 | 10 / 1 / 0 |
| of them the dense circle | 0 | 0 | 1 | 1 | 1 | 0 |
| Late data, common, three cases | not run | not run | not run | 0 | 0 | 0 |
| Dense circle, s | 5.9 | 11.6 | 17.8 | 24.7 | 32.8 | over 60 |
| The five cases without the dense circle longer by at most | | 1 % | 3 % | 3 % | 6 % | 8 %, rosette on the faster machine hardly moves |

The program decides how it bends. Ordinary programs keep their time until the calculation no longer fits, and then it happens suddenly. The circle in lines of 0.005 mm is limited by taking in the lines: it slows down in step with the PC and stays even. Its one late step at 3, 4 and 5 comes near its end, where the planner closes the last lines that it still holds in one piece of work. No servo cycle was missed in any run.

**Only the search for the motion slowed down**, `adaptive-milling`, axes:

| Slowed down | with AVX2, late data | without AVX2, late data |
|---|---|---|
| up to 5 times | 0 | 0 |
| 6 times | 0 in 3 runs | 2 in each of 3 runs |
| 8 times | 116 to 168 in each of 3 runs | not measured |

With one common limit there was no late data at 8 and 16 times (one run each, with AVX2).

### 4.5 What the cheap setting costs

![Program time saved by limits axis by axis](.github/tp3/time-saved.png)

Seen from the cheap setting: `adaptive-milling` takes 38 % longer on the example machine and 79 % longer on the faster one. The path is the same in both settings; the two motions are at most 0.0001 mm apart. The calculated vibration does not say that one setting is always calmer. Root mean square over the whole program for a machine with an own frequency of 50 Hz, in µm, common / axes: adaptive-milling 0.43 / 0.45, rosette 0.44 / 0.41, 3D_Chips 0.28 / 0.24, arcs-and-lines 0.12 / 0.15, fine-spiral 0.53 / 0.53.

### 4.6 A fault that this study found

While we measured, the axes stood for 40 ms once a second in a development version that was made for very dense programs, and only on one of the PCs. The planner needed 95 % of its core there. Linux does not give realtime programs more than that in each second and then stops them for a moment. It does so always in kernel 6.1 (Debian 12), and in 6.12 (Debian 13) only when something else waits for the core (read in the source of both kernels, `kernel/sched/rt.c`). Three of our four PCs could not show it. No public version had this fault.

## 5. A lighter stop: what it could save

**What the stops cost.** Measured with timers inside the planner and the checker, on the i5-6500T with the test bench (a clock that does not run while the PC calculates):

| Program, setting | Stops with their checks, ms for each ms | Share of planner and checker |
|---|---|---|
| adaptive-milling, common | 0.040 | 27 % |
| 3D_Chips, common | 0.023 | 21 % |
| adaptive-milling, axes | 0.162 | 39 % |
| 3D_Chips, axes | 0.075 | 36 % |

This is the most that a planner could save which calculates a stop only when somebody asks for it.

**What a Stop without them would look like.** tp3 has a follower in realtime that brakes along up to 64 known pieces of the path with limited jerk; it drives threads and straight cuts with `G95`. We recorded the motion of the five programs with limits axis by axis on both machines and let this follower take over at the end of every single millisecond, 348,783 times, with the limits that it knows: one common limit for each piece of the path.

![Somebody presses Stop: with the stop that lies ready, and without](.github/tp3/light-two-stops.png)

![Moments in which a light Stop goes over the limit of an axis](.github/tp3/light-over-the-limit.png)

| | Example machine | Faster machine |
|---|---|---|
| No way to rest inside the limits that the follower knows | 34 % of all moments | 83 % |
| An axis over its limit during the stop | 24 % | 69 % |
| The same for more than 1.1 times the limit | 19 % | 56 % |
| The stop that lies ready over a limit | 0 | 0 |
| Mean length of the stop, stored / follower | 121 / 198 ms | 193 / 361 ms |

In all 153,600 moments in which the follower found a way inside its limits, no axis went over its own. But with limits axis by axis the motion is often faster, and braking harder, than one common limit would allow, and from there no simple brake leads to rest. In 3 % of all moments the tool would run backwards on its path. Raising the speed limit of the follower to the speed that is being driven helps little (46 instead of 56 % without a way over both machines).

![What light mode would save](.github/tp3/light-computing.png)

**What follows from it.** So with limits axis by axis tp3 keeps calculating the stop together with the step. Who wants less computing takes one common limit: it saves more in three of the five programs and about as much in a fourth (i5-8500: 0.15 instead of 0.40 ms in `adaptive-milling`), and the stop behind every step stays.

*Not covered:* the stops were calculated, not driven; the follower starts at the end of the running millisecond; 20,413 of the stops left the recorded pieces of the path, and what came behind them was not judged.

## 6. What it means for a user

| Your PC | What to expect in a simulation |
|---|---|
| four cores or more, any 64 bit processor | worked with the settings as they are in all our runs |
| two or three cores, from about 2015 on | the same; the planner takes a little less work by itself |
| two cores, older | works. Without AVX2 tp3 takes one common limit there by itself. With AVX2: if the terminal says `motion data came late`, set `[TP3]AXIS_LIMITS = 0`: the program takes longer, and in our runs nothing came late |

For a machine with real drives tp3 asks for a realtime kernel and four cores, two of them isolated. It checks that itself.

## 7. What this study does not show

- **No real machine.** All axes were simulated. Drives, a fieldbus and a graphical window take time of their own.
- **The longest value that was seen is not the longest that can happen.** Three runs of a program do not prove that data never come late.
- **Four PCs, all with processors of one maker, two to six cores.** No small PC with four slow cores was measured directly, no ARM.
- **Five programs.** A program with a different mix of curves and straight ways needs more or less.
- **We measured our own software.** The runs can be repeated with the files named in section 8. Please tell us when your figures are different.

## 8. How to repeat it

1. Install tp3 as the [guide](GUIDE-tp3.md) says. The machine file is `configs/sim/axis/axis_mm_tp3.ini`, the programs are in `nc_files/tp3` and `nc_files/3D_Chips.ngc`.
2. Set `[TP3]AXIS_LIMITS` and `STOP_EVERY` as in the table of section 2. Start LinuxCNC from a terminal, drive the program once.
3. Late data: count the lines `motion data came late` in the terminal.
4. Computing: note the processor time of `tp3planner` and `tp3chk` in front of the motion and behind it (`cat /proc/$(pgrep -x tp3planner)/stat`, fields 14 and 15, in hundredths of a second) and divide the difference by the program time.
5. Fewer cores: `taskset -c 0,1 linuxcnc ...`. The calculation without AVX2: `TP3_TEST_SSE2=1 linuxcnc ...` (from update 8 on).

`scripts/tp3-report` puts the log and the facts about the PC into one file. Please send it when your figures are different.

## References

1. C. Pek and M. Althoff, "Fail-Safe Motion Planning for Online Verification of Autonomous Vehicles Using Convex Optimization," *IEEE Transactions on Robotics*, vol. 37, no. 3, pp. 798–814, 2021. [doi:10.1109/TRO.2020.3036624](https://doi.org/10.1109/TRO.2020.3036624)
2. H. Pham and Q.-C. Pham, "A New Approach to Time-Optimal Path Parameterization Based on Reachability Analysis," *IEEE Transactions on Robotics*, vol. 34, no. 3, pp. 645–659, 2018. [doi:10.1109/TRO.2018.2819195](https://doi.org/10.1109/TRO.2018.2819195)
3. L. Berscheid and T. Kröger, "Jerk-limited Real-time Trajectory Generation with Arbitrary Target States," *Robotics: Science and Systems XVII*, 2021. [doi:10.15607/RSS.2021.XVII.015](https://doi.org/10.15607/RSS.2021.XVII.015)
