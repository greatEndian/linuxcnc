# tp3 step by step

tp3 is a planner for LinuxCNC: the part that decides how fast the tool goes at every place of the path. It limits how fast the acceleration may change (the *jerk*), so the axes start and stop softly. This page leads you from an empty PC to your own program, in the order in which you need it: what you type, what you see when it is right, and what to do when it is not.

What tp3 can do is on the [front page](.github/README.md). Every word and every pin is in the [manifest](MANIFEST-tp3.md).

> **Simulation only.** tp3 has never moved a real machine. Do not connect it to one. Here tp3 drives simulated axes, nothing else.

[1 My PC](#1-does-it-run-on-my-pc) | [2 Install](#2-install) | [3 First program](#3-the-first-program) | [4 My machine](#4-your-own-machine-simulated) | [5 My values](#5-find-your-values) | [6 While it runs](#6-while-a-program-runs) | [7 The log](#7-read-the-log) | [8 Something is wrong](#8-when-something-is-not-right) | [9 Update, other planner, remove](#9-update-other-planner-remove) | [10 Tell us](#10-tell-us) | [Words](#words)

![How tp3 works: program, planner, checker, realtime part, axes](.github/tp3/how-it-works.png)

## 1. Does it run on my PC?

Paste these two lines into a terminal:

```
echo "$(uname -m), processors: $(grep -c ^processor /proc/cpuinfo)"
head -1 /etc/os-release
```

The answer looks like this: `x86_64, processors: 6` and `PRETTY_NAME="Debian GNU/Linux 13 (trixie)"`.

| What you read | What it means |
|---|---|
| `processors` 4 or more | everything works |
| `processors` 2 or 3 | good enough to try it. The motion is less smooth, and a very dense program can take longer |
| Debian 12 or 13 | this is what we test. Other systems may work |
| not `x86_64`, for example a Raspberry Pi | tp3 does not run there. LinuxCNC itself is built without it |

You also need 5 GB of free disk space and the internet: about 1.3 GB are loaded.

## 2. Install

```
wget https://raw.githubusercontent.com/greatEndian/linuxcnc/tp3-test/scripts/tp3-install
bash tp3-install
```

The script asks for your password, because it installs the packages that the build needs. Then it builds LinuxCNC in one folder, `linuxcnc-tp3` in your home folder. A LinuxCNC that is installed already stays as it is. Building took 3 minutes on a PC of 2018; loading depends on your line. When something is missing, `sudo` for example, it stops and says what to do.

**It is right when** the end looks like this, with your name in place of `you`:

```
tp3-install: ready. In every new terminal:

  . /home/you/linuxcnc-tp3/scripts/rip-environment
  linuxcnc /home/you/linuxcnc-tp3/configs/sim/axis/axis_mm_tp3.ini
```

A little above it says `You now need to run 'sudo make setuid'`. That line is for real hardware. You do not need it.

**To be sure**, let nine tests run. They take about eight minutes. Close LinuxCNC first:

```
cd ~/linuxcnc-tp3
. scripts/rip-environment
runtests tests/motion/tp3-*
```

It is right when the last line is `Runtest: 9 tests run, 9 successful, 0 failed, 0 skipped, 0 shmem errors`. Is it different? Keep the text and [tell us](#10-tell-us). You can go on all the same.

## 3. The first program

```
cd ~/linuxcnc-tp3
. scripts/rip-environment
linuxcnc configs/sim/axis/axis_mm_tp3.ini
```

The first two lines belong into every new terminal. The dot at the beginning is part of the line.

![The window of AXIS with eight numbers: emergency stop, switch on, home, open, run, pause, stop, feed slider](.github/tp3/first-program.png)

1. Press **F1**: the emergency stop is released.
2. Press **F2**: the machine is on.
3. Click **Home All** and wait until every axis has its sign.
4. Press **O** and open `nc_files/tp3/adaptive-milling.ngc` in the folder `linuxcnc-tp3`.
5. Press **R**: the program runs, 82 s on this example machine.

**It is right when** the cone moves along the loops, and at the end the terminal says `adaptive-milling.ngc ran to its end, 82.2 s, faults 0, reports 0`.

Then run it again and play with it: drag the feed slider (8), press **P** for a pause and **S** to go on (6), press **Esc** to stop (7). More programs to try are in [`nc_files/tp3`](nc_files/tp3/README.md): a helix, a rosette, a fine spiral, corners of every angle.

## 4. Your own machine, simulated

**Is your machine file made for real hardware? Then leave it alone.** Take a copy of the example machine and write the limits of your machine into it. Take another name if `my-sim` is there already:

```
mkdir -p ~/linuxcnc/configs
cp -r ~/linuxcnc-tp3/configs/sim/axis ~/linuxcnc/configs/my-sim
```

Open `~/linuxcnc/configs/my-sim/axis_mm_tp3.ini` in an editor and change these lines. Everything is in mm and seconds:

| Lines | Write there | Example |
|---|---|---|
| `MAX_VELOCITY` in every `[AXIS_...]` and every `[JOINT_...]` | the highest speed of the axis, mm/s | 200 (that is F12000) |
| `MAX_ACCELERATION` in the same places | its acceleration, mm/s² | 2000 |
| `MAX_JERK` in the same places | its jerk, mm/s³. [How to find it](#5-find-your-values) | 50000 |
| `MIN_LIMIT`, `MAX_LIMIT` in the same places | how far it can go, mm | -10 and 800 |
| `MAX_LINEAR_VELOCITY` in `[TRAJ]` | the highest speed of the tool on a diagonal, mm/s | 340 |
| `MAX_LINEAR_ACCELERATION` in `[TRAJ]` | the same for the acceleration, mm/s² | 3400 |
| `MAX_LINEAR_JERK` in `[TRAJ]` | twice the jerk of the axes, so that only their own limits count | 100000 |

Close the other LinuxCNC and start yours:

```
cd ~/linuxcnc-tp3
. scripts/rip-environment
linuxcnc ~/linuxcnc/configs/my-sim/axis_mm_tp3.ini
```

Run a short program in it. **It is right when** its [log](#7-read-the-log) says `ran to its end` and three times 0.

**You have a simulated machine of your own already?** Work on a copy of its file. `TPMOD` and `PLANNER_TYPE` go into the section `[TRAJ]` that is there; if one of them stands there already, change its value. `HALFILE = tp3.hal` goes into `[HAL]`, behind the other `HALFILE` lines. Every axis and every joint needs a `MAX_JERK`:

```
[TRAJ]
TPMOD = tp3mod
PLANNER_TYPE = 1

[HAL]
HALFILE = tp3.hal
```

We made the usual mistakes on purpose, to see what happens:

| What is missing or wrong | What you see |
|---|---|
| `HALFILE = tp3.hal` | no program starts: `move refused: nothing heard from the program tp3planner yet (lib/hallib/tp3.hal starts it)` |
| `TPMOD = tp3mod` | LinuxCNC closes again. The terminal says `tp3: the realtime part tp3mod is not loaded. Is the line TPMOD = tp3mod in [TRAJ] of the machine file?` |
| `PLANNER_TYPE = 1` | everything runs, but without any jerk limit: hard starts and stops. A message in the window says `the jerk limits of this machine file do not count, because PLANNER_TYPE is not 1` |
| all lines with `JERK` | the same. The message says `this machine file has no jerk limit: the axes start and stop hard` |
| `SERVO_PERIOD = 1234567` | LinuxCNC closes again: `cannot be used: whole microseconds from 100000 to 2000000 ns, 62500 or 333333` |
| `BASE_PERIOD = 30000` with `SERVO_PERIOD = 1000000` | no program starts, the message names values that fit. Write 50000 |
| a value that does not exist, for example `STOP_EVERY = ALWAYS` | LinuxCNC closes again: `must be DISCREPANCY or PERIOD` |

LinuxCNC closes without a word? Start it in a terminal: the reason stands there.

## 5. Find your values

**The tolerance comes from the part, the jerk from the machine.** Four steps:

**Step 1: the frequency of your machine.** Every machine shakes for a moment after a sudden change, a light router slowly, a heavy mill fast. The number of swings in a second is its frequency. You find it on your real machine, with the LinuxCNC that drives it today, not with tp3:

- Look at a wall just behind a sharp corner. Often you see fine waves. Frequency = feed in mm/s ÷ distance of the waves in mm. F3000 is 50 mm/s; waves of 1 mm are then 50 Hz.
- Or put an acceleration sensor on the spindle, move an axis quickly, stop, and count the swings.
- Nothing known? Begin with 25 Hz. That is careful.

**Step 2: the jerk.** In mm/s³: frequency³ × the vibration you accept in µm ÷ 25. With 25 Hz and 10 µm that is 6250, with 50 Hz and 10 µm 50,000. Or read it here:

![Which jerk fits a machine, by its frequency and the vibration it may have](.github/tp3/which-jerk.png)

**Step 3: the acceleration.** Keep the value of your machine. With little jerk a higher one brings nothing on short ways: the axes never reach it.

**Step 4: the tolerance.** It stands in the program, in front of the cut that it is for. All lengths are in the unit of the program, mm here:

| For | Write | Why |
|---|---|---|
| roughing | `G64 P0.05` | fast round corners |
| most work | `G64 P0.02` | with short lines this saves most of the time there is to save |
| fine work | `G64 P0.005` to `P0.01` | close to the path, slower |
| the points of a CAM program have to count | `G64 P0.02 Q0.002` | without `Q` LinuxCNC leaves out points, and the path can be up to twice `P` away from them |
| sharp edges | `G61.1` | stops at the end of every line |
| a turning axis takes part | `G64 P0.02 E0.1` | `E` is its tolerance in degrees. Without one, here or in the machine file, the axes stop again and again |

Then run your own program in simulation and look at the time in the [log](#7-read-the-log). Change **one** value, run it again, compare.

| You want | Change this first | Then this |
|---|---|---|
| less time on a CAM program with short lines | tolerance, up to `P0.02` | more jerk |
| less time at sharp corners | tolerance, `P0.05` to `P0.1` | more jerk |
| less time on long smooth ways | feed (F), feed slider | |
| less vibration | half the jerk: about half the vibration | less feed on tight curves |
| corners closer to the path | smaller `P` | `G61` |

**One program, both at once: roughing fast, finishing calm.** In a machine that is made for it the program chooses itself: `M287 P1` for roughing, `P2` in between, `P3` for finishing. The example, with buttons and a tab, in the same terminal:

```
linuxcnc configs/sim/axis/axis_mm_tp3_setups.ini
```

Open `nc_files/tp3/rough-then-finish.ngc` there and watch the tab "Setups". [How to take it into your own machine](configs/sim/axis/tp3_setups/README.md).

## 6. While a program runs

With limited jerk nothing happens at once. This is how it looks when everything is right:

![Speed of an axis while somebody presses Pause, Resume, moves the slider and presses Stop](.github/tp3/what-is-normal.png)

| You do | What is normal |
|---|---|
| Pause, feed 0, Stop | the axes stop on the path. From 20 mm/s it took 0.09 s and 0.9 mm here; at a higher speed or with less jerk it takes longer |
| drag the feed slider | the new speed came after 0.1 s here. The last value is never lost |
| Run after a Stop | LinuxCNC begins at the start of the program again |
| a limit is lowered by HAL | the axes stop, mostly for about 0.1 s, and go on with the new limit |
| a thread or a rigid tap runs | it is finished first, then a Pause or a feed of 0 counts, as in LinuxCNC |

**Stop is the stop of a program, not an emergency stop.** An emergency stop has to be hardware.

You want to watch it? In AXIS: Machine, Show Hal Configuration, Pins, `tp3`. `tp3.ready` and `tp3.running` say what it does, `tp3.faults` and `tp3.warnings` count. `tp3.reserve-ms` shows how far the calculation is ahead: 15 or more is good, below 5 the PC is too slow for this program.

## 7. Read the log

Every program writes its own log, a text file in the folder `linuxcnc/tp3-logs` in your home folder. The name begins with date and time, so the newest stands last. The first lines are for you:

```
started      2027-01-01 11:06:36 EST
machine      LinuxCNC-HAL-SIM-AXIS mm, planner tp3, unit mm, kinematics trivkins, servo period 1000000 ns
setup        1 (a broken rule stops the program)
sliders      feed 100 %, rapid 100 %

RESULT       ran to its end; the last motion was at line 17, the last line with motion in the file is 17
time         82.2 s
counted      faults 0, steps refused by the checker 0, reports of the checker 0
reserve      at least 23 ms of calculated motion were left when the next came
```

| Line | Good | Not good |
|---|---|---|
| `RESULT` | `ran to its end` | `STOPPED on a fault`: the reason stands above it. `stopped by the operator, or by LinuxCNC after an error`: somebody pressed Stop, or there is a mistake in the program |
| `time` | the real time of the program. Compare it after every change | |
| `counted` | three times 0 | anything else: please [tell us](#10-tell-us) |
| `reserve` | 15 ms or more | the smallest amount of ready motion that was left. Below 10 ms the PC has to work hard. Below 5 ms it is too slow for this program, the axes can stop for a moment |

`setup 1` has nothing to do with roughing and finishing: it is how strict the checker is. All lines below `All messages of planner and checker` are for us, when something has to be found.

## 8. When something is not right

| What you see | Why | What to do |
|---|---|---|
| `linuxcnc: command not found`, or another LinuxCNC starts | the terminal does not know the folder yet | `cd ~/linuxcnc-tp3`, then `. scripts/rip-environment` |
| a window asks `LinuxCNC is still running. Restart it?` | only one can run at a time | close the other one first. It is not there any more? Answer Yes |
| the message `tp3 is a test release, tried on simulated axes only` | it comes at every start | nothing |
| two lines `ERROR: command ... timeout` at the start, then everything works | LinuxCNC waits only 1 s for the realtime part | `COMM_TIMEOUT = 5.0` in `[EMCMOT]` |
| hard starts and stops | `PLANNER_TYPE = 1` or the jerk lines are missing | see [step 4](#4-your-own-machine-simulated) |
| the program is much slower than the feed says | corners and curves set the speed, or the lines are very short | tolerance first, then jerk: [step 5](#5-find-your-values). Lines below about 0.01 mm: a small `Q`, for example `G64 P0.01 Q0.001`, or a larger distance between the points in the CAM system |
| `this PC is slow for this program` | tp3 calculates with less work now. The motion is a little less smooth | nothing, or as in the next line |
| the axes stop for a moment again and again, the terminal says `motion data came late` | the PC does not keep up | close other programs, or switch to light mode: `[TP3]AXIS_LIMITS = 0` in the machine file, or `halcmd setp tp3planner.axis-limits FALSE` while LinuxCNC runs. It needs less computing; the program can take longer |
| the axes stop at every corner with a turning axis | no tolerance for it | `G64 P0.02 E0.1` |
| the tool nearly stands for seconds at a line that moves only A, B or C | LinuxCNC counts F in degrees per minute on such a line: `F80` is 80 degrees per minute | inverse time feed (`G93`) in the CAM system, or a larger F on this line |
| `planner fault` and a number | planner or checker could not go on | run the program again. Does a message say that planner or checker has ended? Close LinuxCNC and start it again. It comes back at the same place? Please tell us |
| after a jog no program starts: `Ignoring task mode change while jogging` | LinuxCNC's jog has not ended | press Esc |

Nothing fits? The [known issues](KNOWN-ISSUES-tp3.md) are the longer list.

## 9. Update, other planner, remove

**Update:** close LinuxCNC, then

```
cd ~/linuxcnc-tp3
git pull --ff-only && bash scripts/tp3-install "$PWD"
```

Your own machine files in `~/linuxcnc/configs` stay as they are. What is new stands on the [front page](.github/README.md#what-is-new).

**LinuxCNC's own planner for a part of a program:** `G64 R1 P0.02` in front of it and `G64 R3 P0.02` behind it, then tp3 drives again. The axes stand for a moment at each change. Without the `R3` it stays so, also for the next programs, until LinuxCNC is started again.

**LinuxCNC's own planner for good:** take the three lines of [step 4](#4-your-own-machine-simulated) out of the machine file, or put the old values back.

**Remove it:** delete the folder `linuxcnc-tp3`, `linuxcnc/tp3-logs` with the logs, and your copies in `linuxcnc/configs`. The packages of Debian stay.

## 10. Tell us

One command packs everything into one ZIP file. It sends nothing:

```
cd ~/linuxcnc-tp3
. scripts/rip-environment
tp3-report
```

It takes the newest log. For an older one type its path behind it. LinuxCNC does not even start? Type the path of your INI file behind it.

It prints where the file lies, and a text with three empty points: what you expected, what happened, and the message on the screen. Fill them in and send text and file to the [LinuxCNC forum](https://forum.linuxcnc.org) or as an [issue](https://github.com/greatEndian/linuxcnc/issues), one for each problem.

Everybody can read a report. Look into text and file before you send them. `tp3-report --without-program` leaves out your program and its name.

It also helps to hear that something works: your PC, your kind of machine, the program, and the time against LinuxCNC's own planner.

## Words

| Word | What it means |
|---|---|
| planner | the part that decides how fast the tool goes at every place of the path |
| jerk | how fast the acceleration may change. Little jerk: soft starts and stops, little vibration, a bit more time |
| tolerance | how far the tool may leave the path to round a corner |
| servo period | how often the axes get a new position: 1 ms = 1000 times a second |
| realtime | the part of LinuxCNC that has to be ready in every servo period, whatever else the PC does |
| machine file, INI file | the file that describes the machine: axes, limits, screen |
| HAL | the wiring inside LinuxCNC: pins, and signals between them |
| AVX2 | instructions of newer processors, like FMA. tp3 uses both where they are there. Without them the same calculation takes a little longer |
