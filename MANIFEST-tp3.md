# tp3, a split trajectory planner for LinuxCNC: manifest of the test version

**Simulation only.** tp3 was tested on simulated axes. It has never moved a real machine. Do not connect it to one.

## What it is

LinuxCNC's own planners calculate the motion inside the realtime thread. tp3 splits the work:

| Part | Where it runs | What it does |
|---|---|---|
| `tp3planner` | an ordinary process | reads the program ahead and calculates the motion with limited jerk, a complete stop behind every step |
| `tp3chk` | a second process | checks every step and every stop on its own |
| `tp3mod` | the realtime thread | carries out only what has been checked; in the default setup a broken rule of the checker ends the program with the stop that is stored. Should that stop be missing or damaged, the axes brake by a simple rule of their own |

On threads (`G33`, `G76`) and rigid taps the path and its limits are calculated and checked in advance. How far the axes are on it follows the spindle in every servo cycle, as in LinuxCNC; there are no steps and stops stored in advance.

Five things tp3 does not drive: probe moves (`G38.2` to `G38.5`), a rotary axis with a locking indexer, moves in joint space (`G53.4` to `G53.7`, also `G53.1` and `G53.3`), moves of several axes of which one has another `[AXIS_x]TYPE` than its letter usually has, and what a program gives to LinuxCNC with `G64 R0` or `G64 R0.1` to `R1`, up to the next `G64 R3`. There LinuxCNC's own planner drives, inside the same module. The two change only at a standstill. In these parts it is as in LinuxCNC: no stop stored in advance, no second check.

`tp3log` writes one log for every NC program, `tp3-report` packs a report.

## Origin and licence

- Built on the main stream of LinuxCNC, commit 183369e52b6361abc377fe79a9d0750d68629a97 of 2026-12-25.
- GNU General Public License, version 2, as LinuxCNC. There is no warranty.
- Parts of the geometry, the blends, the limit projection and the spindle follower come from tpnext by Luca Toniolo (grandixximo/linuxcnc, branch tpnext-ma, 7e141aae4d). `G64 E` is based on commit e66b5f0a69 by the same author. The files name them.

## Build and start

Step by step, with pictures: [`GUIDE-tp3.md`](GUIDE-tp3.md). In short:

On Debian 12 or 13, on a 64 bit PC. The commands install the packages that the build needs. LinuxCNC itself is not installed: it stays in the one folder `linuxcnc-tp3` and is started from there. About 1.3 GB are downloaded; have 5 GB of free disk space. If the answer is `sudo: command not found`, type as root `apt install sudo`, then `adduser YOURNAME sudo`, and log in again. On other processors, and with RTAI, this branch builds LinuxCNC without tp3.

```
sudo apt update
sudo apt install git build-essential
git clone -b tp3-test --single-branch https://github.com/greatEndian/linuxcnc.git linuxcnc-tp3
cd linuxcnc-tp3
./debian/configure no-docs
sudo apt build-dep .
cd src
./autogen.sh
./configure --with-realtime=uspace
make -j4
cd ..
. scripts/rip-environment
linuxcnc configs/sim/axis/axis_mm_tp3.ini
```

The same with one script. It takes a fresh Debian to a finished build in the folder `linuxcnc-tp3` of your home folder and asks for your password when packages have to be installed:

```
wget https://raw.githubusercontent.com/greatEndian/linuxcnc/tp3-test/scripts/tp3-install
bash tp3-install
```

You have an older build of this branch: in its folder type `git pull --ff-only`, then `bash scripts/tp3-install "$PWD"`.

In a new terminal go to the folder `linuxcnc-tp3` and type the last two lines again. Only one LinuxCNC may run at a time. A second example, a trunnion with five axes: `configs/sim/axis/vismach/5axis/table-rotary-tilting/xyzac-trt-tp3.ini`. A third shows how drives that answer late are told in advance what comes (feedforward): `configs/sim/axis/axis_mm_tp3_servo.ini`; its HAL file `lib/hallib/tp3_servo_example.hal` explains the signals.

## Switch it on in your own simulated machine

```
[TRAJ]
TPMOD = tp3mod
PLANNER_TYPE = 1

[HAL]
HALFILE = tp3.hal
```

All your own lines stay. If `TPMOD` or `PLANNER_TYPE` is already there, change its value instead of adding a second line. `HALFILE = tp3.hal` comes after the one that loads `motmod`. Take the lines out again, or put the old values back, and LinuxCNC's own planner drives as before.

| Word | Meaning |
|---|---|
| `[AXIS_n]MAX_JERK`, `[JOINT_n]MAX_JERK`, `[TRAJ]MAX_LINEAR_JERK` | the jerk limits, in units per second cubed; the lowest one counts. Write it at the axes and at the joints: where a limit stands only at a joint, or is lower there than at its axis, tp3 looks at the joints along every move and uses one common limit. In our tests a milling program full of curves took twice as long then. The one of `[TRAJ]` holds along a line, and in curves for each axis: with the same value as for the axes a diagonal line starts and stops more gently than the axes could. Set it to about twice the value of the axes if only their own limits shall count |
| `[EMCMOT]SERVO_PERIOD` | in nanoseconds: a multiple of 1000 from 100000 to 2000000, or 62500, or 333333. Any other value is refused at the start. The short ones need a realtime kernel and a fast PC |
| `[TP3]ANGULAR_TOLERANCE` | tolerance of the turning axes in degrees when the program gives no `E`. Without any, the axes stop at every corner where a turning axis changes its speed |
| `[TP3]DISCREPANCY_TIME` | the discrepancy time of your safety system in milliseconds: how long it waits before it acts by itself. After a Stop or a Pause the axes begin to stop within a few milliseconds, or at the latest after this time when you choose `STOP_EVERY = DISCREPANCY`: first they give up their acceleration, then their speed. 26 stands in the example machines. A longer time changes nothing, because tp3 never waits longer than that (27 ms with a servo period above 1.5 ms). The shortest is 3 ms, or 4 with a servo period above 1 ms; a shorter one is refused at the start. It does not count for threads and taps, which follow the spindle, nor for the moves that LinuxCNC's own planner drives |
| `[TP3]STOP_EVERY` | `PERIOD` (default): a braking track is calculated behind every step of 1 ms. `DISCREPANCY`: one for every discrepancy time. That needs about 20 % less computing on average in our tests on PCs with four cores and more; on one with two cores it needed more, but in larger portions: on smooth curves at high speed the machine shakes more, and on a PC that is too slow for a program the data come late more often, not less. Another word is refused at the start. The HAL pin `tp3planner.stop-every-period` starts with this value (true = every step) and changes it while a program runs |
| `[TP3]BEND_MOTION` | what happens on arcs and helices that are longer than the way tp3 looks ahead. `CALM` (default): a small reserve of speed keeps the motion even. `FAST`: without that reserve; in our tests a full circle took up to 2 % less time, a helix 6 % less where one axis has half the limits of the others, and on these curves the machine shook 1.5 to 4.5 times as much. Another word is refused at the start. The HAL pin `tp3planner.calm-motion` starts with this value (true = calm) and changes it while a program runs |
| `[TP3]POLE` | `creep` (default): a move close past a pole of the kinematics runs as slowly as the joints need it; `refuse`: it is refused with a message |
| `[TP3]AXIS_LIMITS` | `1` (default; on a PC with two processors and without AVX2 the default is `0`): where curves and corners set the speed, a part of the program keeps the limits of every single axis along the real path, not one common limit. It gets faster; path tolerance and limits stay. `0`: never. It needs a machine whose joints are its axes. The HAL pin `tp3planner.axis-limits` starts with the value the planner has taken (true = axis by axis where allowed) and changes it while a program runs: a change counts from the next start out of standstill that is not prepared yet. |
| `[TP3]BLEND_SHAPE` | the curve of a rounding between two lines: `q7f` (default) and `h7` have no step in the jerk where they begin and end, `q5f` and `h5` none in the acceleration; `q7f` and `q5f` choose their length for each corner |
| `[TP3]SHORT_LINES` | `1` (default): many short lines in X, Y and Z become one curve inside the tolerance. `0`: every corner is rounded on its own |
| `[TP3]TANGENT_TOLERANCE` | how far the axes may leave the path where it has no corner but its curvature jumps (a line into an arc), in units of the machine; without the word it is the `P` of `G64` |
| `[TP3]CYCLE_LIMIT` | only with `tp3-rt-limit.hal`: the longest realtime cycle of tp3 that you allow, in nanoseconds. There is no default: with that file it has to be given |
| `[TP3]OVERRIDE_PERIOD` | a slider that is dragged (feed, rapid, velocity; also `M52`) gives the motion a new value at most this often, in milliseconds, 0 to 1000. The newest one counts, and the last one is not lost. 0 %, Pause and Stop never wait. Without the word it is half of `[DISPLAY]CYCLE_TIME`, at most 1000, and 75 if that is missing too. `0`: no such wait |
| `[TP3]LOCK` | `1` (default): with a driver for real hardware loaded, the machine stays off as long as this PC is not ready for it, see "Prepare a PC". `0`: no such lock |
| `[TP3]LOG`, `LOG_DIR`, `LOG_KEEP` | logs: 0 for none; their folder (`linuxcnc/tp3-logs` in your home folder); how many stay |
| `G64 P0.01 E0.1` | a rounded corner stays within 0.01 of the programmed path, A B C within 0.1 degree. One curve through many short lines in X, Y and Z uses that on both sides of them. LinuxCNC itself joins lines and small arcs that lie within `P` (or `Q`, if given) of one straight line before that, for every planner: a point of the program can be up to twice `P` away from the path. A small `Q` keeps the points: `G64 P0.05 Q0.005` |
| `G64 R3` | what follows is driven by tp3. A machine with tp3 starts with it, so a program needs the word only behind another `R` |
| `G64 R0`, `G64 R0.1` to `R1` | what follows is driven by LinuxCNC's own planner, as in LinuxCNC: without a jerk limit, or with one, where the number is the part of the possible corner speed that it uses. It stays so until `R3` comes or LinuxCNC is started again, also for the programs behind it. With `PLANNER_TYPE = 0` tp3 drives without a jerk limit from the start and after `R0`, and with one after `R3`. In the first versions of this branch `R0.1` to `R1` meant tp3: write `R3` there. |
| `G64.1 P2 Q5` | rounding by distance: at most 2 before a corner between feed moves, 5 between rapid moves |
| `M54 P1`, `P2`, `P0` | with cutter compensation the feed on arcs is that of the cutting edge: all arcs, inside arcs only, off |
| `G33 D`, `G76 D` | start angle of a thread in degrees, for several starts |
| `G96` | constant surface speed. On rapid moves (`G0`) the spindle gets the speed of the place where they lead, up to eight moves ahead, as soon as the first one begins; in a cut the speed belongs to X, as in LinuxCNC. LinuxCNC's own planner (`G64 R0` to `R1`) follows X on rapid moves too |
| `G95` | feed per revolution. It needs the measured speed at `spindle.N.speed-in`, in revolutions per second. A straight cut that stands alone between two stops follows it in every servo cycle, with limited jerk. In a contour tp3 works the motion out ahead, so it uses the speed that the spindle will have when the tool gets there: the measured one, carried on by 39 ms, always between the measured and the commanded speed; a changed speed of the spindle is taken over every 8 ms. A measured speed of 0 for at most 1 ms counts as a gap in the signal; the speed is the mean of the good readings times their share of the last 64. `OVERRIDE_PERIOD` does not count in moves with `G95` |
| `M287 P1` to `P9` | chooses a setup, for example roughing, semi-finishing or finishing: a percentage of the acceleration and the jerk of the machine file, never above them. Only with a machine file that has it: `configs/sim/axis/axis_mm_tp3_setups.ini`, or your own with the folder `tp3_setups` copied beside it |

## Prepare a PC

`bash scripts/tp3-machine-setup --plan DIR` reads a Debian 12 or 13 PC and writes a plan into `DIR`; it changes nothing.
Read `DIR/plan.txt`; `sudo bash scripts/tp3-machine-setup --apply DIR` carries it out and `--undo` takes it back.
Did you prepare your PC with this script before 30 December 2026? Then run `--undo` first and plan and apply once more.
Restart, then `bash scripts/tp3-machine-check` says what is still missing. With the HAL file `lib/hallib/tp3-machine.hal`, a
`HALFILE` after `tp3.hal`, planner and checker have to run at the moment when the machine is switched on, broken rules stop the program,
there is a realtime kernel, four processor cores, two of them isolated, realtime priority and locked memory; the window
says what is missing.
For smooth motion the servo cycle, the planner and the checker need a core each; on a PC with four cores or more `tp3-machine-setup` isolates three.

If a driver for real hardware is loaded all the same (a fieldbus, a motion card, the parallel port and others), tp3 looks at the PC when
the E-stop is released (F1). As long as it lacks one of these things, the machine stays off; if F2 was faster than this
look, it goes off again as soon as the axes stand and no program runs. A message says what is missing. On a desktop a
window says it too and, where a setting can help, offers the script: `bash scripts/tp3-machine-setup --offer` shows its
plan first and changes something only after you have typed `yes`. A machine that is on stays on when planner or checker
ends: the drives hold the position, no program runs any more, and the window says so. A simulation, without such a driver
and without `tp3-machine.hal`, is not touched. If your HAL files use `motion.enable` themselves, put the pin
`tp3.machine-ok` into that chain.
If the helper `tp3log` is ended by force (`kill -9`, or because the memory ran out), the signal keeps its last value and
no log is written any more. A running program goes on; if the planner ends too, the axes stop by themselves after about a
second. End the program and start LinuxCNC again.
These steps do not change what tp3 is: a test release for simulated axes. Do not connect it to a machine.

## Report a problem

First look into `KNOWN-ISSUES-tp3.md`. Then:

1. Type `tp3-report` (in a terminal in which `. scripts/rip-environment` was called). It packs one ZIP file: the newest log, the messages at the start, the INI file with the HAL files, tool table and parameters beside it that it names, and the NC program. It sends nothing. It prints where the file lies, what is in it, and the text for your report.
2. Open an entry at https://github.com/greatEndian/linuxcnc/issues, one for each problem. Paste the text, fill in what you expected, what happened and the message on the screen, and drag the ZIP file into the window (up to 25 MB).

A report is public: everybody can read your INI file and your NC program. Look into the text and into the ZIP file before you send them, also with `--without-program`.

| Case | Command |
|---|---|
| an older run, or another folder in `LOG_DIR` | `tp3-report ~/linuxcnc/tp3-logs/NAME.txt`, with the path of that log |
| LinuxCNC does not start | `tp3-report your.ini` |
| the NC program is confidential: it and its name are left out | `tp3-report --without-program` |

## Files

| New file for a PC with `tp3` | What it is |
|---|---|
| `lib/hallib/tp3-machine.hal` | HAL file: the machine can be switched on only while `tp3.machine-ok` is true |
| `scripts/tp3-machine-setup` | plans, applies and takes back the settings of a Debian PC for realtime work |
| `scripts/tp3-machine-check` | reads a PC and says what is ready and what is missing; changes nothing |

New files with their SHA-256, then the files of LinuxCNC that were changed.

```
832517a0ec2683b6938d7790dad160056446a74922c9a08ffd31a97dc26fe9eb  .github/README.md
20220d5f1ee41405914ee3f0a090b5bcb5abc53256417e1def121ebab1b739b3  .github/tp3/acceleration.png
f1b4342cbed42493676967c90921950f32e966608c7eabe2956075e21043bfc7  .github/tp3/axis-limits.png
9aa4230ab1ad243a56d3eeb6c1ce370a9bc32ceb1d29b2b2292a605fee66d9af  .github/tp3/calm-curves.png
c59fe7b3b4e60c4ec89459bde76f35b9ac662c6f75cd41ed37389a408301ea4b  .github/tp3/computing-by-pc.png
6fa9a78f03ca41cc635a920784c4fb2764f0deec8cf5ed4949f5dacbe940f002  .github/tp3/corner-time.png
b28214638f146a031ab879e583909f85b100f7130523c36d70d299b705c1801f  .github/tp3/corner-words.png
79c93c68d380f1968e9e5ee44258200a8717fa5ec2d764aa7b59c3b6ba7dc39e  .github/tp3/feed.png
f043c34483fc5bb8beece25714ad93ff014e2ee855076883c6c48320e7ff63e4  .github/tp3/first-program.png
1a9e4a021f88886fa9b97fa29969bea01d7e4221cb83e57506bf2d64a01febd5  .github/tp3/how-it-works.png
db27a2d8f6c2644b19e864a05790d76fe6b61a1ec4c1fc8d849ebb38bbd922b4  .github/tp3/jerk-and-tolerance.png
e78b64deaf6b46bf784fe37a145ace4f41afabcd7ed8f74ab20afcacc68f8c68  .github/tp3/jerk.png
6a7fc0765a5c90ec1c93dc3a02b98f704c0d763742154b175b0b5ac7b78ced3b  .github/tp3/lathe-chip.png
6b73d2b261318699d8f3ff389e7e8bd3c66608549d4e597365903d573c61c8dd  .github/tp3/lathe-ramps.png
e133caee19e307ff1ac4ac4796a87db6942d9e160e388b2c1d1ef0d69006f1cf  .github/tp3/lathe-sudden.png
9aa60753db37d10015b99306b7a8305ac2d51348704471ab671156bbd2e5cfbd  .github/tp3/light-computing.png
5ece66661ea0daad5cb8df748433eb4440afaa29880a17f0f60c4a4c7e5398b6  .github/tp3/light-mode.png
efb4786d96fd014a66237b678ef0d34135765f85b9cc57718e91eb1e62bbee66  .github/tp3/light-over-the-limit.png
dbd6c16bc3515eebe44709e1bfd7ed8fa0785888e952cce60fd16463b52436f1  .github/tp3/light-two-stops.png
b509b6b337fc06bd778cb09e85f08d9866b098be5483f11df788df23ae598a35  .github/tp3/setups-in-axis.png
8c53ed8fbc65a1865a73babfb614539c20874376025f156e40da70b161c237e2  .github/tp3/slower-pc.png
9161453c343fd04deef231dd909e52dd4be627f7d0716a46815e54095870fb12  .github/tp3/stored-stop.png
2d819ba356bcab3364ca565a7854e37d3ac5d632dfb06a63226386f3d9c93873  .github/tp3/three-setups.png
99087e1083b0785c3f4f363bc7d5e48ee342ad874ce81b0e7764f253eb0202e3  .github/tp3/time-saved.png
35851c69117b82aa763c0bd9625a1d4248108c4a896e268a7c292ee7929920a9  .github/tp3/tolerance.png
87a05dee7dd28db5fc1fa9d28965be12139b98f3531fe4a69f11749f84d8017d  .github/tp3/what-is-normal.png
d75bb180aca916737fbcb21c6fb9880e7511895addb8c42606004b0f774612a3  .github/tp3/which-jerk.png
d8d65c6883858e81cf90007c2e45afbc4e244766ecd1216ca9d9b5e4183dfa7a  GUIDE-tp3.md
25f4a3838d20cd8da374a426ab38605a7bf774f15e7be30dea7007281c5a220a  KNOWN-ISSUES-tp3.md
c29bad38682bdda5fc7be90972555dd3d09d34773f6046424ad88e8713da0a35  REPORT-tp3-small-PCs.md
9a446faaa1d99f67298cb593ab07954c4e83be05f062f7139e1752f546f9e6d4  configs/sim/axis/axis_mm_tp3.ini
34933fb7f8e273a1b08915230dcba194df526de74c223e649696e84b97abdf47  configs/sim/axis/axis_mm_tp3_servo.ini
f1d7338d4d8278c48e326bf7ae3a224d18034d5f237e9b3712cecac2aaef2f1f  configs/sim/axis/axis_mm_tp3_setups.ini
df57db02c7ae6fdbf8e03b6fef211ca8b9a2830d4923794f89db7bb42a4d76f2  configs/sim/axis/tp3_setups/M130
ee917f7658ffc6de95081474f28a5166e52e04ba51baa4b5320da564535129e3  configs/sim/axis/tp3_setups/README.md
91a0cded447a41ef668d38914fec181664355a2a3d214d43cd975c1e9272a566  configs/sim/axis/tp3_setups/dynamics
e7d06e130a646bf40d217c022e7eee116e909aacf1660f9c76091213fed449db  configs/sim/axis/tp3_setups/dynamics-panel.hal
d572fb721709550e736ddcd34a2b69ff71f4b99482580d98d6961ee8179860e0  configs/sim/axis/tp3_setups/dynamics-panel.xml
7eb61d2bbd958e84a6a066acd133e1e5a7a3b905f6dd64809685eccf9290d098  configs/sim/axis/tp3_setups/dynamics.hal
d1781145fb5709e955dcde08630c55b6405695915893ce215ebcdf54ad5ef63d  configs/sim/axis/tp3_setups/m287.ngc
7d121b9e601b18006c3d49ac3266d04476746aa5ba4fd091df35123f96355e6a  configs/sim/axis/tp3_setups/remap.py
be13e561b42d7d975b685475caf3428700dd3910672c0b3549d74194fadb3dd1  configs/sim/axis/tp3_setups/setups.py
f4c305291d84cc11a14daae9d30e0bbacdc425df431ce1fd76e2e4477acc7033  configs/sim/axis/tp3_setups/toplevel.py
cd9a3c53b5118143e777c4a4008a5d7d6ccc564b0335110ae974bd8301b7ff25  configs/sim/axis/vismach/5axis/table-rotary-tilting/xyzac-trt-tp3.ini
d040fd19e1dfe59cead97e0be6cb039700ebf241796df6634e22580dcaa39d00  lib/hallib/tp3-development.hal
3aa15e459a3882b9257b8400390c0aec47559336329c47fe3f27fe5ded1553c7  lib/hallib/tp3-machine.hal
84153e7079d063c5e4e986e42dcd40c0795edf949801a676e397f5d1cdc5de13  lib/hallib/tp3-rt-limit.hal
08f4c9f65de941ad4a2c503c9bba6aea7e2d9fe327a0f39fc392a429d993fbc8  lib/hallib/tp3.hal
e68c09832b468d4f8b7dc0cc92fca76e73756441c0173ec534f34f7157c36e78  lib/hallib/tp3_servo_example.hal
71dcd49438ccf3650f338c1f657a8dd9f8faec9f29c4415b7318dc84d9508e13  nc_files/tp3/README.md
c0d73db7a6a578e96d98d9909b56f011a64d1b46f6ecacc7411adc0b8a599109  nc_files/tp3/adaptive-milling.ngc
b5fd9188bde7e1d1547395498bae2e5b4138288c9ea89df3664f408e57a38053  nc_files/tp3/arcs-and-lines.ngc
a8ebf2eddc6756fe31a808029b157b808cc61de7d180d1cfcaa2c2a1e16f9d7b  nc_files/tp3/circle-of-short-lines.ngc
866bc80638567ff795c4ff2ad3b76166ee50ac8a81c2350e5674b645880b892c  nc_files/tp3/corner-angles.ngc
a71b45dc00838a5090a8307afd0ab82168691b7eb4e1dcc2f9e38030ed78544f  nc_files/tp3/fine-spiral.ngc
e796205b761c564a05a829a1379f0abc5184a4a0e6320d2ae9a5b11ffeecd7e7  nc_files/tp3/helix.ngc
158be3d174281aebdc6c3f033fa0d5e9dc795b66a25a4fa3081f85ea0331f472  nc_files/tp3/one-corner-six-words.ngc
116cb1a60e09099aa43901846823a0c4e5a01147a6f88dd26050a38a0ef3b30c  nc_files/tp3/rosette.ngc
7cc713fc8cec67d492ef9dc2fb7785ea619efe0f498685e42e1acf9929c7c480  nc_files/tp3/rough-then-finish.ngc
638492aeeb53cf33d4644cad390d406368a03dd6a796799a84b0d249187f68d8  nc_files/tp3/slot-around-a-cylinder.ngc
5c1c3ba793cba19069954b8422df2b2b16315f4e36123846e3f208214639dbe9  scripts/tp3-install
3261504dbccde9ba233c22c8af47e42af45522d146e96794ee8dd53cf3b957b3  scripts/tp3-machine-check
3a7984184da94dc244fb4e10737ea2aaeae193ca2f19eb279b5901d49859696b  scripts/tp3-machine-setup
fe935f6a712dfca5078abab44a712b32f9b01bd766d73ca1a9c0689ae3f926e1  scripts/tp3-report
215ae30f52e4f4489089e84e79762506cb187bcfbb2810755c988e237d8f71e9  src/emc/tp3/Submakefile
ffbf7421efcf2cff7395009a0bd459bbeb4f3f1b94a74ece0c0e035b3217715d  src/emc/tp3/axjudge.h
b82968b0dd19bc9a3aea07a93e3f0a9c24c237f2763bf521f9d4a60a904f89b5  src/emc/tp3/stk_tcq.c
e6a4ec125b0ba744dbf63adaabd262ecac098b589c32d2f94f3a9704144761a5  src/emc/tp3/stk_tp.c
5188d1ff1418f0499e5e22bf16e3b539f46fbaf69a0fdadbe23f6b210d7f18f3  src/emc/tp3/tp3_attempt.h
7dc491c2ba47471bfe85fb7d443fec872bf08ad3d2b3efa7413262619f618010  src/emc/tp3/tp3_blend.c
8c93c0408b04f74acc1aeebdb0e94f7b5f03abd232b467678611a06c049e818b  src/emc/tp3/tp3_blend.h
6aabbfe96444ce0082a33fd8b303c54e87c4c0a57b88aca44222ee93d48024a1  src/emc/tp3/tp3_cold.h
5ce2db99cd8c31d73a3de36c07b2cecebf3fe2034263ff4d14b72e7e21131c88  src/emc/tp3/tp3_cpu_list.h
2137fa577b07c3a0e9d65a3995db1e6c2743f9e4a9cac6b191ffebe699c78387  src/emc/tp3/tp3_exec.c
1a89cb5c8883330a5c037e6cfec803eb00398d1ff08102b7400dbd4f693a266a  src/emc/tp3/tp3_exec.h
b5659e8212e4062481604e88c4d520787e7fc0a233b45c9d8c6f4a0a0d93f1ea  src/emc/tp3/tp3_frame.h
178792018d220588e4e4299c750f3a83b875da603641ecd48408269a810b5312  src/emc/tp3/tp3_governor.c
3234c577cb99109f97279f5e54442f507e7ea86db8ac1a1f715b676f3a0ef47e  src/emc/tp3/tp3_governor.h
d29ab43fdaa8ef392b9a3453187d88afb1bc91efc43eed37c5916e8b6610adbd  src/emc/tp3/tp3_hrule.h
8ec874e27ca8ff4c2bdd00d1571c707ce1188a1c2ba743d70e12c3cd8e9dde92  src/emc/tp3/tp3_ini_period.h
48b84254ae5b48001fe620ed893a737b64a3fa4d973d6b37cbe1dd70b1057166  src/emc/tp3/tp3_jobid.h
8b16212a4f67444277e727b5adee826dc0dfe701355041d91ba9b18f5c6f495f  src/emc/tp3/tp3_k7rup.h
cbdffb47ce427891fdc01d73ae714b8d45c7e7f6fb6b76b27182e1a1556bab14  src/emc/tp3/tp3_keep.h
4dc29267e47c02884b87f80fb66d3f2b637b8b53e8f50c9efe3ef5ca2d39dada  src/emc/tp3/tp3_kins.c
de2621011ede3a58b8f3b320309d83106215ceea567c29b645e872e857775358  src/emc/tp3/tp3_kins.h
d22a701dbb71215e9ab98143be9fad8dbe433fc6f4d19ffe0db20336959953a3  src/emc/tp3/tp3_live_lead.h
0ffb7af8e309f5a59862267b1579cb3c37c80faa0bcb557bd5cdcc7cec33ce62  src/emc/tp3/tp3_log.h
685d3d9b2f7230ea87b22d09acb23a889781dd87bf2d8fe176ff9337bb534cb1  src/emc/tp3/tp3_names.h
ae9a7750c67c5dea8f8f2eff6af775d7b484474dbc3754863b3d819196d9d2e9  src/emc/tp3/tp3_nrt_affinity.h
9e7f9ab80561c888a2b6dda5cceed973024fb43f0ab65a85079ffb1b0e82ab2c  src/emc/tp3/tp3_ovr.h
d02360f54bef173144c90a9c073920eb3eef01f9ab818853e70508bbeb7e1384  src/emc/tp3/tp3_period.h
a83173d1c7336f550d8c232f09b124c57221b36ff2cb923f5f2967077d886a73  src/emc/tp3/tp3_piece.h
5bab5eec9e4e418e641c6e20be753b7ca3f16e845ec5bcd9b48702f1e55b84d8  src/emc/tp3/tp3_port.h
53e17ca138db9713ffa0bdaebaeb20ee60f64cdd69ce4d10901b2551fedffb4b  src/emc/tp3/tp3_prod.c
c2a693c6ab762182ddb98910d627b636985b5073a71e68a8c9402d56b470b9c0  src/emc/tp3/tp3_prod.h
8df52cdcdee65401ebbb89e295f7333fb2bdefdc02c3d955b8595d0ce0f4e80e  src/emc/tp3/tp3_prod_axes.h
9759384b9112606fb28a244509ea8415f7b5b867706b94e505abb2c00ba9d0f7  src/emc/tp3/tp3_ring.c
2949a58cf9f41846044ba77317d91ca0f0ee693c929b6e27a9e8cd6043e95c27  src/emc/tp3/tp3_ring.h
b3f3c73d67312f6a51c6027c8e545ad968729167bd0b1d6e7d0ccddbe9816c34  src/emc/tp3/tp3_rprime.h
d1306e5a29f275ec66fc7916b92c098a000980cc970fc0b7af35f2fe9a28a72e  src/emc/tp3/tp3_run.c
03d1bc9ee6af1e242dbecbd63aface0143e6399ac60bf1c51766a601dcaf9198  src/emc/tp3/tp3_run.h
5a3e88bf64efc14d8d21fc63b8a60d1e7e3add76dea670117861de6ae727e144  src/emc/tp3/tp3_seg.h
73c4a1f5c2e806498b991f81f1fb6c94b528b1d0e02a7d0f82ff4b65bb7f0f9b  src/emc/tp3/tp3_segv.h
42debff63384e20232b3947b7c2f73137cb0b65e5900be56a2a993f2fc6c4982  src/emc/tp3/tp3_shm.h
8d517c50890971caeb4f0b96a3bb5fb6460adb0e154c206d5cf656b9cad05808  src/emc/tp3/tp3_split.h
8ee76766c33f59cae3b6d836355c35ecc1136a79da99392dd844049e5fad95e8  src/emc/tp3/tp3_tap.c
d9eb83d87206cf44883b334d6be415056ccd7235528df36c9f165a70d08ced54  src/emc/tp3/tp3_tap.h
ce8f0acc1309203e9f2755a9b293be3de0255ed7e8bee21d1b78f93d5e768854  src/emc/tp3/tp3_two.c
29b5eb32eeb7b0c5add102b5bc010c2ef51374e3e5a1fe182dec3cd19901fe23  src/emc/tp3/tp3_x1.c
166821b34b82d4b8fc34d28979386f6bb5295e68c787929d2b5fbc72b387151d  src/emc/tp3/tp3_x1.h
db49de48c37f7a1f8640784047e5d9246750b178e00a97f6250122ba79381923  src/emc/tp3/tp3_x1_shm.h
344c74e21997f168cf61a50032d229b06a981dce6fa6bfd2b73801bbb98ec36d  src/emc/tp3/tp3_x2.c
74a9a3f61495d6ced4b1fd0661a9d72532748d3d7f39fabb422622ada7e0f251  src/emc/tp3/tp3_x2.h
e9455fbdad7c347b441d59f15e18f941786aaa174ed9e33034414fa4fb3cc913  src/emc/tp3/tp3_x3.c
9bcf5da68a3b1201fb0da223b142b109a2a83f35c4c50c85f26f3d578fd022ec  src/emc/tp3/tp3_x3.h
8bf3a1fae6f20737795c6da7ae4de2bfb6e635b7d787dc167dd5d96489f32643  src/emc/tp3/tp3chk.c
20fecbeecd076214755ce2bbb321f932efbca617f0e81164def62101a1590570  src/emc/tp3/tp3chk_ax.h
79be93015cbc2a24bb15392b3beb7db80597c6d1e86957f02b5c7107c315e3e2  src/emc/tp3/tp3chk_eprec.h
26a39c8c82d0790ba2fc2e773b3b82dfb201b7e2e3e93020d3b948c111c58197  src/emc/tp3/tp3chk_eval.h
62e074f9b790f04d39d625e48b56769c24507a4c6f2d53864b891f199a4f328f  src/emc/tp3/tp3chk_low.h
a2d4287809a6e6c5dd57004a4cfc3f6a011927fe0d366e1a97f8f31ff03a93a3  src/emc/tp3/tp3chk_low_dyad.h
a1b8651d52efa4a70463c7d061dc1aa573836f456b506530e07190de5fb8ab91  src/emc/tp3/tp3chk_open.h
311204d0ab1f4700eeddff051163094266d21e2efde592f7c3094590b642eaa6  src/emc/tp3/tp3g_admit.c
996eb9d6fce7cfddaab785b3d3957a3c91d397de96b02027ec1d7f5f39ace9cf  src/emc/tp3/tp3g_arith.c
f8cd955ef169c7bbe505283108661188394ae8f53e059b2a3a96b3f0ffaf9312  src/emc/tp3/tp3g_arith.h
fac04fa05300f0473bd703a1682567844ae9d55b5f98459242e4bc6cf4c6cd87  src/emc/tp3/tp3g_axis.c
ed3fc45c5938425c2eb818dcc74e176841e46d45c0e17c9f83ec4d1d7890ba63  src/emc/tp3/tp3g_axis.h
e8c01d6d399ab0e64d8d8bd34ec5695fa1a325b35a6e586dee03a263b11df926  src/emc/tp3/tp3g_ceil.c
b186bca1e235a7f3782043d0bac59221de05f87eb8ab94f2ea731440b6473336  src/emc/tp3/tp3g_ceil.h
02f82ffec899b60c858c76490db025f2bb8daced19bf9ddfffa662bc160b7418  src/emc/tp3/tp3g_cells.c
9eb4c210670d4337f2ef567a16c0f2eaf9e8dff9583ab9d0902bb5276da9bb63  src/emc/tp3/tp3g_cells.h
9257bf062d4d37e7ddfe8afa6e4248a39ca6ff3ab092f56c8b9583169bf90ad7  src/emc/tp3/tp3g_cert.h
35e311e31b81ede7ee9c8b6e5a3ef7f0f98e384ce944861d91bbb31cb9ebd54a  src/emc/tp3/tp3g_curve.c
27982ff167f3028d2e22612314c5a0fdb633442ced70e0910978f6b874766617  src/emc/tp3/tp3g_curve.h
0b41e09a151dac5a3c399e6d1408434f83f158876ba15ff0e8502ce2062b892d  src/emc/tp3/tp3g_dstop.c
c2520c2f2084b3977426e1c2e918ddb3acc18ca3c1c50b1b22ec2e8817ab41cb  src/emc/tp3/tp3g_dstop.h
6781ce29969678d659031e4621e3a3579d05b0f0f989a05e3197d534881668ec  src/emc/tp3/tp3g_gate.c
dba8c3f0f96ce2b853aa377da9cb61ee7718f3bf1f8d6540017436d0a463ed6d  src/emc/tp3/tp3g_gate.h
e5aeb21ebf0c036b5ad64b7ae89345417cf8f3e3517569d7cb9ebef3e3524fd2  src/emc/tp3/tp3g_handoff.c
3e35fe4783f3029ac75cf87d158f62b0dca03617ba8a00fe9129faaa06c312bd  src/emc/tp3/tp3g_handoff.h
5edb1a5d0f205f91f09035e2519774051aa86d3dd738a483b13be3086b5a9064  src/emc/tp3/tp3g_igate.c
afa4061ac05da9fa21dcb2e6cce434e3d33157f4dac4ca6f84ec3ea7401509c4  src/emc/tp3/tp3g_igate.h
c99890fb586ba7266da5fe22ce90aeabd3217ae2f75505e971f0a72af22f7890  src/emc/tp3/tp3g_intake.c
2a299a8b42adc52779b19e930a88070c96d5444254051e18e04ba276d5306e5b  src/emc/tp3/tp3g_intake.h
49494e73054970a3355c2a8bff9fbbe584d12353d40f3e314fa6b6be322122a0  src/emc/tp3/tp3g_io.c
d090f32b661e69c0921607fa8dd33d3a0d65770076da9325a659ef75822e0c6a  src/emc/tp3/tp3g_io.h
d64e092dba256b9cb6bf522ce91f5b3360004a35d443b43222fbf1e6ada992b9  src/emc/tp3/tp3g_k7.c
dc8b153ad00040e073d8c03ef63d7f9442e6fe7fe1886b31bf9b4655f8c34cd0  src/emc/tp3/tp3g_k7.h
8605f294ff82cf885cf33c39a561c9d9dfd2f1d7ae334a15841d8e883a21e43f  src/emc/tp3/tp3g_msg.h
dacd4dde1f5b7fe7a0fe72cd680445a2459b55be4bf9727b9e8830860d96beeb  src/emc/tp3/tp3g_path.c
cc7d44466c6250e9e041f17ae507e2eb0eafeaab1c1d0687435dfbc5bb49e61a  src/emc/tp3/tp3g_path.h
e33e5be4ff37eba6ec8a29af7764df63f633f2cd7287fe9c7d4b34973f702b19  src/emc/tp3/tp3g_q.c
d88b27402b7e1c0a79e9cfca3d5ef030912f66d9a2fe0d8392c639203285e06a  src/emc/tp3/tp3g_q.h
a2fcdca9ea2b673c2e26c828c05267ff4762eb8cbfe16e2bea6eb5ff04b5dc24  src/emc/tp3/tp3g_rest.c
32b09ba9c6a4ae4ee9c9764b0a00151ad26984082d51c52800fd581e80407c26  src/emc/tp3/tp3g_rest.h
3bbd8c5305cca7bdf6e45114415eb095aa7218543da7029698f537e4e9590ba8  src/emc/tp3/tp3g_rowring.h
8e6aa4ccea4e2fa87af52b4d5082271b533e74b948c86fea47954c73c97dcacb  src/emc/tp3/tp3g_section.c
7126998ee86c32910a60e4bb0143494b9725115f8a75ffa41a93a75b3fe1b533  src/emc/tp3/tp3g_section.h
aeedfae87fbde17b3bc75a7a1331de9149eb9197f439eef72e48ac34f26e00ef  src/emc/tp3/tp3g_secwire.c
fc583076ed14595e27f9b97d393f25583404fd99f968380cebad4bad9ae66cfa  src/emc/tp3/tp3g_secwire.h
9c5617d3ffe8ea96e39e2366d5c8ca5a18e9eb77ce9b1469537e33a2cff67ee8  src/emc/tp3/tp3g_split.c
46e0d4a2f1e0a82b55744814a707353c585aef0daa0549e83c54f29831c56d3a  src/emc/tp3/tp3g_split.h
49de88e8ed628e6ce58efd9cb265c84aae446f9b93d45cfaa38fa4ed4e2fd820  src/emc/tp3/tp3g_stopset.c
b0a921b3cee5fe01e416c485b632e23ac29b3fde8e73056b2c4469e5d37c30c1  src/emc/tp3/tp3g_stopset.h
b885f98beac3bb34475af888ed3a22b35851a8baa3b1db6050aaa755bd60bafe  src/emc/tp3/tp3g_stream.c
7ce7ced44fc6ec4de143214f75072956accb49ddca430dba33dac20cedb89473  src/emc/tp3/tp3g_stream.h
aa690777a33ed044d621b162415a638316189e74407f42ed1def97b337a134d7  src/emc/tp3/tp3g_stream7.c
8b555ceb8d5d164b47e30cc2d6981baf7f62461a7c49c7dc2f86f7953d5c468f  src/emc/tp3/tp3g_stream7.h
bdc2edb0720dde48792b52b8435073be821201210c584358939b73964066ac5d  src/emc/tp3/tp3g_tab.c
2fb44fb9318ee3dfab0114a6628d5601f11ebe539c6b204fcf21712ba2813937  src/emc/tp3/tp3g_tab.h
3d25558a1a1b278a28c8d50d115d1e705b80a6f85ebccb7c9180577b39960c77  src/emc/tp3/tp3g_walk.c
77a7d4746d802d2891538449c4a1ae39a20462529728e0c83eb87bf386b58870  src/emc/tp3/tp3g_walk.h
c35f63668ee9b5d4475fa46d3a23787fc068c21f66a708aaaff90fcf4eecc06f  src/emc/tp3/tp3g_win.c
b5b8a1eae1f7d1f58c7e693f7befd971ecd4d943c84e8d62e1f2470450b8b190  src/emc/tp3/tp3g_win.h
73e291de9936157bc5f6fbe7e55b19e9ba4352940a9d7110cc336cc99391dda2  src/emc/tp3/tp3log.py
27c07378d87d071b08384f1e6131af4794cde0cfe42828379670a036b95ae56a  src/emc/tp3/tp3mod.c
54b04a0733c0bedea6389ffb1196c604c029de7e9350bc31049c1269a5e57cf5  src/emc/tp3/tp3planner.c
680bcb1a4bd618d4954d2c10f4f074a6eec667a35ac9f9e2eb36f540086e7e8e  src/emc/tp3/tpn_geom.c
9b5f957e1c24ab6d40fd7578695f22f0658af956f766a49032ece3f9a97c0aa4  src/emc/tp3/tpn_geom.h
4345e9f0a06d04183639c2a08f15b6e097f4a729537cab7f95e6c3b267e0b73f  src/emc/tp3/x1_feed.h
9682e6f93d785ed080e72e754675e7f967d4381a6db5fe54e7b076f852c6d52c  tests/interp/bad/g64-e-ambiguous.ngc
ebddf26cd6fdca4aa7d17eb28339f1f3a62e8dd7180dffc4c2d11080df6ccc81  tests/interp/bad/g64-e-negative.ngc
b6404c1286f5779e3b560f5b186a6a0b2b02172d9d4c27edeb699f61c7ee69ba  tests/interp/bad/g64-e-no-g64.ngc
faf310d729d83fae75871f3e9bcd43dbb4f8ba7e77ba7a8f0effdbb32cdf3c40  tests/interp/g64-r-planner/test.ini
c0c1c26b5a3818c64ca58b842d1e65a33a7e0b2a4160716b3ddeafababb2d487  tests/motion/g64-e/corner-r0.ngc
af1ca640ef43f37784dd573a119e1bd993471c6ad53d650329543743867e39ea  tests/motion/g64-e/corner-r1.ngc
5909b161221f9607e15db74d4eccc218506ebbe1f3e4d89c96cd316fdd9820d6  tests/motion/g64-e/expected
3eeeef0585fb1def03fa1cf5da3f14c72e861020c0c2bcda8c74e2a2f2689250  tests/motion/g64-e/sample.hal
b61bdb94d91e7eb2cc79db83ac823a723893705b88dbe4b3431dca9d8f2d10a0  tests/motion/g64-e/test-ui.py
7d52d4f4324693d1ef64963cd1d3881f1f729a3e4d560786ae7daa542b84798f  tests/motion/g64-e/test.ini
33a55a94fcde8ec1eba35959cb3e335c729bd8e23530b818be5c3a8b78cf1983  tests/motion/g64-e/test.sh
5909b161221f9607e15db74d4eccc218506ebbe1f3e4d89c96cd316fdd9820d6  tests/motion/tp3-after-error/expected
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-after-error/skip
9f7bd77bb00174ddb478b9ebd0356edbba143cc91223b677edca94d9d7c4da34  tests/motion/tp3-after-error/start.ngc
08a5d95eb78569c346ad66f020e7263dfafb22b06a730eb7e07cf8a19caf43c1  tests/motion/tp3-after-error/test-ui.py
28050b0f7116db66f2f26b79af3cd7ccad3a8e210e42da66f748e1af8a503165  tests/motion/tp3-after-error/test.ini
ffe103ed9fd61a6c4c4686f2ed14565ee5940d49e376bbbc8e1a6dfd6991bba0  tests/motion/tp3-after-error/test.sh
e596f61f3d1ca206a9b64d39e7926df02a3967c841c722a232bdb2a7cac9e413  tests/motion/tp3-dynamics/.gitignore
c9d8ac532bb97081709f0f750900d896b86c6912ab5ebb5e751b1401d8f484d7  tests/motion/tp3-dynamics/M131
f2b927878816cde522ba210a975e731b099580267c887d51e1eec91a73ac8849  tests/motion/tp3-dynamics/expected
dddd30aa7176c0cd656400be813e651049a05a5e21f83ff36301af7fa77690c4  tests/motion/tp3-dynamics/sample.hal
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-dynamics/skip
3676f51c07ec46d76324495355624ad950c34bf8104f4da6c321b9648301610b  tests/motion/tp3-dynamics/test-ui.py
fb26043c4133bd81bd8b11ac3f2b0aad7c4b21c756475ad0b9c7edde3f20cf4d  tests/motion/tp3-dynamics/test.ini
aa998230f118a81fd1efc0eff6bc20f75fa32f79bfb85ffff17bd1d36357c718  tests/motion/tp3-dynamics/test.sh
3af630656f4ee4479a74a048e9d6bd941dc7f636e6150b2fc54b4769ac6d7e84  tests/motion/tp3-dynamics/wait.ngc
2bb04df3f33d5457047c20c176838a7b47cb02baf326c1d5b7f7e076fb06f82b  tests/motion/tp3-dynamics/word.ngc
81f9be61962875371254612327d8f51dafa5f88c54c10154e7a52321e3b2d104  tests/motion/tp3-dynamics/wrong.ngc
9238aa2bf5b22bde9c7757c8e94dd163021805599327611172af87ef0530e370  tests/motion/tp3-guards/.gitignore
d250045fcc6cb1863676dc7f781e0bdb86bb496fc59a00e9eac5f12987afd5c4  tests/motion/tp3-guards/expected
13ac8124ecef8486ccad51a9b9b90338f369ca318fb333e82103a723017f9b5f  tests/motion/tp3-guards/line.ngc
80b15aaa6476bd58d4651f496915a809e222576357e0c28caaf82a13812755c5  tests/motion/tp3-guards/sample.hal
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-guards/skip
09f9395538651a71c319d1eb4fbe93956bd07e358386cf6598f1927a24a9fbc9  tests/motion/tp3-guards/test-ui.py
21eee51c9fd1a1306694ec5404d37dafd82fb281ac875d8bfb0c127b46b546f0  tests/motion/tp3-guards/test.ini
9829c438416fffda2fa413347a9e58092ba4e16b01f37edfbd549d821f96f148  tests/motion/tp3-guards/test.sh
15b234c24166dd1b03b923a418fa6ab80b0a0f2b777e58b90ec833bb4d60e3d2  tests/motion/tp3-interrupts/corner.ngc
3ee6fb7da7d969e717b6dacb22530b6cb2d3152cb439b8888f3b4ceff25e5d70  tests/motion/tp3-interrupts/expected
e917fde570b64594c4044a2f51b6188ffdee1f762bd3265326dafbbcc3449afb  tests/motion/tp3-interrupts/sample.hal
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-interrupts/skip
42037c4f0dd08a00df961465815eeb8cbdfa8921b9c7d38dfcaa1b8fd1c38bf0  tests/motion/tp3-interrupts/test-ui.py
2529ae7bfb1c0c212b6101737a7b421bb2139781a5680ad33fa86d5a6a0ed010  tests/motion/tp3-interrupts/test.ini
9424a159d20d3af8e06dec9edda100823542e47da0673e19fc3582f3bca8a71a  tests/motion/tp3-interrupts/test.sh
593484131ef5756de59652586f0d93ebeac9de33d944a1b753c4c6027974b761  tests/motion/tp3-lathe/contour.ngc
8ba8d3c27b3891a4e8e4499e06dde3611f3f0ae6e8f661b2248e39f0f741e9d9  tests/motion/tp3-lathe/expected
8d173a1d7a6b011e0a5646bc0ae681f9f3780da8b3f7ca871dfadd6962eda1ad  tests/motion/tp3-lathe/face.ngc
018d49538fb0a6fb9fd76cd954e25b0d3aeab36668d8b8900fa8f12533853398  tests/motion/tp3-lathe/lathe.hal
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-lathe/skip
c4f610b2538cce761ba5a518e7be0859713bca5f0884b9ab0bb4e58116cdf978  tests/motion/tp3-lathe/test-ui.py
156664c593a86d135d532d2e0e97f48a1f2dbe6428769a5495b595ae30fbcadb  tests/motion/tp3-lathe/test.ini
ce3b01d3153dc2500a1e46db9bff3d3e316f2102a44ee13c3c15f1872d6043ab  tests/motion/tp3-lathe/test.sh
3fa6873af977f1ec31a0330657aacb3afb8ae14b2983df2ee09aa7ae1de14c1e  tests/motion/tp3-lathe/turn.ngc
f04de506df4e6bcab7f700952a058f0ffc812c43cc83225324c21e0b4c9ec99c  tests/motion/tp3-lathe/two-cuts.ngc
eb127aaa4fb0471790947217ab88508f2cbff960f5f58d03d4ac6835f18e59a5  tests/motion/tp3-limits/expected
b6e9f535574b2823f7e501aa4b7e016ad6dddb581b123527a1a41c47e35b66ac  tests/motion/tp3-limits/output.ngc
2bdb0592a93947c9dce4a68d11c6d00cd9b75546005421cabe46542b7778ac40  tests/motion/tp3-limits/sample.hal
bd58298c4eb2ed7474b5f43a6bdffb91514490e7927f70c7eebf6b05117bec58  tests/motion/tp3-limits/shape.ngc
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-limits/skip
cb5894e5ae4f2c42e15b085a9c5c5c8bae7aafbe694db3d6829dc8ef50075617  tests/motion/tp3-limits/spindle.ngc
9acf8b05b3d2622d78ab16895ec02f30738d362f5405387629070dfc70b0adfe  tests/motion/tp3-limits/test-ui.py
00525819cd43f5519dca7cff2393cd4a6b1a3d51fc9cf8d95bd7ace03c895806  tests/motion/tp3-limits/test.ini
a93a23317b484ce3240baddcecba391974b876bb5c3ee50f53faf2d3ad45cde1  tests/motion/tp3-limits/test.sh
0f54f4ffadd7444920dc369e9f566baf36b28ab50ce2a952a289c2b2a87a6ae8  tests/motion/tp3-planners/after-index.ngc
2dcc8ed37cd34b1c066113cb190e1d651bf8dcda9c0fedade9de65c4aee4bedd  tests/motion/tp3-planners/at-change.ngc
4d9c59733b4a573d86ced0df795e9ce60480663d7c2575ce1d710aa501568c6f  tests/motion/tp3-planners/changes.ngc
8e7596fe9e5658676abe37d723e7671c7ddce24a6bac4cff07e7d1977b158547  tests/motion/tp3-planners/circle.ngc
10b47fa4c5d0ef836506f8b7bc960d460175b49b9d2461ba17e6cb837261c238  tests/motion/tp3-planners/expected
4318f68b7ad10a9b801e8dfca9264785d9cca77f58d5c77a17dc2df58fb69bca  tests/motion/tp3-planners/index.ngc
a60a7fc0c71ac901f556fcbad1702bafccfc806715ba3c014cbc2f0d4ecb4ee1  tests/motion/tp3-planners/indexer.ngc
f68c6cf68db395a5b3f3babec076b0b53eff6de47862336385080219c2da204a  tests/motion/tp3-planners/locking.hal
16e8bbe1e40f9e1c4b4ae2e1f745661b2ee87a808cc79fcd5dd9e3ddd4ab3d63  tests/motion/tp3-planners/locking.ini
f88109a2120f9e6c109c9f7afa7ed10952603982e95786c08a5bb6e2cae65770  tests/motion/tp3-planners/sample.hal
57af7ab774f6fdedc381e4126ad9b869efe73e7ff43879f99a5e8b5828b9d55c  tests/motion/tp3-planners/short-lines.ngc
8913a8cb234618cce2c337626815a6af100968c93380c545cb63ed45a1e66f5e  tests/motion/tp3-planners/short.ngc
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-planners/skip
5a6cfdf79c1f6ab4080c9e9f51b21b7de0394bdae338355e43ebaf9989745adb  tests/motion/tp3-planners/test-ui.py
fbe6807e35b34ea357499d271612afe8b9f0a80ac29ca98f711d4665a4ec4164  tests/motion/tp3-planners/test.ini
aac61d09638fbb99a4d63bd194b3e6b91ad75ab51339158b642a3202e53c72f9  tests/motion/tp3-planners/test.sh
e3bfb92701e7c62d935b6170706da857c6f557f2d678269e93efe1a006369e2a  tests/motion/tp3-planners/ways.ngc
d954d1e4a682bb5c13be52d1fbd94441e72f65e7c028ba8ce01a9ba37aca5f9f  tests/motion/tp3-planners/words.ngc
983680d4b109ace5e3f5043ec911ca38215a5d16246730543d5ce85a9b931a5e  tests/motion/tp3-setups/.gitignore
91e32f83941c1080358930956d774a5bbbe954ba8bfd1907d57bed251b605fe1  tests/motion/tp3-setups/development.ini
d7fae15d0d70bad3b2fbb7ab930a697053bf13e5464ed50e0cd30e587693df02  tests/motion/tp3-setups/expected
8c3fb4e4ba875752ac8cd1d64d510c6c8dd60dee5a75cfd1b1988666dbf709f6  tests/motion/tp3-setups/refused.ini
fa07fb545f0933a12db0db6e11524b9c125f536a28507ed2ffa348aa96b91cf5  tests/motion/tp3-setups/refused.ngc
28f256d65be3adf7c019c9a53446f5736201ba625edbefb21047443cee911396  tests/motion/tp3-setups/rt-limit.ini
bd121ead63912f0c73b868767fde19d7456e7a4d12c6699d15c5d7d2a6f63d21  tests/motion/tp3-setups/setups-ui.py
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-setups/skip
9f7bd77bb00174ddb478b9ebd0356edbba143cc91223b677edca94d9d7c4da34  tests/motion/tp3-setups/start.ngc
539b1d17c8f2a77fbccf20069a936e9fece16e272359d33b801fa31121c33a34  tests/motion/tp3-setups/strict.ini
cb626eeab1384ed21f55e2ef076f1bb9aec120fb72d251c35d6f7573d28aac24  tests/motion/tp3-setups/test.sh
5909b161221f9607e15db74d4eccc218506ebbe1f3e4d89c96cd316fdd9820d6  tests/motion/tp3-start/expected
3ace9d6e72f5c2674bf760b9bb34ca2a7ebf2f6dbd4d58bb19dcff7d29044451  tests/motion/tp3-start/skip
9f7bd77bb00174ddb478b9ebd0356edbba143cc91223b677edca94d9d7c4da34  tests/motion/tp3-start/start.ngc
5b040c95a2b84ba75d16f17fabdb0ad4240e3632153f61af54825333c244e120  tests/motion/tp3-start/test-ui.py
28050b0f7116db66f2f26b79af3cd7ccad3a8e210e42da66f748e1af8a503165  tests/motion/tp3-start/test.ini
3312f3d0e3a3db9f4c71e233857be6b1c38f8948e9cb13b058aec53810640665  tests/motion/tp3-start/test.sh
```

Changed files of LinuxCNC:

```
debian/rules.in
docs/src/config/ini-config.adoc
docs/src/gcode/g-code.adoc
include/nml_intf/canon.hh
include/nml_intf/emc.hh
include/nml_intf/emc_nml.hh
include/nml_intf/interp_codes.h
include/nml_intf/state_tag.h
scripts/cppcheck.sh
scripts/linuxcnc.in
src/Makefile
src/emc/motion-logger/motion-logger.c
src/emc/motion/axis.c
src/emc/motion/axis.h
src/emc/motion/command.c
src/emc/motion/control.c
src/emc/motion/mot_priv.h
src/emc/motion/motion.c
src/emc/motion/motion.h
src/emc/nml_intf/emc.cc
src/emc/rs274ngc/canonmodule.cc
src/emc/rs274ngc/gcodemodule.cc
src/emc/rs274ngc/interp_array.cc
src/emc/rs274ngc/interp_check.cc
src/emc/rs274ngc/interp_convert.cc
src/emc/rs274ngc/interp_internal.hh
src/emc/rs274ngc/interp_setup.cc
src/emc/rs274ngc/interp_write.cc
src/emc/rs274ngc/rs274ngc_interp.hh
src/emc/rs274ngc/rs274ngc_pre.cc
src/emc/sai/saicanon.cc
src/emc/task/emccanon.cc
src/emc/task/emctaskmain.cc
src/emc/task/taskintf.cc
src/emc/tp/tc.c
src/emc/tp/tc_types.h
src/emc/tp/tp.c
src/emc/tp/tp.h
src/emc/tp/tp_types.h
tests/interp/compile/use-rs274.cc
tests/interp/g64-r-planner/expected
tests/interp/g64-r-planner/test.ngc
tests/interp/g64-r-planner/test.sh
tests/startup-state/test-ui.py
```
