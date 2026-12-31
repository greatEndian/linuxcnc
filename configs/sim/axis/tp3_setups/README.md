**Simulated machines only:** all figures come from simulated axes and are estimates; your machine can differ.

# Setups: roughing, semi-finishing, finishing (planner tp3)

A setup is a percentage of the machine file's acceleration and jerk, for all axes, never above it, changed only while the axes stand.
**Try it:** `linuxcnc configs/sim/axis/axis_mm_tp3_setups.ini` from the build folder (installed: LinuxCNC's list of example machines). Switch on, home, open `nc_files/tp3/rough-then-finish.ngc`, press Run, watch the tab "Setups".
**In a program or MDI:** `M287 P1` to `P9` chooses `MODE_1` to `MODE_9` of `[DYNAMICS]`. In a program the choice lasts to its end, in MDI until you leave MDI; then the panel's choice counts again.

**Your own machine:** copy the folder `tp3_setups` (path without spaces) beside your INI file and add three blocks of lines from `axis_mm_tp3_setups.ini`:
1. The word: `[RS274NGC]` `USER_M_PATH`, `SUBROUTINE_PATH`, `REMAP`, and `[PYTHON]`. The part: `HALFILE = tp3_setups/dynamics.hal`, behind your own HAL files.
2. The buttons and the tab: `[DISPLAY]` `PYVCP`, `EMBED_TAB_NAME`, `EMBED_TAB_COMMAND`, and `[HAL]` `POSTGUI_HALFILE`.
3. `[DYNAMICS]`: your `MODE_n` lines (acceleration %, jerk %, each 1 to 100, and a name) and `NATURAL_FREQUENCY_HZ`.

Your file may have some of these words already: `REMAP` and `HALFILE` can stand there several times. With a `TOPLEVEL` of your own put the one line of `toplevel.py` into it.

**Take care:**
- A change stops the axes for about 0.1 to 0.2 s in our test. After 2 s without LinuxCNC's sign it says so: a program ends, while idle it keeps trying.
- A choice on the panel counts as soon as no program runs: press Run only when the tab shows it "IN FORCE". `M287` in front of the first move of the program is the sure way. "Run from line" skips a `M287` above that line. Not inside G41 / G42.
- With a trajectory acceleration (`[TRAJ]MAX_LINEAR_ACCELERATION`) of 10 machine units/s² or less, the setups cannot be told apart and do not work reliably.
- Restart LinuxCNC as a whole after an edit. A machine file without jerk limits changes only the acceleration. The word reads analog input 0 with `M66` (it only looks, it changes nothing).
- The word calls `M130` itself; do not use `M130` for anything else. `setups.py` can also show measured times from a table: see its first lines.
