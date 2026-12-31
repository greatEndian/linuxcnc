# Test programs of tp3

These programs stand behind the graphs and the table of servo periods on the [front page](../../.github/README.md). Everybody can run them: open them in the example machine `configs/sim/axis/axis_mm_tp3.ini` (`rough-then-finish.ngc`: in the one named beside it), or in your own simulated machine.

| Program | Shape | Used for |
|---|---|---|
| `adaptive-milling.ngc` | a slot cut in loops | limits axis by axis, servo periods |
| `helix.ngc` | ten turns down, ten turns up | limits axis by axis, servo periods |
| `circle-of-short-lines.ngc` | a circle in lines of 0.7 mm | limits axis by axis, servo periods |
| `arcs-and-lines.ngc` | a pocket in zigzag with half circles | limits axis by axis, servo periods |
| `fine-spiral.ngc` | a spiral in lines of 0.1 mm | limits axis by axis, servo periods |
| `rosette.ngc` | an engraving in lines of 0.2 to 0.5 mm | limits axis by axis, servo periods |
| `slot-around-a-cylinder.ngc` | the loops with a turning axis; needs a machine with A | limits axis by axis, servo periods |
| `../3D_Chips.ngc` | a 3D surface, LinuxCNC's own example | limits axis by axis, servo periods |
| `one-corner-six-words.ngc` | the same square with six words | one corner, six words |
| `corner-angles.ngc` | zigzag lines with corners of 30 to 135 degrees | what a corner costs |
| `rough-then-finish.ngc` | a pocket roughed, then its outline finished, with `M287` | the setups; needs `configs/sim/axis/axis_mm_tp3_setups.ini` |

No program in this folder starts the spindle; `../3D_Chips.ngc` does. The machine of the graphs is simulated: 500 mm/s, 2000 mm/s² and 10,000 mm/s³ for each axis; one corner, six words: 200 mm/s, 2000 mm/s² and 50,000 mm/s³. `[TRAJ]MAX_LINEAR_JERK` is higher than that, so that only the limits of the axes count.
