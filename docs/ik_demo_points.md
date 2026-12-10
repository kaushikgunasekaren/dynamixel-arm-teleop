# IK demo points

Poses to type into the GUI's **Cartesian target** fields (mm and degrees) to show inverse
kinematics working. Each was checked with the server's own solver, in this order, each starting
from the previous one (as on the arm): all solve exactly, stay on the same elbow branch, and keep
every joint at least 70 mm above the table. Start at 50 % speed: some steps move one joint 70°.

## Full pose ("match orientation" checked)

| # | Move | X | Y | Z | Roll | Pitch | Yaw | Joints IK finds (°) |
|---|---|---|---|---|---|---|---|---|
| 1 | Home | −13 | −407 | 128 | −90 | 0 | 180 | 0, 50, 65, 0, 25 |
| 2 | Swing left | 223 | −341 | 128 | −90 | 0 | −145 | 35, 50, 65, 0, 25 |
| 3 | Swing right | −245 | −326 | 128 | −90 | 0 | 145 | −35, 50, 65, 0, 25 |
| 4 | Straight up | −13 | −355 | 262 | −90 | 0 | 180 | 0, 25, 65, 0, 0 |
| 5 | Low over the table | −13 | −418 | 70 | −100 | 0 | 180 | 0, 60, 60, 0, 20 |
| 6 | Tool tilted | 79 | −347 | 79 | −145 | 0 | −165 | 15, 45, 70, 0, −30 |
| 7 | Wrist pitched | −13 | −379 | 126 | −80 | 0 | 180 | 0, 45, 80, 0, 45 |
| 8 | Back home | −13 | −407 | 128 | −90 | 0 | 180 | 0, 50, 65, 0, 25 |

Use the numbers exactly: with 5 joints, changing one orientation angle by a degree or two can
make a full pose unreachable.

## Position only ("match orientation" unchecked)

| Point | X | Y | Z |
|---|---|---|---|
| Over the pick pad (green) | 150 | −220 | 60 |
| Over the place pad (blue) | −150 | −220 | 60 |
| High and close | 0 | −300 | 250 |

## Failures worth showing

* **Out of reach:** 0, −600, 100. The GUI reports *Unreachable* with the closest error; the arm doesn't move.
* **Impossible orientation (5 joints, 6 numbers):** 0, −350, 150 with roll 0, pitch 0, yaw 90.
  It fails with "match orientation" on, and works with it off.
