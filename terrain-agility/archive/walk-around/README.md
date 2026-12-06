# Archived: walking around obstacles

Not part of the final project. In the final demo terrain agility only reports obstacles
(`report` mode); sound navigation stops at the cover rather than walking around anything
(decided 2026-11-30). The walk-around was never verified on the robot.

- `avoid_sim.py`: closed-loop walk-around simulator. Sound navigation's `sim/course_sim.py`
  still borrows its `Rect` and `to_obstacles` helpers.
- `test_navigation.py`: tests of the steering and the walk-around state machine.
- `walk_forward.py`: walking-speed measurement (moves the robot), used to set `steer.speed_scale`.

Stepping over bars and scaling across slabs were dropped earlier (2026-11-28); that code is
only in git history before that date.
