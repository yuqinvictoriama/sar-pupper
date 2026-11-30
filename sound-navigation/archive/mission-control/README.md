# Pupper Mission Control (archived 30 Nov)

Mission Control was one web page, served on port 8078, that showed the whole demo (the course, the sound bearings, terrain agility, the dodge node, Pupper's lines, a cue for the people in the room) and ran it with buttons. It is kept here so it can be looked at or brought back. It no longer controls anything.

## What is here

| File | What |
|---|---|
| `mission_control.py` | The server: `--sim` runs the whole demo in simulation on a laptop; `--robot` was the real run on the Pupper |
| `mission_control.html` | The page |
| `test_mission_control.py` | Its tests |
| `mission-control.command` | Double-click on a Mac: the page in simulation |

They were moved here with `git mv` from `tools/`, `tests/` and the top of `sound-navigation/`.

## Why it was archived

On 30 Nov the team decided to run the demo from the terminal, following [`../../../stripped-run.md`](../../../stripped-run.md). The page's buttons were a second way to send the same commands as `tools/pupper`, and the terminal is simpler and more reliable: one path to test, nothing to keep open on the laptop, no server on the Pupper.

What changed with it:

- `robot/start_demo.sh` no longer starts Mission Control; it closes an old one if it finds one running. `start.sh` and `start_demo.sh` accept `--mission-control` and `--no-mission-control` and ignore them.
- `tools/pupper` no longer talks to this server. It runs on the Pupper and talks to ROS directly (`/nav/telemetry`, `/nav/command`); `--url` is gone.
- `pytest tests` no longer collects the test here.

## Looking at it in simulation

From `sound-navigation/`, on a laptop with Python 3 and numpy:

```bash
python3 archive/mission-control/mission_control.py --sim       # then open http://localhost:8078
```

Or double-click `archive/mission-control/mission-control.command` on a Mac (it opens the page in the browser). Press **Start**; the real mission code runs against a simulated room.

Its test runs by hand:

```bash
python3 -m pytest archive/mission-control/test_mission_control.py
```

One test is skipped: the one for `tools/pupper` against this server, since `tools/pupper` no longer talks to it.

## Bringing it back

The commit before the archive is `9979805`; there, everything is in its old place (`git show 9979805:sound-navigation/robot/start_demo.sh` and so on). From `sound-navigation/`:

1. Move the files back:
   ```bash
   git mv archive/mission-control/mission_control.py archive/mission-control/mission_control.html tools/
   git mv archive/mission-control/test_mission_control.py tests/
   git mv archive/mission-control/mission-control.command .
   ```
2. Put the paths back: in `tools/mission_control.py`, `ROOT = HERE.parent`; in `tests/test_mission_control.py`, `ROOT = Path(__file__).resolve().parent.parent`; in `mission-control.command`, run `tools/mission_control.py` again. (Or take these four files as they were with `git checkout 9979805 -- <path>` at their old paths.)
3. Re-add the start in `robot/start_demo.sh` (the `--mission-control` / `--no-mission-control` flags, the start, and its "ready" line) and the flags in `start.sh`, as in `9979805`.
4. To have `tools/pupper` talk to it again, its HTTP version is also in `9979805`; otherwise leave the `tools/pupper` test skipped.
