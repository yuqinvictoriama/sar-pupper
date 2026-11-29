# Improvements: what to do or redo on the Pupper

One list for everything still open. Each item says what to do, why, about how
long it takes, and where the full steps are. Items marked **(you)** need you
at the robot. Items marked **(code)** are changes still to be made in the
code; most need a test on the robot afterwards.

Two Claude sessions write this file, each in its own sections:

- **Projectile dodging: calibration, room, rolling balls, two balls**, from the
  "System limits" session.
- **Projectile dodging: speed, camera rate, robot response** (items 11–17),
  from the "Issues" session.

---

## Projectile dodging: calibration, room, rolling balls, two balls

### 1. Rear lenses: done with throws from behind, 28 Nov (you: one restart left)

The checkerboard (step C4 in `DEPLOY.md`) was replaced by throwing balls from
straight behind. That was done on 28 Nov, 16:04–16:09: 9 dodges and 5 "seen"
recordings, all from straight behind.

- **Result: the rear lenses are fine as they are. No lens correction is
  needed.**
  - When both rear cameras see the same ball straight behind, the only
    disagreement should be the parallax from the 63 mm between them. Anything
    more is lens error.
  - There were 61 such moments in 8 throws: 4 from 28 Nov, 2 from 27 Nov and
    2 from 26 Nov. Most are the ball in the thrower's hand during the swing,
    2.5–3 m away.
  - The cameras agreed to within +0.8° ± 0.2° every time. Parallax at that
    distance is +1.2–1.4°, so the lens error is only 0.3–0.6° at the edge
    (k1 ≈ −0.004, somewhere between −0.002 and −0.006). That is a third of
    the earlier estimate from 20 moments.
  - In simulation, correcting an error that small makes no difference.
    Straight behind is 100 % for high lobs from 2–3 m and from 3–4 m, and
    83 % for shoulder-height, with or without the correction. A correction
    twice too big or half too small changes nothing either. So
    `config/dodge.yaml` keeps the nominal 120° lens.
- **What was wrong: a checkerboard result for the left camera.**
  - Pupper had `config/calib/elp_left_intrinsics.yaml` from 27 Nov 18:23, a
    checkerboard run. The node has been loading it since then.
  - It was badly off at the picture's edge. With it, the two cameras
    disagreed by 4.7° beyond parallax instead of 0.5°.
  - It read today's throws at 176–178° (left of the spine) instead of about
    −178°.
  - In simulation it cut straight-behind dodges to 83 / 62 / 79 % (high lobs
    2–3 m / 3–4 m / shoulder height). It also cost lobs at 60°, 120° and 150°.
  - Replaying today's 9 throws from behind: with it, 7 were dodged, with a
    median 0.33 s left at the decision. Without it, all 9 were dodged, with
    0.41 s left.
  - **Fixed on Pupper (28 Nov):** the file is renamed to
    `elp_left_intrinsics.yaml.checkerboard-2026-11-27.off`, which the node
    does not load. Rename it back to undo.
- **You:** restart the dodge node so it stops using the old file:
  `bash robot/stop.sh`, then `bash robot/start.sh`. Do it after item 3's
  `find_cameras.py --assign`, so one restart does both.
- **Still slow from behind:** live, all 9 of today's dodges were marked
  "late". A lob from behind leaves the rear cameras' view about 0.1 s after
  release, so the decision comes with only 0.3–0.45 s left. The lens doesn't
  cause this; faster rear cameras (items 3 and 14) are what helps.
- **Again later?** Only if a rear camera is remounted or swapped. The same
  check can be rerun on any new throws from behind. The analysis scripts are
  not in the repo yet.

### 2. Redo the colour and size calibration, steps C1–C3 (you, about 20 min; again in the demo room)

- **Why:** the current calibration is from 23 Nov and was made with a yellow
  cast in the picture.
  - `elp_left`'s colour range lets dark floor through.
  - `elp_right`'s size scale is 1.38 where it should be near 1. Its range
    reading is about a third off, and its range disagrees with `elp_left`'s by
    25 % straight behind.
  - The fisheye's colour range did not come out green at all. It is ignored,
    and that camera runs on generic settings.
- **How**, with the dodge node stopped (`bash robot/stop.sh`, then
  `bash robot/start.sh --no-dodge`):
  1. **C1:** run `python3 tools/tune_exposure.py all`.
  2. **C2:** for each camera, run `calibrate_color.py <camera>`, then
     `calibrate_color.py <camera> --distance 0.5 1 1.5 2`. Hold the ball by
     your fingertips from below, so the camera samples the ball and not your
     hand.
  3. **C3:** run `tools/view.py` for each camera to check the result.
- **Done when:**
  - each colour step finds the ball in 90–100 % of pictures, with a hue range
    inside about 28–75;
  - `elp_right`'s size scale is close to 1;
  - the ranges in `view.py` are within about 10 % of a tape measure.
- **Full steps:** `DEPLOY.md`, steps C1–C3.
- **Do it again in the demo room**, in the light you will throw in.

### 3. Put the rear cameras on different USB controllers, step B (you, 5 min)

- **Why:** both rear cameras shared `xhci-hcd.0`. With the node running, each
  camera got 15–21 pictures a second.
  - At those rates the camera speed limits dodging most.
  - It matters even more for two balls (item 7).
- **Which sockets:** the Pi 5 has two USB controllers. Each drives one blue
  (USB 3) and one black (USB 2) socket. The cameras are USB 2, so any socket
  works for them; what matters is that they are on different controllers.
- **Plug moved, 28 Nov 16:13** (seen in the Pi's log):
  - the robot's left rear camera went from `xhci-hcd.0` to `xhci-hcd.1`;
  - the right rear camera stayed on `xhci-hcd.0`;
  - the SanDisk stick is on `xhci-hcd.1`, next to the left camera. **It is
    Pupper's system drive: never unplug it while Pupper is on.**
- **Still to do,** on the Pupper in `~/sar-pupper/projectile-dodging`:
  1. `bash robot/stop.sh`. Until then the dodge node runs without the left
     camera, because its saved socket name is now out of date.
  2. Run `python3 tools/find_cameras.py`. It should show one camera on
     `xhci-hcd.0` and one on `xhci-hcd.1`.
  3. Run `python3 tools/find_cameras.py --assign`. Cover the robot's left
     rear camera when asked. Write down the two rates it prints at the end.
  4. `bash robot/start.sh`.
- **If the left camera's rate is still low** (under about 25 a second): the
  stick's recordings may be crowding it. Shut Pupper down, move the stick to
  the free blue socket, and start it again. Not tried yet.
- **Full steps:** `DEPLOY.md`, step B.
- The other camera-speed changes (half-size search, fisheye JPEG quality) are
  in the Issues session's section.

### 4. Check the leg screws before each session (you, 2 min)

- **Why:** on 27 Nov a screw had come out of the back-left hip
  (`leg_back_l_2`). That motor then failed under `start.sh` and `walk.sh`.
  Dodging is the hardest the legs work.
- **How:**
  - Before powering up, check that every leg screw is tight, the back-left
    hip especially.
  - If a screw keeps coming loose, a drop of removable thread-locker
    (blue, medium strength) holds it.

### 5. Set up the room and the throw (you, each session)

**Space and floor**

- Keep at least 1.5 m clear on every side.
  - The node has no map of the room. It picks a side from the ball alone.
- On hardwood, or if the feet slip in step F, put the robot on a rug or mat
  first. Change no number to make up for slipping.

**What a dodgeable throw looks like (in simulation)**

| Throw | Result |
|---|---|
| From 2–3 m, with a lob at least 0.5 m above your hand | 88–100 % dodged in every direction |
| From the front, beyond 3 m | 62 % at 3.5 m, 0 % at 5 m (the front camera sees far balls late) |
| From 1 m | Too close to dodge |
| Flat throw, no lob | Not dodged |

**Testing while walking**

- Dodging has not yet been tried while the robot walks: test standing still
  first.

### 6. Rolling balls along the floor (code, then you)

- **Today:** a ball rolled along the floor is never dodged.
  - The threat check treats anything at floor height as lying still ("on or
    below the floor"). That is what stops the node dodging balls on the floor
    and green cushions.
- **Proposed code:** a separate check for a ball on the floor, taking its
  range from how far below the horizon it is seen.
  - With the camera at a known height above the floor, a ball rolling 2 m
    away is seen about 4° below the horizon. That gives its range more
    steadily than its size in the picture does.
  - A ball counts only if it is seen closing in on the robot along the floor
    over several pictures.
  - A ball lying still, or one rolling past, does not count.
- **What you would do once it is written:**
  1. Roll a ball at the robot from 2–3 m in dry run, from the front, the
     sides and behind. Those throws are recorded.
  2. Check in Pupper Dodging View that a still ball and a ball rolling past
     are not dodged.
  3. Only then arm it.

### 7. Two balls at once (findings; test on the robot)

**What happens now (simulation, 27 Nov)**

- **Settings:** the Issues session's in-progress code: forward run 0.45 m/s,
  no diagonals, cameras at 17–19 pictures a second.
- **Two robot models:**
  - **Simple:** reacts in 0.06 s and gets up to speed with a 0.2 s lag.
  - **MuJoCo-fitted:** from `reports/falls-mujoco`. It is slower sideways and
    has about 0.1 s of delay.
- Each row is 64 tries. A difference under about 6 % is noise.

| Throw | Untouched, simple robot | Untouched, MuJoCo-fitted robot |
|---|---|---|
| One ball | 94 % | 75 % |
| Two together, same thrower | 83 % | 58 % |
| Two together, 20–60° apart | 70 % | 44 % |
| Two together, at right angles | 72 % | 52 % |
| Two together, from opposite sides | 75 % | 58 % |
| Second ball 0.2–0.4 s after the first | 89 % | 69 % |
| Second ball 0.4–0.8 s after the first | 83 % | 64 % |
| Second ball 0.8–1.6 s after the first | 88 % | 62 % |

**Why balls thrown together fail**

1. **The second ball is usually the one that hits.** The robot steps out of
   the first ball's way and stays in, or steps into, the second ball's path.
   That happened in 16 of 19 failures 20–60° apart, 12 of 18 at right angles
   and 11 of 16 from opposite sides.
2. **The second ball isn't known yet when the move is chosen.**
   - The dodge is decided when the first ball is confirmed, about 0.2 s after
     the throw.
   - At that moment the second ball has been seen only once or twice, too few
     looks to tell where it is going.
   - It is confirmed 50–90 ms later, once the robot is already moving.
3. **There is no time to wait for it.**
   - At the moment the first ball is confirmed, the dodge is usually already
     late: 0.6–0.7 s left, against 0.7–0.85 s needed.
4. **More time is what helps most.** In simulation, a move was picked with
   perfect knowledge of both balls (the shipped moves, the MuJoCo-fitted
   robot).

   | Throw | Both cleared, deciding when Pupper does now | Both cleared, deciding 0.1 s earlier |
   |---|---|---|
   | 20–60° apart | 62 % | 93 % |
   | At right angles | 62 % | 89 % |
   | Opposite sides | 83 % | not checked |
   | Same thrower | 74 % | not checked |

**What was tried, and did not help** (none was kept; each was within noise
in both robot models):

- choosing the move to clear every ball in the air, judged on each ball's
  predicted arc;
- a second look in the first 0.2 s of the dodge, changing direction once if
  a newly seen ball would hit;
- waiting one more look when another ball has just appeared;
- treating a ball seen only once or twice as aimed at the robot.

Changing direction freely mid-dodge made balls thrown together worse
(same thrower: 83 % fell to 50 %). The robot wastes the motion it has already made.

**What would help**

- **Deciding earlier:**
  - faster cameras (item 3 and the Issues section). This is the one way
    found so far.
  - Counting a ball after two looks instead of three (`tracker.confirm_hits`
    and `threat.min_hits` set to 2) does not help. Two-ball results were the
    same to the throw, in both robot models. In the 339 real recordings the
    decision came no earlier (median 0.29 s left) and slightly more unlabelled
    recordings were dodged (12 → 14 of 304). Adding one threat verdict
    instead of two (`threat.confirm_cycles: 1`) was within noise. It is the
    climb in the ball's direction, not the number of looks, that sets when
    the dodge is decided. Left at 3.
- **A faster first step:** the robot's measured response (step F; Issues
  section).

**What you can do now (you, 10 min, dry run, nothing moves)**

1. Have two people throw at the robot together from 2–3 m, about ten pairs:
   - from the same spot;
   - from 30–60° apart;
   - from opposite sides.
2. The recordings show when the second ball is first seen on the real
   cameras. That tells us whether the half-size search or step B gets the
   second ball known in time.
3. Only then arm it.
   - Leave 1.5 m clear on every side, and keep someone on the e-stop.

**Not yet run on the robot:** the second-ball change of 27 Nov (5109ca3: a
ball thrown 0.8–1.6 s after the first is dodged too).

### 8. Straight up and close overhead (decision, then code or hardware)

- **Why:** the rear cameras see only 30° above the horizontal, and they
  cannot be tilted. A high lob from behind is out of sight 0.1 s after
  release.
- **Options:**
  - **(code)** Take the ball's range from both rear cameras at once (stereo),
    not from its size. Item 1 found the lenses good enough for that.
  - **(hardware)** Add a camera looking up.
  - Either is a project of its own. Say if you want one.

### 9. Ball colour in changing light (you, then code)

- **You:**
  - More light in the room helps every camera.
  - Keep the blinds the same between calibration and throwing.
- **(code)**
  - Fix the fisheye's exposure as the rear cameras' already is.
  - Learn the ball's hue online from confirmed throws, so a slow change in
    light does not need a new C2.

### 10. Moves that need a TA's OK before their first run

None of these has been tried, and each needs a TA's OK first:

- crouching under a ball;
- a trained dodge policy;
- walking back to the starting spot after a dodge, so a long session doesn't
  drift towards a wall.

---

## Projectile dodging: speed, camera rate, robot response

From the testing analysis of 27 November:
[projectile-dodging/reports/testing-2026-11-27.md](projectile-dodging/reports/testing-2026-11-27.md).
Its last section, "Changes made in the evening of 27 November", says what
changed and how each change was checked. All of it was checked on the Mac
only (replays, the dodge simulation and the MuJoCo harness). None of it has
run on the robot yet.

### 11. Get the new code onto the Pupper (you, 5 min)

On the Pupper, with the robot stack stopped:

```bash
cd ~/sar-pupper && git pull
```

`git log --oneline -3` should show 589c887 (or a later commit). Along with that commit
come:

- dodges that move along one axis at a time, at trot speeds forward;
- a recording of each ball that climbs out of the top of a rear picture;
- the half-size rear search, built but left off;
- the second-ball change from 5109ca3 (item 7).

Then start the stack in dry run as usual (`bash robot/start.sh`) and check
that it comes up.

### 12. Try the new dodge moves (you, 30 min; dry run, then armed with someone at the e-stop)

**What changed** (`config/dodge.yaml`, `escape:`):

| Setting | Before | Now |
|---|---|---|
| Diagonals | used | off (`diagonals: false`): one axis at a time |
| Forward | 1.0 m/s | 0.45 m/s (`vx_forward`) |
| Longest burst | 0.8 s | 0.45 s (`max_duration_s`) |
| Which side when unsure | the shorter way | the faster way (`side_choice_sigma_k: 1.5`) |
| Sideways, backward | 0.5, 0.8 m/s | unchanged |

**Why:**

- From 0.5 m/s forward or backward, the walking policy changes to its fast
  gaits.
  - In MuJoCo those tipped the robot most.
  - The fast forward gait covered no more ground in the first half second
    than 0.45 m/s.
- Diagonals were the moves that tipped the robot on the 27th:
  - median 11°, and 41 % reached 12°;
  - sideways moves: 6.5°, and 10 % reached 12°.
- Backing away at 0.8 is still in the fast gait, so it is now cut off at
  0.45 s.
  - In MuJoCo with a 50 ms delay, 40 % of 0.45 s bursts reach 12°, and 70 % of
    0.8 s bursts.
  - On the 27th, its two straight backward dodges peaked at 5.4° and 7.1°.
- In simulation the new moves dodge 61 % of throws that would hit, against
  60 % before. That is with the MuJoCo-fitted robot.

**Steps:**

1. **Dry run.** Throw from the front, both sides, both rear diagonals and
   straight behind.
   - In Pupper Dodging View, each "dodge" line should name a single
     direction: sidestep, run forward or run backward.
2. **Armed**, on the same floor as on the 27th, with someone at the e-stop:

   ```bash
   bash robot/watch.sh arm
   ```

   - Throw the same set as on the 27th, about 20 throws.
   - Mark each one *dodged*, *hit* or *off target* in Pupper Dodging View.
3. Afterwards, copy `data/throws/` to the Mac. Ask Claude to compare the
   peak tilts and the dodge rate by direction against the 27th, when there
   were 2 falls in 50 dodges.

**What to watch for:**

- Sideways dodges should look like the 27th's.
- Side throws now often back the robot away, or step it forward. These moves
  changed the most.
- **If backward dodges tip or stumble:** set `escape.vx_backward: 0.45` in
  `config/dodge.yaml` and restart.
  - Every move is then at trot speed.
  - MuJoCo tilts at 0.45 are much smaller: 0–10 % reach 12° at a 40–50 ms
    delay.
  - It costs about 6 points of dodges in simulation.
- If the robot clears fewer balls than on the 27th, write down which
  directions. The simulation's numbers depend on how fast the robot really
  gets going, which item 13 measures.

### 13. Measure how the robot takes a burst, step F (you, 10 min; the robot moves)

- **Why:**
  - The dodge settings assume the robot starts moving 0.12 s after the
    command (`escape.react_s`).
  - They assume it reaches speed with a 0.2 s lag (`escape.accel_lag_s`).
  - The MuJoCo study matches the robot's tilts only with a delay of 40–50 ms
    from command to motors. At 60 ms it starts falling.
  - None of these has been measured.
  - The robot's response also sets how much a faster camera helps,
    including for two balls (item 7).
- **How:** `DEPLOY.md`, step F. It now runs the three moves a dodge makes:
  - `--vy 0.5`;
  - `--vx 0.45`;
  - `--vx -0.8`.
- **Write down** the `delay before the body reacts` each prints.
  - If it is well above 0.12 s, tell Claude: the dodge settings would need
    another look.
  - To measure the lag as well, film a burst over tape marks (the
    `--timed` steps in the tool's header).
- If the feet slip, put the robot on a rug or mat before changing any number.

### 14. Time the rear cameras at half size on the Pi (you, 5 min; no motion)

- **What:** half-size rear search is in the code but off
  (`cameras.elp_left.search_scale: 1`, and the same for `elp_right`).
- **On the Mac:**
  - It takes 27–36 % less time per picture.
  - But replaying the 27th's recordings at half size changed 13 of 66
    outcomes: 8 dodges lost, 5 gained, and 9 recordings got a second dodge on
    something 3–4 m behind or beside the robot.
  - So do **not** turn it on yet.
- **On the Pi**, with the stack stopped, to see whether it is worth fixing:

  ```bash
  cd ~/sar-pupper/projectile-dodging
  python3 tools/bench_detect.py data/throws/<a dodge from the 27th> --full-decode
  python3 tools/bench_detect.py data/throws/<the same one> --full-decode --search-scale 2
  ```

- Send Claude the "frames a second possible" lines for `elp_left` and
  `elp_right` from both runs.
  - Half size is only worth more work if it roughly doubles the rate.
  - Moving a camera to another USB controller (item 3) may matter more.

### 15. Leave the fisheye JPEG quality at 85

`--fisheye-quality 70` was suggested in the testing report and then tested.
The fisheye pictures of the 27th were re-encoded at both 85 and 70, then
replayed:

- 6 of 66 recordings lost their dodge, and several came 0.15–0.4 s later;
- there were 12 % more clutter blobs.

Keep the default. Redoing the fisheye's colour calibration (item 2) is still
the fix for the slow fisheye.

### 16. High side lobs: throw a few on purpose (you, 5 min, dry run)

- From the sides, throw a few lobs that rise more than a metre above your
  hand. They are still the hardest throws: in simulation, 50–62 % are dodged.
- Undodged ones now leave a recording: a "seen" folder whose `events.jsonl`
  has a `throw_seen` line with `"left_top": true`.
- Mark them in Pupper Dodging View, so the next analysis has real examples.
- A ball lifted by hand near the robot may also leave such a recording. That
  costs SD card space, never a dodge.

### 17. If the robot turns or falls sideways mid-dodge again

The MuJoCo study never reproduced the sideways fall in recording
20261127-175101, a 31° turn mid-dodge. If it happens again:

1. Press **Keep the last 3 s** in Pupper Dodging View straight away.
2. Note whether a foot caught or a leg screw was loose (item 4).
3. Claude can then compare the joint data.

