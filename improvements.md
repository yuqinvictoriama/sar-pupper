# Improvements: what to do or redo on the Pupper

One list for everything still open. Each item says what to do, why, about how
long it takes, and where the full steps are. Items marked **(you)** need you
at the robot. Items marked **(code)** are changes still to be made in the
code; most need a test on the robot afterwards.

Three Claude sessions write this file, each in its own sections:

- **Sound navigation and running the demo (30 Nov)**, from the "Demo path navigation" session.
- **Projectile dodging: calibration, room, rolling balls, two balls**, from the
  "System limits" session.
- **Projectile dodging: speed, camera rate, robot response** (items 11–17),
  from the "Issues" session.

---

## Sound navigation and running the demo (30 Nov)

From the "Demo path navigation" session, 30 Nov. This covers the list of demo problems from 29 Nov. Everything
below is pushed (`e4f8436` and later). **None of it has run on the Pupper yet**: it was not on the network
(no answer on 10.16.140.135 or 192.168.1.73) while this was done. It is tested in simulation and with the test
suite only.

### Update 30 Nov: Mission Control archived; the demo runs from the terminal

You decided to run the demo and the rehearsals only from the terminal with `stripped-run.md`. So:

- **Mission Control is archived** in `sound-navigation/archive/mission-control/`. That covers the web page, its
  server on port 8078, its test and the Mac double-click file. `robot/start_demo.sh` no longer starts it, and
  closes an old one if it finds one. The `--mission-control` / `--no-mission-control` flags are accepted and
  ignored. The archived copy still runs in simulation for a look
  (`python3 archive/mission-control/mission_control.py --sim`), and its README says how to restore it.
- **`tools/pupper` talks to ROS directly now, so it runs on the Pupper** (over ssh, from
  `~/sar-pupper/sound-navigation`): `python3 tools/pupper watch`, `start`, `found`, and so on. It reads the
  snapshot navigation publishes on `/nav/telemetry` and sends commands on `/nav/command`. It sets up ROS
  (`robot/env.sh`) by itself, and on a Mac it says where to run it. `--url` is gone.
  - The commands and the live screen are the same as before.
  - After each command it now prints what navigation answered (the stage, the cue and new events). If
    navigation is not running it prints `NOT SENT`.
  - `watch` shows the commands typed in every other terminal.
- **What Pupper hears, live:**
  - `python3 tools/pupper watch` shows the last bearing (marked when navigation did not use it), the agreed
    direction and how many bearings back it, and the step it is walking.
  - Each raw bearing with its quality check is in the robot log. To follow it live on the Pupper:
    `tail -n 20 -f /tmp/sar-demo/robot.log | grep --line-buffered "bearing"`. Those degrees are positive to the
    right.
- **`tools/pupper dodge arm` does every step**, as the page's Arm button did:
  1. checks the dodge node is running;
  2. asks once;
  3. stands Pupper up if needed (`robot/stand_up.sh`);
  4. allows motion;
  5. arms;
  6. checks the dodge node says ARMED within 6 s.
- **`tools/pupper stand | relax | game start | game stop`** run the scripts in `robot/` directly.
- **Checked on the laptop:**
  - The new `tools/pupper` has 14 tests against the real navigation node on a stand-in ROS. The whole suite
    gives 123 passed.
  - An independent agent checked about 150 commands in `stripped-run.md` against the code; its findings are
    fixed.
  - 100 simulated runs: 96 reached the cover and none walked into it. The mission code is unchanged; only
    comments changed.
  - Every script in `sound-navigation/` passes `bash -n`.
- **Not checked on the Pupper:** how long each command takes there. Each `tools/pupper` call starts a small ROS
  node and waits for navigation to be found, so expect 1–3 s per command; this has not been timed. Time it at
  the first rehearsal: the stop (`robot/relax.sh --now`) does not depend on it.

Where this section below says "Mission Control" or "the button", read `tools/pupper` on the Pupper.

### What you need to do, in order (you)

1. **Turn the Pupper on and find its address** (`stripped-run.md` §2.1). Then
   `ssh -i ~/.ssh/id_ed25519_pupper -o IdentitiesOnly=yes pi@<address>`.
2. **First pull after the folder rename (about 5 min).** `path-navigation/` is now `sound-navigation/`, and the
   old name is a link to it. On the Pupper, the old folder has untracked data (`data/`, `models/`), which
   stops a plain `git pull`. Follow `stripped-run.md` §2.4 (the same as `sound-navigation/DEPLOY.md`, "The first pull after the rename") step by step.
   It moves the untracked files aside, pulls, and copies them back. Every later pull is a plain
   `git pull --ff-only`.
3. **Start the stack the new way:**
   `bash ~/sar-pupper/sound-navigation/start.sh --dodge` (the full demo). Without `--dodge` you get sound
   navigation only.
   - The last lines should say the walking controller is loaded.
   - Gemini is off. Pupper speaks the recorded lines instead.
4. **Stand up and relax without a gamepad:** `bash robot/stand_up.sh`, then `bash robot/relax.sh --now`.
   Time how long `relax.sh --now` takes to act: with no gamepad it is the stop. It has never been timed.
5. **Rehearse one take with `stripped-run.md` only** (no web page), with motion on, in a clear space:
   - Check that Pupper steps toward the first "Help!" within about 10 s.
   - Check that it stops in front of the cardboard on its own.
   - Then send `found` and start the game with `tools/play_game.sh` from the laptop.
6. **Check the cover stop at full walking speed** with the real cardboard. Straight ahead it should stop about 0.6 m from
   the camera (`gauntlet.obstacle_stop_range`). If it comes closer than 0.4 m, raise that value in
   `config/demo.yaml`.
7. **Voice:** start.sh copies the 14 recorded lines into `personality/clips/` without overwriting recordings
   already there.
   - The recordings were made on a Mac (voice "Samantha"), so a robot that kept Gemini's 29 Nov recordings
     will mix two voices.
   - To use one voice, delete `personality/clips/*.wav` on the robot before starting.
   - Check that `espeak-ng` is installed, as the fallback: `which espeak-ng`.
8. **Decide on Gemini Live for filming.** My recommendation is to keep it off (see "Gemini Live" below).

### What changed, point by point

**1. Pupper sometimes could not stand up at start-up.** Two causes, found in the code (no robot logs could be
read):
- Every controller starts inactive. Stand up only worked through the lab's robot server on port 8000, and
  that server runs only when Pupper's voice is started. Without it, Stand up failed.
- `gemini_walk` itself can fail to load while the cameras, terrain, sound and navigation all start at
  once, because the Pi's four cores are full.

Fixes:
- `robot/legs.sh` talks to the controller manager directly. It loads `gemini_walk` if the launch missed it
  and reports its state.
- `start_demo.sh` loads it after the controllers come up and prints a plain line at the end:
  "walking controller: loaded, not active (Pupper lying down)", or the problem.
- `robot/stand_up.sh` and `robot/relax.sh` work with or without the voice server. They check that the
  controller really switched, and the last line says OK or FAILED.
- `stand_up.sh` refuses if Pupper is tilted or being moved.
- `start_demo.sh` also now warns about homing (legs off the floor), the battery, and the `llm-agent`
  service, as projectile-dodging's start does.

**2. Buttons that did not do the whole job.** Each Mission Control button was traced to what it really does on
the robot.
- **Stand up and Relax** now run `robot/stand_up.sh` and `robot/relax.sh`, the same scripts as the terminal.
- **Arm dodging** now does every step a dodge needs, in order:
  1. It refuses with a clear message if the dodge node is not running (start with `--dodge`).
  2. It offers to stand Pupper up and turn on Allow motion, with a confirm.
  3. It arms.
  4. It checks that the dodge node really says armed within 6 s.

  When it cannot arm, the button says why (motion off, run paused, at the cover, and so on). It is never
  armed at the cover: in simulation, a dodge there pushed Pupper into the cardboard.
- **End** now also disarms dodging. Before, dodging could stay armed after a take.
- **Found: comfort** replaces the phrase button (point 9).
- One thing does not change: `projectile-dodging/robot/watch.sh arm` must not be used inside the demo.
  Navigation re-sets the dodge node's arm state every second, so it would be undone. Use
  `tools/pupper dodge arm` or the button.

**3. Mission Control or the terminal?** Mission Control is not connected to a terminal.
- It is a small web server on the Pupper.
  - Its buttons publish fixed commands on `/nav/command`, call the stand-up, relax and game scripts, or run
    a fixed list of read-only checks.
  - It cannot run arbitrary commands, by design.
- `tools/pupper` is a terminal client of that same server, so the server must be running either way. It
  starts with the stack.

The options:

| | For | Against |
|---|---|---|
| Buttons only | One page shows the state; confirms; nobody types during a take | A button that does one step of a six-step job fails silently; the page can be stale after a `git pull` (restart needed); no way to start or stop the stack |
| Terminal only | You see exactly what runs and every error; works when the page is not open; covers start, stop and recovery | Typing under pressure; SSH addresses change; no picture of where Pupper is |
| Both, every button calling the same script as the terminal | One implementation, so they cannot disagree; the terminal is always the fallback | More work (now done for Stand up, Relax and Arm dodging) |

**Recommendation:** run the take from the terminal with `stripped-run.md`, as you asked. Use the terminal for
starting and stopping either way. Keep the page open on a second screen only to watch, if that helps.

**4. `stripped-run.md`** (repo root) is the whole demo from a terminal:
- the commands and which machine each runs on;
- the scripts;
- the flow of a take, with who does what;
- between takes, stopping, and emergencies (a symptom → command table);
- precautions.

One agent wrote it and two others checked it independently, one command by command against the code and one
by rehearsing a whole take against the simulator. Their fixes are in. The rehearsal also showed that
`bash stop.sh --help` used to stop everything: `stop.sh` and `stop_demo.sh` now refuse unknown options, and
refuse to run on a Mac, where they would kill the laptop's own processes.

**5. A `sound-navigation/` folder with its own `start.sh` and `DEPLOY.md`.**
- Everything for sound navigation was already in one folder, under the name `path-navigation/`, so it was
  renamed: navigation, the sound module and the partner's `sound-localization/` script, Mission Control,
  the simulator and the tests.
- `path-navigation` remains as a link, so old commands still work.
- New in it:
  - `start.sh`: robot stack, sound module, navigation (motion off), terrain agility, Mission Control and the
    recorded voice. Gemini, the phrase detector and the dodge node are off. Flags: `--dodge`, `--gemini`,
    `--stand`, `--no-voice` and others; `bash start.sh --help` lists them.
  - `stop.sh` and `DEPLOY.md`.
  - `robot/stand_up.sh`, `robot/relax.sh`, `robot/legs.sh` and `tools/play_game.sh`.

**6. Step-and-listen: Pupper moves as soon as it has a sense of the direction.**
- On the first usable "Help!", Pupper turns toward it and walks 0.3 m (`seek.step_m`).
- It stops and listens for up to 6 s, blends the new direction in, and steps again.
- It commits to its line once 3 bearings agree within 15°, or after 6 steps. It then walks the line with the
  listening stops every metre, as before.
- A single far-off bearing counts as an echo unless it repeats.

Two independent simulation runs (one by the agent that built it, one by a second agent with its own sound
model) give the same result:

| | Before | After |
|---|---|---|
| First forward step after the first call (median) | 28–31 s | 9.5 s |
| Runs still waiting after 30 s | 184 of 360 | 17 of 360 |
| Reaches the cover | 69–73% | 84% |
| At bearing error 5° / 10° / 20° | 91–93% / 73–80% / 43–45% | 95–98% / 89–91% / 65–67% |
| Walked into the cover | 0 | 0 |

- Every remaining failure is a wrong line from echoes: Pupper stops beside the cover or at the floor end. It
  never stalls.
- The second agent also found that a step could be taken while the camera node was dead. That is fixed: a
  step now holds if terrain agility goes quiet, as the walk already did.

**7. Gemini Live said the victim was found when they had not been.** Causes, from the code:
- Gemini listens on the same DJI microphones as navigation, so the person standing next to Pupper is the
  loudest voice it hears. The real survivor behind the cardboard is faint, and the browser's noise
  suppression makes them fainter still.
- It sees that person in its camera frames.
- It keeps the same conversation across takes, so earlier comfort lines and names stay in its memory.
- The Live model answers every turn it hears; a prompt cannot make it stay quiet.

Fixes made:
- The prompt now says that until Pupper arrives at the cover it has reached nobody, and that a voice close by
  is a bystander, never the survivor.
- On duty, Gemini may only stop or lie down. Before, it could also do "what your team asks for by name".

The real fix is to run without Gemini (point 12).

**8. The gap between a direction shown in Mission Control and Pupper walking that way.**

Fixed:
- It waited for 2 agreeing bearings, or 12 s after one, even while the page already showed a fix.
- After turning it doubted again (up to two more turns) before the first step.
- A turn that did not finish was held after 14 s.
- The walking-controller check paused the run on a stale list just as Pupper had to move.
- Directions sent by clicking the compass during the walk were dropped.
- The phrase detector being missing stopped Start.
- Walk-arounds put terrain into a hold.
- Two bugs in the code that homes in on the cover:
  - it under-turned toward the cover;
  - the floor-end stop measured walked distance, not distance from the start.

Not changed, by design:
- With Allow motion off, nothing moves (a dry run).
- Bearings are not used while Pupper moves or talks, or for 0.6 s after it stops.
- A restart of navigation turns motion off again.

**9. The phrase detector is gone from the mission.**
- When Pupper reaches the survivor, end the search with `tools/pupper found` (or Mission Control's
  **Found: comfort**, or `found` in its console).
- It works from any stage of a run and clears dodging. `phrase` is kept as another name for it.
- The detector no longer starts (`--keyword` brings it back, for tests).

**10. Obstacles: stop, never walk around.**
- Something tall in the lane in front stops Pupper (stage "At the cover"). It never walks around and never
  backs off. It waits for the operator: `found`, or `resume` if it was not the cover.
- `resume` walks on only once the lane is clear.
- Terrain agility is therefore on by default in `start.sh`. Without it nothing would stop Pupper at the
  cardboard.

**11. Gemini switching languages.**
- The Live model Pupper uses takes no language setting: it picks the language from what it hears. Noise,
  accents and its own echo through the DJI microphones set it off.
- The "respond only in English" rule is now the first line of the prompt.
- With Gemini off (point 12), Pupper's recorded lines are English only.

**12. Run without Gemini Live? Yes, for filming (recommended).**
- With Gemini off:
  - the false "found", the language switches, and speech that does not match the motion all go away;
  - every line is the same in every take and comes at the right moment;
  - Stand up still works.
- What you lose:
  - the comfort conversation (Pupper's questions to the survivor), free chat, and voice commands;
  - the comfort line remains, as a recording (since the 30 Nov night one shorter line in the opening line's voice, no breathing exercise, ending with the offer of Lane Hound).
- `start.sh` runs this way by default; `--gemini` brings it back.
- If you do bring Gemini back, start a fresh session before every take: press the power button, then WAKE
  PUPPER.
- A stronger fix needs a change in the lab's Gemini app (`geminiLive.ts`): mute its microphone and camera
  from the start event until the saved event. That code was not changed: it is the lab's.

**13. Subway surfers from the terminal.**
- After `found`, run this on the laptop:
  `sound-navigation/tools/play_game.sh <address>`
  - It starts the player on the Pupper.
  - It opens the SSH tunnel.
  - It opens the game's page in the laptop's browser, where the laptop's webcam sees the human player.
- Ctrl+C closes the tunnel; `--stop` stops the player.
- I chose this over turning Mission Control's page into the game: the game's page needs the webcam, which the
  browser allows only on `localhost`, so the tunnel is needed either way.
- The player itself has still never run on the real Pupper.

**14. Standing up with no gamepad.** Covered in point 1:
- `bash robot/stand_up.sh` stands Pupper up;
- `bash robot/relax.sh --now` relaxes it;
- `bash start.sh --stand` stands it up at the end of start-up.

With no gamepad there is no hardware e-stop. Keep `bash robot/relax.sh --now` typed and ready in a terminal
of its own (the STOP terminal in `stripped-run.md`) during every take, and type nothing else there: anything
typed after it is added to the same line and breaks it.

### Still open

- **(you)** Everything above on the real Pupper: steps 1–6 of the list at the top.
- **(code)** With a large bearing error (20°) only about two runs in three reach the cover in simulation.
  Fewer echoes in the room (keep the survivor away from walls and corners) helps more than code.
- **(code)** The second listen at 2 m can come straight after Pupper commits to its line. Its trigger counts
  the zig-zag of the steps as distance. Low impact.
- **(code, optional)** Mute Gemini's microphone and camera during the search in the lab's app (point 12), if
  Gemini comes back.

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

### 3. Rear cameras on one USB controller: done, nothing to do

- **Decided 28 Nov:** both rear cameras stay on `xhci-hcd.0`. The other
  controller's sockets are the only ones the microphone receiver's plug fits.
- **It costs nothing.** The left camera was on `xhci-hcd.1` from 16:13 to
  17:40 that day. On the same evening and code, the rear cameras ran at:
  - 21.7 and 24.1 pictures a second with both on one controller (14 recordings);
  - 22.2 and 24.8 with one moved (50 recordings).
  - With the node running, the Pi's processor is the limit, not USB.
- **After any plug moves:** `python3 tools/find_cameras.py --assign` on the
  Pupper, covering the robot's left rear camera when asked.
- The SanDisk stick is Pupper's system drive: never unplug it while Pupper is on.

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
   cameras. That tells us whether the half-size search gets the second
   ball known in time.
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

