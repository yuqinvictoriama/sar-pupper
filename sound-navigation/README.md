# Sound navigation: the demo, start to finish

For a shareable explanation of the microphone layout, GCC-PHAT math, confidence filters, and connection to the upstream terminal tools, open [Pupper sound localization system](docs/sound_localization.html) in a browser. The HTML is self contained and can be sent directly to teammates or printed to PDF.

For an isolated Help word detector with configurable phrases, see [the standalone phrase experiment](experiments/README.md). It reuses the existing keyword model and reports detections without changing navigation.

The same [sound experiments guide](experiments/README.md#run-the-srp-test) includes `experiments/localize_srp.py`, a separate six-pair spherical-wave SRP-PHAT direction test for the 120 × 234 mm microphone rectangle. It does not replace the navigation localizer.

This is the module that runs the demo (the folder was `path-navigation/`; that name stays as a link). Pupper listens for a cry for help, turns to the first bearing it hears and steps towards it, stopping to listen and re-aim after each short step until the bearings agree, walks to the voice (stopping for anything tall in its way, never walking round it), asks the survivor to call again, stands still to dodge thrown balls, stops in front of the cardboard sheet the survivor hides behind, and waits; the operator says the survivor is found (`found`), and Pupper stops searching and comforts them. `plan.md` is the why. This file is how to run it, [`DEPLOY.md`](DEPLOY.md) is how to deploy, start, stand up and stop it from a terminal, and **"Demo instructions" below is the one place the team's set-up and script live.**

**Status, 2026-12-01.** **Mission Control is archived:** the page and its server on port 8078 are in [`archive/mission-control/`](archive/mission-control/README.md), and `start.sh` no longer starts them. The demo runs from terminals, following [`../stripped-run.md`](../stripped-run.md). `tools/pupper` now runs on the Pupper and talks to ROS directly ("From a terminal: `tools/pupper`").

**Status, 2026-11-30.** **Step and listen:** Pupper sets off on one usable bearing, walks 0.3 m towards it (`seek.step_m`), stops and listens (up to `seek.listen_s`, 6 s), takes the new bearing in, and steps again, until 3 bearings agree (`sound.min_bearings`) or after 6 steps (`seek.max_steps`); then it commits to its line. **No walk-arounds or back-offs:** something tall in the lane within 0.6 m (`gauntlet.obstacle_stop_range`) stops Pupper (the "At the cover" stage) until the operator says; `resume` walks on only once the lane is clear. **The phrase detector is out of the mission:** the operator ends the search with `found` (`python3 tools/pupper found`). **Gemini Live is off by default** (`start.sh`; `--gemini` brings it back): Pupper speaks its scripted lines. 360 simulated runs (commit bec804e): the first forward movement after a median of 9.5 s instead of 30.6 s, success 84.2 % instead of 68.9 %, none touching the cover.

**Status, 2026-11-28.** **The obstacle course is gone from the demo** (decided 2026-11-27): no step-over bar and no slab to scale across. The first 2 m are open floor, and terrain agility only reports what is in front and finds the cover (since 30 Nov navigation stops for anything tall rather than walking around it). Pupper does not need to see the survivor. It stops in front of the cardboard, the search is ended (since 30 Nov by the operator's `found`; on 28 Nov it was the phrase "You found me, Pupper!"), Pupper stops searching and starts the comfort steps, and the survivor puts the cardboard down while Pupper talks with them. The idea of circling the sheet until Pupper sees the survivor is dropped. Built and tested off the robot only: 92 tests (the 24 phrase-detector tests skip without the phrase model), and a simulation of the whole run (see "What is verified and what is not" for how often it ends in front of the cover). **None of it has run on the robot.** The sound-direction module is now your partner's code (`sound-localization/`, his commit ca06155), run unchanged by `robot/sound_node.py`; it has been tested on synthetic four-channel recordings only, never with the DJI receiver on the Pupper. [`SOUND_INTEGRATION.md`](SOUND_INTEGRATION.md) has how it was joined, what was measured and what to fix. "What is verified and what is not" near the end says exactly which claims rest on what.

## Start here

**On a laptop, no robot (the navigation logic in simulation),** from `sound-navigation/`:

```bash
python3 -m pytest tests -q                  # the tests (needs pytest, numpy and pyyaml)
python3 sim/course_sim.py --runs 100        # the whole run in 2D, 100 different rooms
python3 tools/soak_sim.py --runs 500        # randomised runs with faults injected
```

The archived Mission Control page still runs in simulation, for a look only: `python3 archive/mission-control/mission_control.py --sim` (port 8078), or double-click `archive/mission-control/mission-control.command` on a Mac. It controls nothing on the robot ([`archive/mission-control/README.md`](archive/mission-control/README.md)).

**On the Pupper (the real run):**

```bash
bash ~/sar-pupper/sound-navigation/start.sh            # add --dodge for the dodge node, --gemini for Gemini Live
```

`start.sh` runs `robot/start_demo.sh` with the demo's flags: the sound module (the DJI receiver must be plugged in, in Q mode: "Wiring in the sound module"), navigation (motion off), terrain agility and Pupper's scripted voice; Gemini off, no phrase detector, no dodge node unless `--dodge`. Then, in terminals on the Pupper (from `~/sar-pupper/sound-navigation`): `bash robot/stand_up.sh`, `python3 tools/pupper motion on`, `python3 tools/pupper start`, with `python3 tools/pupper watch` as the live view. Stop everything with `bash ~/sar-pupper/sound-navigation/stop.sh`. **The whole run, terminal by terminal, is [`../stripped-run.md`](../stripped-run.md)**; `DEPLOY.md` is deploying, starting and stopping. Read "First time on the robot" before doing this for the first time.

---

## Demo instructions

**For filming (2026-11-29), follow [`../DEMO_DAY.md`](../DEMO_DAY.md).** Where it differs from what follows, it wins: the take runs from terminals ([`../stripped-run.md`](../stripped-run.md)); the survivor calls "Help!" every 5 s throughout; dodging is armed when the team signals, by the operator's `python3 tools/pupper dodge arm` / `dodge disarm` (`gauntlet.team_signal`), not by the 3 m and 5 m markers; the operator's `found` ends the search from any stage; comfort hands over to the subway-surfers game (`tools/play_game.sh <address>` from the laptop, or `python3 tools/pupper game start` on the Pupper in comfort; `/mission/mode`).

Everything the team needs to set up and run the demo. `python3 tools/pupper watch` shows the cue for the people in the room live, one at a time, in the operator's terminal; there is no page in large type any more, so the operator passes the cues on.

### Materials

| Item | Specification | Qty |
|---|---|---|
| **Cover** (hides the survivor) | A sheet of cardboard or a board, **at least 1.2 m wide and 0.8 m tall**, matte, not floor-coloured, not green. It must stand on its own (a box behind it, or two folded flaps as feet) | 1 |
| **Balls** | The neon green foam pickleballs, 74 mm | 6–8 |
| **Markers** | Flat tape, 30 cm strips: the start mark, three pairs of side markers, two thrower spots. Not cones (a cone is an obstacle) | 1 roll |
| **Tape measure** | 8 m or longer | 1 |
| **Sound module** | DJI Mic 3 receiver in **Q (Quadraphonic)** mode on the Pupper's USB, and four transmitters fixed at the corners of a **120 mm × 234 mm** rectangle on Pupper's back: TX1 front-left, TX2 front-right, TX3 back-left, TX4 back-right, all at the same height. All charged | 1 + 4 |
| **STOP terminal** | No gamepad (all four USB sockets are taken): a Pupper terminal with `bash robot/relax.sh --now` typed and not sent (`../stripped-run.md` §1) | 1 |
| **Battery** | Charged, plus a spare. A run is 2 to 3 minutes, more with the comfort steps | 2 |
| **Laptop** | On the robot's network: the operator's terminals (ssh to the Pupper) | 1 |
| **Floor** | About **8 m long and 7 m wide**, flat, matte, evenly lit | – |

### The course

Lay the tape measure from the start mark to where the cover will stand. That is **the line**. Every distance is read off that tape, from the start mark. **Take the tape measure away before the run**: it is an obstacle too.

```
 metres  0                                   2.0   3.0             5.0  ~5.1  5.52   5.97
         |-----------------------------------|-----|===============|----|-----|▓▓----survivor
       start                               second first-throw  last-throw Pupper cover
        mark                                 call    markers     markers  stops
         |<------ first 2 m: open floor ----->|<------- dodging, while the team says so ------->|
                                              Thrower L: 3 m left of the line, level with 4.0 m
                                              Thrower R: 3 m right of the line, level with 4.0 m
```

| Place | At | How |
|---|---|---|
| **Start mark** | 0 m | A small cross Pupper stands over. It may face any way; facing away from the survivor shows off the turn |
| **Second-call markers** | 2.00 m | One each side, **1 m off the line**. Pupper stops for the second call between here and about 2.8 m |
| **First-throw markers** | 3.00 m | One each side, 1 m off the line |
| **Last-throw markers** | 5.00 m | One each side, 1 m off the line |
| **Cover**, near face | about 5.52 m | Centred on the line, square to it, about 0.45 m in front of the survivor. Pupper stops about 0.4 m short of it |
| **Survivor** | Behind the middle of the cover | Sitting or crouching, out of sight, head within half a metre of the cover |
| **Throwers** | 3 m either side of the line, level with 4.0 m | Mark the two spots. They do not move during the run |

Measured on the demo floor on 2026-11-29: start 0 m, second listen 2 m, throws 3 to 5 m, survivor 5.97 m (the cover's 5.52 m is assumed, 0.45 m in front). These numbers are `course:` in `config/demo.yaml`, which the simulation and the cues for people use.

**Navigation is never told where the survivor is**, neither the distance nor the direction. It turns to the voice from its own sound fix, judges the second listen against its own first line, and takes a tall thing ahead at least 0.8 m wide (`arrive.cover_min_width`) for the cover at whatever distance it turns up. `test_navigation_is_never_told_where_the_survivor_is` runs the same mission with the survivor's place in the config at 3 m and at 9 m and checks every command is the same; `test_it_finds_the_survivor_wherever_they_are` moves the survivor in the simulation to 3.6 m and 7.0 m. So the survivor can move without any change on the robot; if you change the layout, change `course:` too only so the simulation and the map match, and run `python3 sim/course_sim.py --runs 100`.

Rules for the floor:

- **Nothing across the line.** No tape, no cables, no marker in Pupper's path: a stripe on the floor looks like an obstacle to the camera, and Pupper would stop for it. All markers sit 1 m to the side.
- **1 m clear either side of the line** for things, **1.5 m** for people. Thrower spots are 3 m out.
- **No neon green or yellow-green** near the course, clothes included. The balls are the only green thing.
- **Same floor and lighting as the calibration.** If the room or the lights change, redo the floor and ball colours.

**Nothing on the first 2 m (since 2026-11-27).** The step-over bar and the slab are no longer part of the demo. If something tall is in the way anyway (a bag, a chair leg), Pupper stands still in front of it (within 0.6 m) and walks on by itself once its lane has been clear for 1 s (`gauntlet.lane_clear_s`). It never walks around anything, and never takes a stop for arriving: only the operator's `found` ends the search (since the 30 Nov evening; before, the first such stop was final, "I'm here", and dodging could not be armed). Clear it away.

### Who does what

| Role | Job |
|---|---|
| **Operator** | Keeps the STOP terminal in front of them the whole time (`bash robot/relax.sh --now` typed, Return to stop). Starts the run from a terminal (`python3 tools/pupper start`), and ends the search with `python3 tools/pupper found` once Pupper has stopped at the cover. Stays quiet |
| **Survivor** | Hidden behind the cover. Makes the first call, the second call, and answers Pupper at the cover |
| **Thrower L, Thrower R** | Lob balls from their marks, only inside the throw window |
| **Everyone else** | 1.5 m from the line and silent until Pupper says "I've got you" |

### The run, step by step

| # | Pupper does | Pupper says | The team does |
|---|---|---|---|
| 1 | Operator sends `start`. Pupper stands still | "Pupper, on duty. If you need help, call out. I will come to your voice." | Silence. Survivor waits for the line to finish |
| 2 | Listens | – | **First call.** Survivor calls **"Help! Help me!"** loudly toward Pupper, once every 4 s |
| 3 | On the first usable bearing: turns towards the voice and steps 0.3 m, stops and listens (up to 6 s), re-aims, steps again, until 3 bearings agree (at most 6 steps) | "I hear you. Keep calling. I'm coming to you." | Survivor **keeps calling every 5 s, all the way** (Pupper listens at its stops on the way) |
| 4 | Walks the open floor along the line to the voice, slowly. Every metre it stands still for up to 6 s and listens, and turns toward the voice. Something tall in the lane: it stops (step 8) | – | Survivor keeps calling. **No throws.** Nobody near the line |
| 5 | Stops at the 2 m markers | **"Call out again, so I can find you."** | **Second call.** Survivor waits for the sentence to end, then calls **"Help! Help me!"** twice, 2 s apart, then stays quiet. Everyone else silent |
| 6 | Turns a little toward the voice and walks on, slowly | – | Throwers get ready |
| 7 | Walks from the 3.0 m markers to the 5.0 m markers, dodging | "Something flew past me. I'm okay. Still coming." after a dodge | **Throw window.** Throwers follow the throwing rules below |
| 8 | Stops in front of the cover (it does not decide it has arrived, and says nothing) | – | Throwers stop. Silence |
| 9 | Holds still and waits for the operator | – | Survivor, still behind the cardboard, calls to Pupper. **The operator sends `found`** (`python3 tools/pupper found`) |
| 10 | Stops searching and stands still: the comfort state | "I've got you. You're not alone now. Would you like to play a game with me? It's called Lane Hound, my version of Subway Surfers." (the recorded line; with `--gemini`, "I've got you. You're not alone now." and then its questions) | **Survivor puts the cardboard down** (slowly, away from Pupper, not onto it), then answers: name, hurt or not, can walk or not, anyone else. The audience may react now |
| 11 | Reports to the team | "Team: survivor found, behind cover…" | Operator sends `end` |

### The two calls and the end of the search

| | When | Survivor says | Until |
|---|---|---|---|
| **First call** | After Pupper's opening line ends | "Help! Help me!" every 4 s | Pupper walks its line (after its short steps) |
| **Second call**, about 2 m in | After Pupper says "Call out again, so I can find you." | "Help! Help me!" **twice, 2 s apart** | Done after two |
| **The end of the search** | Pupper stands in front of the cardboard | Calls to Pupper; the operator sends `found` | Pupper says "I've got you" |

- **Wait for Pupper to stop talking before calling.** While it speaks it cannot listen; it waits about a second after its own line before it trusts what it hears. The cue in `tools/pupper watch` says when it is the survivor's turn.
- **Why the second call:** the sound module is taken to be good to about ±5°. One fix at the start would put Pupper up to 0.5 m to one side of the survivor after 6 m; a second fix with about 4 m to go brings that to about 0.3 m, inside a 1.2 m cover. If Pupper hears nothing within 6 s it carries on along its first line.
- **No phrase ends the search** (since 2026-11-30). "You found me, Pupper!" (and the older "You saved me, Pupper!") no longer does anything: the phrase detector is not part of the mission.
- **Pupper never has to see the survivor.** The operator's `found` alone ends the search, from any stage. The cardboard stays up until Pupper has started comforting them.
- **Between calls the survivor is silent.** So is everyone else: to the microphones, any voice is a direction.
- **One bearing per call, and a pause makes the next one.** The sound module locates a sound once, as it starts, and then waits for quiet before it will locate another. "Help! Help me!" is one call; keep at least a second of silence between calls. A shout that is too quiet gives nothing at all (it must reach the module's threshold, `dji.threshold`; tune it in the room, see `SOUND_INTEGRATION.md`).

### Throwing rules

- **Only while Pupper's body is between the 3.0 m and 5.0 m markers.** The cue in `tools/pupper watch` says "THROW WINDOW OPEN" and "STOP THROWING".
- **Underhand lobs only**, released at waist to chest height, peaking between the thrower's shoulder and about 30 cm above their head.
- **From the marked spots**, 3 m to the side. Balls then arrive from Pupper's side, where it dodges best, and its escape is forward or back along its own line.
- **One ball in the air at a time, at least 3 s apart.** Throwers alternate: left, right, left. Expect four to eight throws.
- **Never before the 3 m markers.** The dodge reflex is switched off until the second call is done.
- **Stop when Pupper stands still in front of the cardboard.**
- Balls that land stay where they are until the run ends.

### Before every run

- [ ] Battery charged; the STOP (`bash robot/relax.sh --now`) tested once today and typed again.
- [ ] Course measured from the start mark; tape measure removed; first 2 m clear; no balls left in the lane.
- [ ] Colours calibrated in this room and this light (floor, ball).
- [ ] DJI receiver plugged in and in Q mode; four transmitters on, at their corners (TX1 front-left … TX4 back-right). `ros2 topic echo /sound/status` (after `source robot/env.sh`) says `"alive": true` and names the receiver.
- [ ] `python3 tools/pupper` on the Pupper: nothing on its `systems` line says "missing" (IMU, walking, sound, terrain, dodge, voice).
- [ ] **Direction check:** one call from the cover with Pupper on the start mark. The bearing in `grep --line-buffered "bearing" /tmp/sar-demo/robot.log` points at the cover (degrees positive to the RIGHT there). (Left and right swapped? See "Wiring in the sound module".)
- [ ] **Found check:** motion off, `start`, then `found`: the stage jumps to RESCUE (Comfort). `end`.
- [ ] Pupper on the start mark, **standing**; `motion on` sent; everyone in place; quiet.

### If something goes wrong

| What happens | What to do |
|---|---|
| Pupper says "I can't hear anyone yet" | Survivor calls louder and keeps the 4 s rhythm. Check nobody else is talking |
| The sound module is not giving bearings | Operator sends the direction of the cover by hand: `python3 tools/pupper bearing 30` (degrees, **left positive**). That bearing is used as the fix. Afterwards: the last line in `ros2 topic echo /sound/status`, or "SOUND MODULE PROBLEM" in `/tmp/sar-demo/robot.log`, says why (receiver not found, not in Q mode, or calls flagged) |
| Pupper turns the wrong way | Operator sends `end`, puts Pupper back, starts again |
| Pupper settles onto the floor | That is a safe abort. `tools/pupper watch` says "Pupper has stopped". Stand it up (`bash robot/stand_up.sh`), then `python3 tools/pupper resume` |
| Pupper stops in front of something that is not the cover | It stands still: it never walks around anything or backs off. Clear it away; it walks on by itself 1 s after its lane is clear. It is not "arrived": dodging can still be armed |
| Pupper stops at the cover and waits | It is waiting for the operator: `python3 tools/pupper found` |
| A ball knocks Pupper over | It pauses. Set it on its feet (`bash robot/stand_up.sh --again`), then `python3 tools/pupper resume` |
| Pupper stops for the second call and hears nothing | It carries on along its first line after 6 s. Nothing to do |
| `found` sent by mistake | `python3 tools/pupper resume` goes back to where it was |
| Anything else needs a hand on the robot | Touch the joystick: the run pauses, and carries on about a second after you let go |
| Anything looks unsafe | **E-stop. Always** |

If a part is not ready on the day, each of these is still a working demo:

| Not ready | Do this instead |
|---|---|
| Sound bearing | Pupper turns to a bearing the operator sends by hand, `python3 tools/pupper bearing <degrees, left positive>` (first and second call) |
| Terrain agility | No fallback for the demo. With `--no-terrain` (tests only) navigation holds the run on the approach ("terrain agility has gone quiet") once motion is on, and nothing would stop Pupper at the cover. If `/terrain/state` keeps coming but `/terrain/obstacles` stops, Pupper stands still after `safety.scan_stale_s` (0.75 s) and says HOLD after `safety.scan_hold_s` (10 s): it never walks on an empty list from a scan that has stopped |
| Dodging | `start.sh` without `--dodge`; the throwers stand down |
| Gemini | Nothing to do: off by default since 2026-11-30 (`start.sh`; `--gemini` brings it back). Pupper's scripted voice says the call-outs (recordings, else espeak-ng); `--no-voice`: the lines appear in `tools/pupper watch` only |
| One stage only | `python3 tools/pupper goto gauntlet` (or `approach`, `second-call`, `cover`) starts the run from that stage: place Pupper there first, facing along the line |

---

## From a terminal: `tools/pupper`

**Mission Control is archived (30 Nov).** The page and its server on port 8078 are in [`archive/mission-control/`](archive/mission-control/README.md): the team runs the demo from terminals with [`../stripped-run.md`](../stripped-run.md), and the page's buttons were a second way to send the same commands. `start.sh` and `robot/start_demo.sh` no longer start it (they close an old one if they find it); `--mission-control` and `--no-mission-control` are accepted and ignored.

`tools/pupper` runs **on the Pupper** (over ssh), from `~/sar-pupper/sound-navigation`, as `python3 tools/pupper <verb>`. It talks to ROS directly: it reads `/nav/telemetry`, the snapshot `robot/nav_node.py` publishes five times a second while someone listens, and sends commands on `/nav/command`. It sources `robot/env.sh` by itself. On a Mac it only says how to log in to the Pupper and run it there. Several can run at once: `watch` shows the commands sent from the others.

| Command | Does |
|---|---|
| `python3 tools/pupper` | One look (`status`): the state, the cue, Pupper's last line, sound, terrain, dodge, what is missing |
| `python3 tools/pupper watch` | The live view: the same, redrawn, with the log scrolling under it. Ctrl+C leaves |
| `python3 tools/pupper log` | Follow the log only (commands, events, Pupper's lines, stage changes) |
| `python3 tools/pupper start` · `start --anyway` · `pause` · `resume` · `end` | The run |
| `python3 tools/pupper motion on` · `motion off` | The dry-run switch. `motion on` asks first (someone at the stop) |
| `python3 tools/pupper goto gauntlet` | Start the run from a stage (`approach`, `second-call`, `gauntlet`, `cover`, `comfort`, or the state's name) |
| `python3 tools/pupper bearing 30` | Stand in for the sound module (degrees, **left positive**) |
| `python3 tools/pupper found` | The survivor is found: ends the run from any stage, comfort starts (`phrase` is the old name, still accepted) |
| `python3 tools/pupper dodge arm` · `dodge disarm` | Projectile dodging on / off (the same as `throws on` / `throws off`; see below) |
| `python3 tools/pupper game start` · `game stop` | Comfort only: start / stop subway surfers (`robot/start_game.sh`, `robot/stop_game.sh`) |
| `python3 tools/pupper stand` · `relax` | Pupper stands up or lets the legs go (`robot/stand_up.sh`, `robot/relax.sh`; `stand` asks first) |

`--yes` skips the questions (for scripts). `--url` is gone: it says to run the tool on the Pupper instead. `tools/nav_cmd.sh` is the older way to send the same commands over ROS; `watch` shows those too.

What it can and cannot do:

- It only writes `/nav/command` and reads `/nav/telemetry` (and runs the stand, relax and game scripts). It cannot arm the dodge node or move a leg itself; `robot/nav_node.py` does that, and it obeys the e-stop, the joystick and its own motion switch.
- **Motion is off when the stack starts.** Until `motion on`, navigation publishes no velocity, terrain agility only reports, and the dodge node stays unarmed: a full dry run with real sound.
- **`start --anyway`** runs without what is missing; `bearing` stands in for the sound module. The IMU is the one thing it will not start without.
- **`stand`** runs `robot/stand_up.sh`: it asks the lab's robot server (`/walking/activate`) to put `gemini_walk` in charge of the legs when the server answers, and switches it on through the controller manager (`robot/legs.sh`) when it does not (voice off). Pupper gets to its feet: floor clear, someone at the stop. **`relax`** runs `robot/relax.sh` the same way.
- **`dodge arm`** does every step it needs: it checks the dodge node is running, stands Pupper up (`robot/stand_up.sh`) and turns motion on if needed, after asking, then arms and checks that the dodge node says ARMED within 6 s. When navigation holds the arm for now it says why (for example, Pupper has not set off yet), and dodging arms by itself once that changes.

### Checks from a terminal

On the Pupper, from `~/sar-pupper/sound-navigation` (`stripped-run.md` has more):

| What | Command |
|---|---|
| The stack's log | `tail -n 60 /tmp/sar-demo/robot.log` |
| The raw hearing, every bearing | live: `tail -n 20 -f /tmp/sar-demo/robot.log \| grep --line-buffered "bearing"` (degrees positive to the **RIGHT** there, the partner's convention; `tools/pupper bearing 30` means **left**) |
| The DJI receiver | `arecord -l`, `pactl list short sources` |
| The nodes | `source robot/env.sh && ros2 node list` |
| Load and temperature | `uptime`, `vcgencmd measure_temp`, `top` |
| The code | `git log --oneline -5`; `git pull --ff-only` (running nodes keep the old code until `bash stop.sh` and `bash start.sh` again) |

On the laptop, from `sound-navigation/`: `python3 -m pytest tests -q`, and `python3 sim/course_sim.py --runs 20` for 20 simulated runs.

## How it works

```
IDLE → PREFLIGHT → SEEK → ORIENT ⇄ CONFIRM → ZONE1 → REFIX → ZONE2 → ARRIVE → RESCUE → DONE
                          (step)   (listen)
any active state ⇄ PAUSED (joystick, e-stop, fall, operator)        any active state → HOLD (needs a person)
any state of a run → RESCUE (the operator's "found")               ARRIVE → back to where it was ("resume")
```

| State | What Pupper does | Leaves when | Dodge | Terrain |
|---|---|---|---|---|
| PREFLIGHT | Says the opening line | The line has finished | off | off |
| SEEK | Stands still, publishes zeros (holding the legs), listens. Nothing for 20 s: "I can't hear anyone yet"; 60 s: turns a quarter and listens again | The first usable bearing (to ORIENT), or a bearing sent by hand (`tools/pupper bearing`; the line at once, ZONE1) | off | off |
| ORIENT (shown as "Step") | Turns towards what it believes and walks one step of 0.3 m (`seek.step_m`). Something tall in the lane: stands still in ORIENT until it is gone | The step is walked, or it times out (to CONFIRM) | team's signal | report |
| CONFIRM (shown as "Listen") | Stands still and listens, up to 6 s (`seek.listen_s`). A bearing within 35° of the estimate (`seek.accept_deg`) moves it (a running mean, the newest weighing at least `seek.blend`, 0.25); one further off is an echo unless it repeats | 3 bearings agree within 15° (`sound.min_bearings`, `sound.spread_deg`) or 6 steps taken (`seek.max_steps`): the line is set (ZONE1). Otherwise another step (ORIENT) | team's signal | report |
| ZONE1 | Walks the line, commanded 0.30 m/s (about 0.16 m/s on the floor). Every 1.0 m a listening stop (`relisten`): one bearing within 25° of the line turns it, two that agree turn it from up to 120° off, at most 45° a stop. Something tall in the lane within 0.6 m: stops (ARRIVE). Terrain agility quiet with motion on: HOLD | Past 2.0 m | team's signal | report |
| REFIX | Stops, asks for the second call, redraws the line from where it stands | A bearing within 20° of where the survivor should be, or 6 s | team's signal | report |
| ZONE2 | Walks the line, commanded 0.30 m/s (about 0.16 m/s on the floor), steering at the cover once it is seen | The cover within 0.45 m (wherever it is seen) or something tall in the lane within 0.6 m: stands still in ZONE2 until it is gone. The end of the floor (7.2 m from the start mark, a room limit): stands still there. The operator's `found`: RESCUE | team's signal | report |
| ARRIVE (shown as "At the cover") | Only from the operator's `goto ARRIVE` since the 30 Nov evening: Pupper never goes there by itself. Stands still; says "I'm here" every 10 s; after 30 s tells the team | The operator's `found` (RESCUE), or `resume`: back to the walking state, which walks on only once the lane is clear | team's signal | report |
| RESCUE (shown as "Comfort") | The search is over. Stands still; the voice does the comfort steps while the survivor puts the cardboard down | Operator ends the run (`resume` goes back if `found` was pressed by mistake) | off | off |

"Team's signal": with `gauntlet.team_signal` (the demo's setting) the dodge node is armed only between the operator's `dodge arm` and `dodge disarm`, and while it is armed Pupper stands still (`gauntlet.stand_for_throws`); after `dodge disarm` it listens once and walks on.

- **It decides zones and the line, never a dodge or a footstep.** Projectile dodging and terrain agility sit above it in the velocity mux (`robot/demo_mux.yaml`: joystick, dodge, terrain, navigation, Gemini) and interrupt it as designed. Terrain agility only reports in the demo; it never steers.
- **Where Pupper is** comes from the commands the mux actually sent to the legs and the IMU's yaw (`nav/reckon.py`): there is no odometry.
- **It walks a line, not a heading** (`nav/steer.py`): after a dodge it steers back onto the line.
- **Bearings count only while Pupper stands still and is not talking**, and a fix is the largest group that agree, so one echo does not move it.
- **Every run is logged** to `data/runs/<date-time>.jsonl` (state, distance, offset, yaw, every bearing, every event). After a bad run that file tells a bad bearing from a bad distance estimate.

## Wiring in the sound module

The sound module is your partner's code in [`sound-localization/`](sound-localization/README.md) (his commit ca06155): a DJI Mic 3 receiver in Q mode with four transmitters at the corners of Pupper's back, and `localize_angle.py`, which prints a bearing each time it hears a sound. **His files are not edited, with one exception**: on 1 Dec 2026 `audio_utils.gcc_phat_tdoa` gained a 200–5000 Hz voice-band limit, without which sustained calls were often placed wrongly (`SOUND_INTEGRATION.md` 4.3). A test checks every file is byte for byte as he committed it, apart from those four lines. `robot/sound_node.py` starts his script as it is, reads what it prints (`robot/dji_bearing.py`), and publishes:

| Topic | What |
|---|---|
| `/sound/bearing` | `std_msgs/String`, JSON: `{"bearing": +11.2, "confidence": 1.0, "check": "ok", "fit": 0.98, "rms": 0.03, "delays": [...], "residual": 0.01}`. **`bearing` is his number unchanged: degrees, 0 = nose, positive to the RIGHT** |
| `/sound/status` | Once a second. `alive` is true only while his script runs with a four-channel device open; it also names the device and carries the last line his script printed (so an error can be read there) |

`demo.launch.py` starts it by default (`sound:=dji`; `sound:=none` for no sound module; `start_demo.sh --no-sound`). His script's settings (device, threshold, microphone spacing) are `config/demo.yaml`, section `dji`, passed to it on its command line. `topics.sound_positive: right` turns his convention into navigation's (left positive), in `robot/sound_adapter.py`, the one place it happens.

The bridge adds two checks to each bearing, made on his numbers. One microphone pair can lock onto a wrong correlation peak (it happens in quiet rooms; `SOUND_INTEGRATION.md` explains it and the fix for his script), and the four delays then do not add up: for a rectangle, CH4 = CH2 + CH3. A bearing that fails that, or whose fit magnitude is under 0.5, is published and logged with a lower confidence. Since the 30 Nov evening `sound.min_confidence` is 0: every bearing his script gives, so every sound above `dji.threshold`, is acted on whatever its check (before: 0.5, only `ok` bearings were used).

Check it, in this order, motion off:

1. **The receiver.** `arecord -l` lists it; `python3 sound-localization/test_channels.py --device pulse --transmitters 4` peaks on four different channels for TX1 … TX4 (through PipeWire, so it works while the demo, and Gemini if started with `--gemini`, hold the receiver; on 29 Nov channel 3 was silent: TX3 off or not linked).
2. **The stack.** `bash start.sh`; `ros2 topic echo /sound/status` names the receiver, with `"alive": true`. `/tmp/sar-demo/robot.log` has "Selected [n] pulse with 32 input channel(s)" (the receiver through PipeWire, which can share it with Gemini; the raw receiver says 4).
3. `python3 tools/fake_sound.py 30` (stack running): `python3 tools/pupper watch` shows bearings 30° left and Pupper reports it would turn left. (It publishes in the configured convention, so it checks navigation, not the module.)
4. **One clap** at 1 m straight ahead, then one from Pupper's left. In the log, straight ahead prints delays near `CH2 0, CH3 +32.7, CH4 +32.7` samples and a bearing near 0; left prints near `CH2 +16.8, CH3 0, CH4 +16.8` and a bearing near −90 (his convention), and `tools/pupper watch` says **left**. A constant offset in one channel's delays at every angle is the radio link, not the room: see `SOUND_INTEGRATION.md`.
5. One call from the cover with Pupper on the start mark, facing away. The ray points at the cover.

Recordings can be replayed through his unchanged script on a laptop: `python3 tools/sound_replay.py calls.wav --truth 15` prints each bearing, its checks, and whether navigation would use it.

## First time on the robot

Nothing here has moved the robot. Do these in order, with the operator at the e-stop from rung 3 on. Stop at the first rung that fails.

| Rung | Do | Want |
|---|---|---|
| 1 | Terrain agility's own ladder (`terrain-agility/deploy.md`) and the dodge node's (`projectile-dodging/DEPLOY.md`) | Both done on their own first |
| 2 | `bash start.sh --dodge` (no `--motion`). `python3 tools/pupper watch` in a second terminal | Every node reports in `/tmp/sar-demo/robot.log`; nothing on the `systems` line is missing except, perhaps, the sound module |
| 3 | Sound checks 1–3 above, motion off. Then `python3 tools/pupper start` with motion off | Bearings in `watch`; state goes SEEK → ORIENT ("Step") (dry run); "would ask for" shows a turn the right way |
| 4 | Open floor, no obstacles, `bash start.sh` (terrain on: without it navigation holds on the approach; no dodge). Stand up, `motion on`, `start`, call from 3 m | Turns to the caller, steps and listens until 3 bearings agree, walks the line. Measure where it stops against the tape; set `reckon.forward_factor` = its present value × tape ÷ what it believed |
| 5 | The same over 6 m with a board as the cover (terrain on, it only reports) | Stops about 0.3 m short of the cover; "to the cover" counts down. `found` ends the run |
| 6 | **Found** and **resume**: during a run send `found`, then `resume` | Comfort starts; `resume` goes back to where it was |
| 7 | Zone 1 only, with a bag in the lane at 1 m | Stops about 0.6 m before the bag and waits (At the cover). Take the bag away, send `resume`: it walks on along the line |
| 8 | Gauntlet only: `python3 tools/pupper goto gauntlet`, dodge node unarmed first (`dodge.yaml`), then armed, then with throws | Stands and dodges while armed; after `dodge disarm` listens once and carries on along the line |
| 9 | The whole run without throws, then with. Then the script with everyone in place | Three complete runs in a row before demo day |

**The walking speed.** Pupper walks much slower than it is told to. Measured once on your floor on 2026-11-26 (terrain agility's `tools/walk_forward.py`): **0.80 m in 5 s from standing with 0.30 m/s commanded, about 0.53 of the commanded speed**. So `reckon.forward_factor` is 0.53, and both walking speeds (`walk.cruise`, `walk.gauntlet`) are 0.30 m/s commanded, the one speed that has a measurement; on the floor that is about 0.16 m/s. With the factor left at 1.0 Pupper would believe it had walked twice as far as it had and stop about half-way down the course. That one figure includes getting going from a standstill and is forwards only, so:

- re-measure it over 4 m at 0.30 m/s (rung 4) and put the result in `config/demo.yaml`;
- the sideways factor is taken to be the same, unmeasured;
- if you change `walk.cruise` or `walk.gauntlet`, measure the factor again at the new speed (it is not the same at every speed).

Also measure on the demo floor: the IMU's yaw drift over three minutes standing and over one run, and the bearing error at 6 m with the cover in place.

## Files

```
sound-navigation/
  README.md, plan.md, DEPLOY.md (deploy, start, stand up, stop from a terminal)
  start.sh, stop.sh          start / stop sound navigation on the Pupper (start.sh runs robot/start_demo.sh)
  nav/         the mission, plain Python, no ROS
               config (every number), heading (angles, fixes), reckon (where Pupper is), steer (the line),
               events (the lines and the team's cues), mission (the state machine), board (what every other
               component last said, and the snapshot `tools/pupper` shows)
  robot/       nav_node.py, sound_node.py + dji_bearing.py (the partner's script on ROS), sound_adapter.py,
               keyword_node.py (the phrase detector; off by default, no longer read by navigation), demo.launch.py,
               demo_mux.yaml, start_demo.sh, stop_demo.sh, env.sh, stand_up.sh, relax.sh, legs.sh (the legs from a
               terminal), start_game.sh, stop_game.sh
  sound-localization/   the partner's DJI four-microphone scripts (his README; one change, the voice band, 1 Dec)
  SOUND_INTEGRATION.md  how they were joined to navigation, what was measured, what to fix
  sim/         course_sim.py: the whole run in 2D
  tools/       pupper (the demo from a terminal, on the Pupper), fake_sound.py, sound_replay.py, nav_cmd.sh,
               soak_sim.py, play_game.sh (subway surfers from the laptop); keyword_test.py, make_keywords.py,
               get_keyword_model.sh (the phrase detector's)
  keyphrase/   the phrase detector (its own README; not part of the mission since 2026-11-30)
  config/      demo.yaml (every number here), keyword.yaml, keywords.txt
  tests/       test_mission.py, test_node.py, test_sim.py, test_keyphrase.py, test_sound_integration.py,
               test_pupper_cli.py
               (+ dji_synth.py and fake_sounddevice/: synthetic calls through the partner's script)
  data/runs/   run logs (git-ignored)
  archive/mission-control/   Mission Control (the page and server on port 8078), archived 30 Nov: its README
```

Tests, on a laptop: `python3 -m pytest sound-navigation/tests -q` (needs pytest, numpy and pyyaml; the phrase detector's tests also need `sherpa-onnx` and its model, and skip without them).

## What is verified and what is not

**Verified off the robot**

- 92 tests on 2026-11-28 (the 24 phrase-detector tests skip without the phrase model; `tests/test_mission.py` was rewritten for step and listen, the stop for anything tall and `found` on 2026-11-30): angles and fixes, the position estimate, line following, every state and transition of the mission with hand-made inputs, the node on a stand-in for ROS (dry run publishes no velocity and marks its events `dry_run`; the dodge node is armed only in the gauntlet), the sound adapter's conventions, the partner's script end to end on synthetic calls, Mission Control's server, console, checks and `tools/pupper` (Mission Control's test is archived with it since 30 Nov and runs only by hand; `tests/test_pupper_cli.py` now tests `tools/pupper` against the real node on a stand-in for ROS).
- The whole run in simulation, 200 different rooms per row (random starting direction; the partner's sound module as it behaves on synthetic calls: one bearing per call, about 8 % echoes, and a share of calls giving nothing usable; the legs at 0.53 of commanded speed as measured and a further 8 % short that the mission does not know about; IMU drift 1.5° a minute; throws every 3 s). Seed 1, 2026-11-27:

| Sound module's margin of error | Calls with no usable bearing | Survivor calls again at 2 m | Ended in front of the cover | Sideways miss at the cover, median (worst) | First fix, median (slowest) |
|---|---|---|---|---|---|
| ±5° (as given) | 40 % (quiet-room figure) | yes | **200 of 200** | 0.11 m (0.39 m) | 22 s (147 s) |
| ±5° | 0 % | yes | 199 of 200 | 0.08 m (6.61 m, one run) | 14 s (22 s) |
| ±5° | 60 % | yes | 199 of 200 | 0.11 m (0.44 m) | 36 s (409 s) |
| ±10° | 40 % | yes | 191 of 200 | 0.17 m (4.56 m) | 26 s (158 s) |
| ±5° | 40 % | no | 200 of 200 | 0.11 m (0.48 m) | 22 s (147 s) |

  Re-run on 2026-11-27 after the obstacle course was removed (`sim/course_sim.py --runs 200 --seed 1`, with `--drop`, `--moe` and `--no-second-call` for the other rows). The cover reaches 0.6 m either side of the line, so a miss under about 0.55 m is "in front of it"; the few misses of several metres have not been examined run by run (likely a wrong fix). A simulated run now takes a median of about 2 minutes (112 s), against about 4 with the old two crossings. Re-run on 2026-11-28 after the crossing code was removed: the same figures (200 of 200 and 199 of 200 for the first two rows). **The second call now matters less**: with no crossings the walk to 2 m takes about 15 s instead of over two minutes, so the IMU's heading drifts far less before the gauntlet; without it the worst miss is 0.48 m instead of 0.39 m. Keep it in the script anyway: it is cheap, and the real drift is unmeasured. One more row, not in the table: if the survivor calls only every 6 s and 60 % of calls give nothing, only 178 of 200 runs end in front of the cover, and 16 never get a first fix within 7 minutes; call every 4 s.

  **One thing these runs do suggest about dodging, to be checked on the robot:** the simulated dodge is a stand-in, but it moves the same slow legs. With the legs at 0.53 of commanded speed its burst covers about half the planned distance, and the simulated hit rate rose from about 1 throw in 11 to about 4 in 10. If the real legs fall as far short in a burst, dodges will be late. The dodging work has the tool for it (`projectile-dodging/tools/step_response.py`) and has been told.

- In that simulation the real mission code drives terrain agility's real state machine and steering. That is how the stuck walk-around was found (see below).
- Until 30 Nov (now archived): Mission Control was run in simulation in a browser (2026-11-27, after the redesign): `start` typed at the console's prompt goes through all eight stages to the comfort state, the console shows every command, state change and line, and the checks run from it. `tools/pupper` drove the same server from a terminal. Tests cover the console, the command echo, the fixed list of checks and the CLI (now `archive/mission-control/test_mission_control.py`). **None of it was opened on the robot.** `tools/pupper` as it is now (ROS directly) has not run on the robot either.

**Not verified: needs the robot**

- Everything in `robot/`: `nav_node.py` has only run against a stand-in for ROS; `demo.launch.py` and `start_demo.sh` have only been syntax-checked. In particular the launch file loads the dodging launch and swaps its mux file, which no test covers.
- Real sound: the DJI receiver on the Pupper (it was not plugged in on 2026-11-27: `arecord -l` listed no capture device), whether the four radio channels keep their timing, accuracy at 6 m beside a board in an echoing room, the threshold for a real shout, and sharing the receiver with Gemini when it is started with `--gemini` (`SOUND_INTEGRATION.md`, "Beware").
- Step and listen on the real legs: whether 0.3 m steps (`seek.step_m`) are walked as planned, and how many steps it takes before 3 bearings agree.
- Walking: the speed factor beyond its one measurement (0.80 m in 5 s), the sideways factor, whether the legs turn on the spot at the commanded rates, yaw drift over a run.
- The Pi's CPU with every node running at once. The dodging work measured the Pi at about 80 % busy with the dodge stack alone on 2026-11-26, and the voice's server at about a third of a core while idle; if the load goes higher, camera frame rates drop and dodging gets worse. Navigation is light by design (plain Python at 20 Hz, no images; telemetry is built 5 times a second and only while something listens, such as `tools/pupper watch`), but what it adds on the Pi has not been measured. Watch the camera frame rates with `bash ~/sar-pupper/projectile-dodging/robot/watch.sh` during a rehearsal.
- The simulation's stand-ins are simple. Its dodge rate and throw count say nothing about the real dodge node. Its sound is one bearing per call (as the partner's script gives), the true direction plus noise, with 40 % of calls giving nothing usable (as measured on synthetic quiet-room recordings), not a model of a room.

**Known limits**

- **No walk-arounds or back-offs** (since 2026-11-30). Navigation asks terrain agility only to report, and stands still for anything tall in its lane until it is gone (since the 30 Nov evening it then walks on by itself; only `found` ends the search). (The simulation here once found terrain agility's walk-around stopping beside a tall obstacle; the terrain work fixed that, and the walk-around is no longer used by the demo.)
- **Nothing for crossing is left in navigation** (removed 2026-11-28, with the step-over node). It no longer listens to `/terrain/crossing_status`, has no `course.obstacles`, and asks terrain agility only for `report` (or `off`); the crossing code is in git history before that date. Stage jumps (`goto:`) are taken only while idle.
- **The camera on the robot is not yet calibrated** (terrain agility found it about 165 mm up and looking 11° up, not 250 mm and level). Until `terrain-agility/deploy.md` step 4.3 is done, no distance terrain agility measures on the robot is right, and where Pupper stops in front of the cover rests on that distance.
- **Distance is an estimate.** It rests on one 5-second measurement of the walking speed; expect 10–20 % error until that is re-measured over 4 m. That is why distance alone never stops Pupper short of the floor's end: the cover does, and the operator's `found` ends the run.
- **A second `saved` event in one mission is not spoken** by the voice (the event that starts the comfort steps keeps its old name, `saved`, so the voice and Gemini listener need no change). So after `found` sent by mistake and `resume`, the second `found` still starts comfort, silently.
- The free-space feed from terrain's scan to the dodge node (so a dodge never backs into something) is not built.

## What changed in the other components

| Component | Change | State |
|---|---|---|
| Terrain agility | `/terrain/mode` (avoid, report, off; `full` is still read as avoid); `/terrain/state` and `/terrain/obstacles` as navigation reads them; `tests/test_modes.py` | Committed (61fe385); crossing removed 2026-11-28 |
| Terrain agility (its own work, the same day) | Obstacles told apart by shape, and the steering fix for the stuck walk-around that this module's simulation reported. Since 2026-11-28 it has only the walk-around and the obstacle report (modes avoid and report); since 2026-11-30 navigation uses only the report | See `terrain-agility/README.md` |
| Projectile dodging | None. Navigation calls its `/dodge/arm` service and reads `/dodge/state` and `/dodge/event` | – |
| Personality | None by this module. Its `callouts.py` is the source of Pupper's lines, and its `event_bridge.py` listens to `/nav/event` | Done in the personality work |
| Visual survivor ID, emotion detection | Archived (`archive/survivor-id`). No emotion-detection code was found anywhere in the repository | Committed (d0a574e) |
