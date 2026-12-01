# Demo day: deploying and filming the search-and-rescue Pupper

**Decided 30 Nov: the take runs from terminals, following [`stripped-run.md`](stripped-run.md).** There is no Mission Control page, no gamepad, no phrase detector and no Gemini in the take. This page is the overview for the whole team: what the film shows, the floor, who does what, the take at a glance, and what can go wrong. **Every command is in `stripped-run.md`; where the two disagree, `stripped-run.md` is right** (it was checked against the code twice). What is still to do or redo on the robot is in [`improvements.md`](improvements.md).

What changed from the 29 Nov plan:

| Before | Now |
|---|---|
| Mission Control's buttons | Terminals: `python3 tools/pupper ...` on the Pupper, which talks to ROS directly. Mission Control (page and server, port 8078) was archived on 30 Nov (`sound-navigation/archive/mission-control/`) and is no longer started |
| Gamepad, right-stick e-stop | No gamepad. The stop is `bash robot/relax.sh --now`, typed and not sent in its own terminal (STOP) |
| "You found me, Pupper!" phrase detector ends the search | The operator ends it with `python3 tools/pupper found`. Nothing Pupper hears ends the search |
| Gemini Live speaks | Gemini off. Pupper says 14 recorded lines (else espeak-ng), the same in every take |
| Pupper waits for 3 agreeing bearings, then walks | **Step and listen**: it sets off on the first usable "Help!", 0.3 m at a time, listening between steps |
| Pupper walks around obstacles | Anything tall in its lane **stops** it; it walks on by itself 1 s after the lane is clear |
| Pupper walks while dodging | Pupper **stands still** from `dodge arm` until `dodge disarm`, then listens once and walks on |
| Monitor beside the cardboard; game starts at comfort | The laptop is the game's screen. After the run, Pupper is laid down, carried to the laptop, and `play_game.sh` starts the game |
| Folder `path-navigation/` | `sound-navigation/` (the old name still works as a link) |

## 0. Read this first

**None of the 30 Nov code has run on the robot yet** (`e4f8436` and later: step and listen, stop for obstacles, `found`, `start.sh`, `stand_up.sh`, `relax.sh`, `play_game.sh`). The Pupper was off the network while it was written. It is tested in simulation and with the test suite (1 Dec: 127 passed, 1 skipped). The first session needs the pull in `stripped-run.md` §2.3, and **the first pull after the folder rename needs §2.4** (a plain `git pull` refuses). Then give the rehearsal (§2.8) an hour before filming.

| Part | On the robot so far |
|---|---|
| Dodging | Run and armed with real throws, 26–28 Nov; colour and rear-lens checks 28 Nov. Standing still for the volley (the take's way): never |
| Walking a line, turning to a bearing, step and listen | Never. The walking speed was measured once (0.80 m in 5 s) |
| Sound direction (Max's DJI script) | 29 Nov: receiver on the Pupper, shared through PipeWire, bearings arriving. **Channel 3 was silent** (TX3 off or not linked), so every bearing was rejected. Never tried with calls from known directions |
| Seeing the cardboard and stopping | Never on the robot (terrain agility's walk-around ran, but the demo no longer uses it) |
| Stand up and stop without a gamepad (`stand_up.sh`, `relax.sh --now`) | Never. How long `relax.sh --now` takes to act has never been timed |
| Pupper's voice | 29 Nov: espeak-ng and a recorded line played on the robot's speaker. The 14 lines now in `sound-navigation/voice-clips/` have never played on the robot |
| Subway surfers (Ruikuan's player) | Only on a laptop against a pretend robot. Never on the real Pupper |

In simulation, with step and listen (360 runs): Pupper's first step comes a median 9.5 s after the first call (before: about 30 s); 84 % of runs reach the cardboard (before: 69–73 %); none walked into it. Every failure is a wrong line from echoes: Pupper stops beside the cover or at the end of the floor. A clean take is about 1.5 min from `start` to the cover (77 s in a clean simulated take, including about 15 s standing for the throws).

**Safety, always:**
- No gamepad, so **the STOP terminal is the e-stop**: `bash robot/relax.sh --now` typed and not sent, whenever Pupper stands. Press Return to drop Pupper to the floor; type it again afterwards; **type nothing else in STOP** (anything after it joins the same line, and then nothing relaxes). It takes a few seconds to act. `python3 tools/pupper pause` (T2) stops the walking faster but leaves Pupper standing.
- **Motion is off** whenever the stack starts and after every restart of navigation. Pupper walks only after `python3 tools/pupper motion on`; turn it off at the end of every take.
- Never lift a standing Pupper: relax it first. Hold it off the floor during homing at every `start.sh`.
- Nobody throws closer than 2 m, and only while the operator's live view says `ARMED`.

## 1. The flow you will film

| # | What happens | What makes it happen |
|---|---|---|
| 1 | Pupper stands on the start mark, facing any way | Operator: the stop typed in STOP, then `bash robot/stand_up.sh` (T1), then `motion on` and `start` (T2) |
| 2 | Pupper: "Pupper, on duty. If you need help, call out. I will come to your voice." | The recorded voice |
| 3 | The survivor, behind the cardboard, calls **"Help!" every 5 s**, starting once Pupper has finished speaking | Max's sound script |
| 4 | Pupper: "I hear you. Keep calling. I'm coming to you." Then, over and over: it **turns to the voice, walks 0.3 m, stops and listens** (up to 6 s), and turns again (since the 30 Nov evening: no line, no stops every metre, no second call at 2 m) | Navigation's listen, turn, step |
| 5 | Optional: it keeps doing that until the team says otherwise. `python3 tools/pupper straight` stops the turning: it walks straight on the way it is heading and still stops for the cardboard | Operator, T2, only if wanted |
| 6 | At the 3 m strips Pupper **stops and stands still**; the throwers lob about four balls and it dodges each one | Operator: `python3 tools/pupper dodge arm`; throwers throw only once the live view says `ARMED` |
| 7 | The throws end; the survivor calls "Help!"; Pupper listens once, turns to the voice and walks on | Operator: `python3 tools/pupper dodge disarm` |
| 8 | Pupper sees the cardboard and stands still about 0.6 m in front of it. It does **not** decide it has arrived and says nothing: the operator decides | Terrain agility sees it; navigation stands still while it is there |
| 9 | The survivor calls to Pupper (for the film); Pupper says the comfort line, about 7 s, in the same voice as its opening line: "I've got you. You're not alone now. Would you like to play a game with me? It's called Lane Hound, my version of Subway Surfers." | Operator: `python3 tools/pupper found` |
| 10 | Pupper is laid down and carried to the laptop; the survivor and Pupper play subway surfers (Lane Hound) together | Operator: `end`, `motion off`, `bash robot/relax.sh`, `bash stop.sh` (the demo stack); then on the laptop `sound-navigation/tools/play_game.sh $PUPPER` (the game's own stack: hold Pupper for homing); the survivor presses **Start** on the game's page |

Pupper is **never told where the survivor is**, not the distance and not the direction. It turns to the voice from its own sound fix, and finds the cardboard with its camera at whatever distance it turns up (a tall thing ahead at least 0.8 m wide). The survivor's place in `config/demo.yaml` is only for the simulation and the map.

## 2. Processor time

While dodging is armed Pupper stands still, and navigation needs very little computing. **The risk is the cameras' picture rate.** The dodge node alone keeps all four of the Pi's cores busy (26 Nov, real throws: 15–21 pictures a second per camera); terrain agility (which must run: it is what stops Pupper at the cardboard), the sound script and the voice server run beside it. The full set has never been measured together. Below about 15 a second, dodging gets noticeably worse. To keep it up:

1. Start with `--no-view` (no Pupper Dodging View), as `stripped-run.md` does.
2. Stop the `llm-agent` service (`stripped-run.md` §2.6).
3. Nothing extra on the Pupper: Mission Control was archived on 30 Nov and no longer starts; the live view is `tools/pupper watch` in a terminal.

Watch the rates with `bash ~/sar-pupper/projectile-dodging/robot/watch.sh` during the rehearsal. Never use `--no-terrain` for a take, and never add `--gemini`.

## 3. Materials and the floor

| Item | Notes |
|---|---|
| Floor | At least **8 m long and 7 m wide**, flat, matte, evenly lit. The same light as the dodging colour calibration |
| Cardboard sheet | At least **1.2 m wide and 0.8 m tall**, matte, standing on its own, not green |
| Laptop | The operator's terminals, and the game's screen afterwards (its webcam sees the survivor). On the same network as the Pupper. Behind the start mark, **at least 2 m from the line**, screen dark or still with no green during the search |
| Balls | The neon green foam pickleballs, 6–8, in a basket **behind** each thrower |
| Tape | Start mark; side strips at **3 m and 5 m**; two thrower spots |
| Tape measure | 8 m. **Remove it before each take** (Pupper stops for it) |
| DJI Mic 3 | Receiver in **Q (quadraphonic) mode** on a Pupper USB socket; four transmitters on Pupper's back at the corners of a 120 × 234 mm rectangle (TX1 front-left, TX2 front-right, TX3 back-left, TX4 back-right). All charged, all four linked |
| Batteries | Pupper's, above 16.5 V, plus a charged spare. A take is 2–3 minutes plus the game; a battery change means a restart with homing |

The layout as measured on the demo floor (29 Nov), along the line from the start mark:

```
 start                 2 m        3 m                  5 m ~4.95 m 5.52 m 5.97 m
   X--------------------|----------|--------------------|---P------#####---S   cardboard, survivor S behind it
   Pupper listens, turns,           throwers stand level   Pupper
   steps 0.3 m, again               with 4 m, 3 m out      stops here
 [laptop and operator behind the start mark, 2 m+ from the line]
```

- The cardboard's place (5.52 m, about 0.45 m in front of the survivor) is an assumption: put it where suits the take. Moving it needs no change on the robot. Straight ahead, Pupper stops with its camera about 0.6 m from the cardboard (`gauntlet.obstacle_stop_range`): in simulation its body centre ends at about 4.95 m.
- Survivor sits or kneels **behind the cardboard, near its middle**, about 0.45 m back.
- Throwers stand **3 m to each side of the line, level with the 4 m mark**, at least 2 m from Pupper at all times. Baskets about 0.5 m further out, behind them.
- Nothing within 1 m of the line; nobody within 1.5 m of it. Operator and film camera behind the start mark or behind the throwers.
- **Nothing on or across the line** up to the cardboard: no tape, cables, rugs or floor seams. Anything tall in the lane stops Pupper; tape strips (about 30 cm) go 1 m to the side.
- **Floor size, 8 × 7 m:** 0.5 m behind the start, and room to 7.2 m along the line, where Pupper stops whatever happens (`arrive.hard_stop`, measured in a straight line from the start mark, a limit for the room, not the survivor's place: on a shorter floor, lower it to where the floor ends). Width: 3 m out to each thrower plus 0.5 m for the basket, on each side.
- **Why anything with a screen must be 2 m out:** while Pupper steps toward the voice it stops only for something tall in its lane within 0.6 m, but once the operator sends `python3 tools/pupper straight` navigation takes any tall thing within 35° of straight ahead and 0.8 m or wider for the cardboard, and steers at it. The camera sees tall things out to 2.5 m, so something 2 m from the line first comes into view 53° off (still 41° off after the worst drift seen in simulation). At 1.5 m it would come into view only 37° off. Keep screens dark or still with no green: the dodge node looks for the balls' green.
- **Arm at the 3 m strips, not later.** Pupper is never armed at the cover: a dodge there can push it into the cardboard (seen in simulation).
- **At least 2.5 m clear overhead** where they throw: a high lob peaks about 1 m above the hand.
- **Echoes:** keep the survivor about 1.5 m from walls and out of corners, and do not run the line along a wall. Echoes cause every failure left in simulation.

## 4. Who does what

| Person | Job |
|---|---|
| **Operator** | At the laptop behind the start mark, with five terminals, plus the optional T5 (below). Stands Pupper up, `motion on`, `start`, `dodge arm` / `dodge disarm`, `found`, `end`, `motion off`, relax; keeps the STOP terminal ready; starts the game. Signals the throwers |
| **Survivor** | Behind the cardboard: "Help!" every 5 s, after Pupper finishes speaking, until Pupper stops at the cardboard; then answers Pupper. Plays the game in front of the laptop's webcam |
| **Throwers (2)** | Throw only after the operator's signal that the live view says `ARMED`, and stop at the operator's signal |
| **Camera** | Films. Out of the line, behind the throwers |
| **Spotter** | Near Pupper while it stands up and during homing (holds it off the floor at `start.sh`); hands off otherwise |

There is no big-type cue on a page any more: **the operator gives the cues.** The throwers' signal is best given by hand, since any voice is a direction to the microphones.

The operator's terminals (`stripped-run.md` §1):

| Terminal | Machine | For |
|---|---|---|
| **STOP** | Laptop, ssh to the Pupper | Only the e-stop, `bash robot/relax.sh --now`, typed and not sent |
| **T1** | Laptop, ssh to the Pupper | `start.sh`, `stand_up.sh`, `relax.sh`, `stop.sh` |
| **T2** | Laptop, ssh to the Pupper | `python3 tools/pupper ...`: motion, start, dodge, found, end, pause, resume |
| **T3** | Laptop, in `/Users/victoriama/Desktop/CS123/pi/sar-pupper` | The game: `sound-navigation/tools/play_game.sh $PUPPER` |
| **T4** | Laptop, ssh to the Pupper | The live view: `python3 tools/pupper watch` |
| **T5** (optional) | Laptop, ssh to the Pupper | What Pupper hears: `tail -n 20 -f /tmp/sar-demo/robot.log \| grep --line-buffered "bearing"` (degrees positive to the RIGHT; `stripped-run.md` §3.3) |

## 5. Set-up, once per session

All in `stripped-run.md` §2, in this order:

1. Find the Pupper's address and set `export PUPPER=<address>` in every laptop terminal; log in once by hand to accept the host key (§2.1).
2. Check GitHub has the code (§2.2); pull on the Pupper (§2.3). **The first pull after the rename is §2.4.**
3. Tests on the laptop (§2.5).
4. Hardware (§2.6): battery above 16.5 V; stop `llm-agent`; the DJI receiver in Q mode with all four transmitters linked; **the channel test** (`test_channels.py --device pulse --transmitters 4`; on 29 Nov channel 3 was silent, and then every bearing is rejected); homing; in a new room or light, the dodging colour calibration first (`projectile-dodging/DEPLOY.md`, step C).
5. The voice (§2.7): `start.sh` copies the 14 recorded lines into `personality/clips/`, one voice for every line. A different recording already on the robot (Gemini's from 29 Nov, or the old comfort line) is replaced and kept in `personality/clips/replaced/`; nothing needs deleting by hand.
6. **First session: rehearse** (§2.8): stand up and practise the STOP terminal; the clap test for the sound's direction; a dry run; a walk with no throws (measure where it stops); dodging alone; the game hand-off; then the whole take twice.

## 6. One take at a glance

`stripped-run.md` §0 is the cheat sheet and §4 the full steps; the numbers below are the cheat sheet's. On the Pupper, every terminal is in `~/sar-pupper/sound-navigation`.

| # | Who, where | Command |
|---|---|---|
| 1 | Laptop, every terminal you open (the address of the day) | `export PUPPER=<address>` |
| 2 | Laptop, STOP, T1, T2 and T4: log in to the Pupper | `ssh -i ~/.ssh/id_ed25519_pupper -o IdentitiesOnly=yes pi@$PUPPER` |
| 3 | Pupper, STOP, T1, T2 and T4 | `cd ~/sar-pupper/sound-navigation` |
| 4 | T1; **hold Pupper off the floor** from `HOMING:` until `homing finished in ... s` and `Look at the legs now`; then lay it on the start mark (1 to 4 min) | `bash start.sh --dodge --no-view` (once per session; again after every game, §8) |
| 5 | T4: the live view; leave it running | `python3 tools/pupper watch` |
| 6 | **STOP: type, do NOT press Return** | `bash robot/relax.sh --now` |
| 7 | T1, floor clear, nobody touching it: **Pupper stands up** | `bash robot/stand_up.sh` |
| 8 | T2, answer `y` | `python3 tools/pupper motion on` |
| 9 | T2, room silent | `python3 tools/pupper start` |
| 10 | T2, at the 3 m strips (T4 about `3.00 m along`); answer `y`; throw only once it prints `OK: dodging ARMED` or T4 says `ARMED` | `python3 tools/pupper dodge arm` |
| 11 | T2, throws over; survivor calls right after | `python3 tools/pupper dodge disarm` |
| 12 | T2, Pupper stopped in front of the cardboard | `python3 tools/pupper found` |
| 13 | T2, as soon as the comfort line has finished (about 7 s) | `python3 tools/pupper end`, then `python3 tools/pupper motion off` |
| 14 | T1: Pupper lies down (wait for `relax: OK ...`), then stop the demo stack; carry Pupper, lying, to the laptop | `bash robot/relax.sh`, then `bash stop.sh` |
| 15 | T3, laptop, in `/Users/victoriama/Desktop/CS123/pi/sar-pupper`: press Return once someone holds Pupper for homing; then put it down, lying, facing the laptop; Start on the page | `sound-navigation/tools/play_game.sh $PUPPER` |
| 16 | Stop on the page, Ctrl+C in T3, then T3 | `sound-navigation/tools/play_game.sh $PUPPER --stop` |
| 17 | T1, end of the session | `bash stop.sh` |

`dodge arm` printing `REQUESTED: ...` (or T4's dodge line showing `(cannot arm: ...)`) means **not armed yet**: the request is kept and arms by itself once the reason clears. Armed too early (for example before Pupper set off), send `dodge disarm` and arm again at the strips. Never use `projectile-dodging/robot/watch.sh arm` during the demo: navigation sets the dodge node's arm state itself, every second.

`found` works from any stage of a run, so never send it early. If you do, `python3 tools/pupper resume` puts the run back (only before `end`).

## 7. Subway surfers at the end

Ruikuan's player (`subway-surfers/`) plays **Lane Hound**: two runners side by side, the survivor's on the left (the laptop's webcam, or the arrow keys) and Pupper's on the right. Pupper plays with its body: a 0.25 m sidestep changes lane, and it jumps and squats.

- After the run, Pupper is laid down (`relax.sh`) and carried, lying, to about 1 m in front of the laptop, facing it, with **0.5 m of clear floor on each side** and room to jump. Nobody between Pupper and the laptop.
- `play_game.sh` (laptop, T3) needs the demo stack stopped (`bash stop.sh`; it refuses otherwise and says so). It starts the game on the Pupper with `subway-surfers/surfer/start.sh` (its own robot stack, so the legs home: it asks you to press Return once someone holds Pupper off the floor by its body), opens the ssh tunnel and opens `http://localhost:8770`. Do not use `python3 tools/pupper game start` here: it starts the player on the demo's stack, which did not work on 30 Nov. On the page: allow the camera, **Use webcam**, **Calibrate** (the survivor's hips and shoulders in view), pick the level. **Start stands Pupper up and it plays**; **Stop** stands it still.
- During the game the terminals are behind the page: keep the STOP terminal reachable (Cmd+Tab), or keep a second STOP session on another device.
- The player has never run on the real Pupper. Rehearse the hand-off first (`stripped-run.md` §2.8, step 6).

## 8. Between takes

Without the game the stack stays up: no restart, no homing (`stripped-run.md` §5). After the game: `play_game.sh $PUPPER --stop` (T3), then `bash start.sh --dodge --no-view` (T1, homing).

1. If the game is still up: `play_game.sh $PUPPER --stop` (T3).
2. If the run has not ended: `end`, then `motion off` (T2).
3. If Pupper is standing: `bash robot/relax.sh` (T1).
4. Carry Pupper, lying, back to the start mark, facing a new random direction (it shows the listening). Stand the cardboard up, collect the balls, clear the line.
5. Check `python3 tools/pupper` (T2) shows `IDLE`, `dry run (motion off)`, dodge not armed. Check T4's `watch` is still running (restart it with `python3 tools/pupper watch` if its ssh dropped). Check STOP still has `bash robot/relax.sh --now` typed and unsent (type it again if it was used).
6. Start again by typing the stop, then stand up (section 6, steps 6 and 7).

Restart the stack only after a `git pull`, a config change, a battery change or a crash: `bash stop.sh`, then `bash start.sh --dodge --no-view`, holding Pupper for homing.

## 9. If something goes wrong

The full symptom table is `stripped-run.md` §7.2. The ones most likely on the day:

| What happens | What to do |
|---|---|
| Anything unsafe | **Return in STOP** (the typed `relax.sh --now`); then type it again. Faster but softer: `python3 tools/pupper pause` (T2). Everything: `bash stop.sh` (T1): it should end `6/6 all stopped`; if it lists something still running, run it again; if that stays, `sudo reboot` with Pupper lying down |
| Pupper says "I can't hear anyone yet" | Survivor louder, steady 5 s rhythm, after Pupper finishes talking; everyone else silent. If every bearing's `check` is not `ok`, a transmitter is silent: the channel test. Last resort, a direction by hand: `python3 tools/pupper bearing 30` (degrees, **positive to the left** here, the opposite of the robot log; refused unless the stage is `SEEK` to `ZONE2`) |
| Pupper turns the wrong way at the start | `end`, put it back, `start`. Again: check the sound's sign with the clap test (`stripped-run.md` §3.3) |
| Pupper stops in front of something that is not the cardboard | Remove it: it walks on by itself 1 s after the lane is clear (since the 30 Nov evening; before, that stop was final and dodging could not be armed) |
| Pupper walks towards the cardboard and does not stop | **Return in STOP now.** Then check terrain agility was up and the cardboard is at least 0.8 m wide, tall and matte |
| `start` does nothing; T4 says `preflight failed: missing ...` | The named part is down. `walking`: stand Pupper up first. `terrain`: restart the stack; never start without it |
| `dodge arm` prints `REQUESTED: ...`, or T4 shows `(cannot arm: ...)` | Not armed yet; it arms by itself once the reason clears (motion off, run paused, hold, Pupper not set off yet, or at the cover). Pupper stands still meanwhile |
| T4's `systems` line says `IMU missing` for a moment | Nothing to do. The IMU itself does not stop (robot recordings: a reading every 3.9 ms); navigation read it late because the Pi was busy. Pupper stands still where it is and walks on by itself once it reads the IMU again (since 1 Dec). Only after 3 s of it: `HOLD`, "the IMU has gone quiet for 3 s": check T1's log, then `python3 tools/pupper resume` |
| A ball knocks Pupper over | `bash robot/stand_up.sh --again` (T1), then `python3 tools/pupper resume` (T2) |
| Pupper settles onto the floor mid-run | `bash robot/stand_up.sh`, then `python3 tools/pupper resume` |
| Dodging slow (camera rates under 15 a second) | Stop `llm-agent`; make sure Dodging View is not running |
| T4 suddenly `IDLE`, `dry run` mid-session | Navigation restarted itself and motion is off again: `motion on` before the next `start` |
| Pupper talks like Gemini | A browser is connected to the robot's port 8000: close that tab and tunnel |
| Pupper is silent | Its lines still appear in T4. `python3 ~/sar-pupper/personality/doctor.py`; `ls ~/sar-pupper/personality/clips/` |
| `play_game.sh` says "ANOTHER ROBOT STACK IS STILL RUNNING" | Lay Pupper down and stop the demo stack (T1 `bash robot/relax.sh`, then `bash stop.sh`), then run `play_game.sh` again |
| After the game, `start.sh` refuses or the demo misbehaves | The game's stack is still up: `sound-navigation/tools/play_game.sh $PUPPER --stop` (T3), then `bash start.sh --dodge --no-view` (T1, homing) |
| `play_game.sh` says "cannot reach" | Wrong `$PUPPER`, another network, or the host key was never accepted: log in once by hand |

## 10. Rules for the people in the room

**Survivor**
- "Help!" once every 5 s, loud and steady, **after Pupper has finished speaking** (it does not listen while it talks), until Pupper stops in front of the cardboard.
- Keep calling through Pupper's stops: it stops to listen after every 0.3 m step (up to 6 s, less once it hears a call), all the way to the cardboard. After the throws, call straight away: that call re-aims Pupper.
- When Pupper stands still in front of the cardboard, call to it (for the film). Saying "You found me, Pupper!" is fine but does nothing: the operator's `found` ends the search.
- Put the cardboard down slowly, away from Pupper.

**Throwers**
- Throw only after the operator's signal that the live view says `ARMED`; stop at the operator's signal. If in doubt, do not throw.
- Underhand lobs from your mark, one ball in the air at a time, 3 s apart, about four balls. Front and back throws high (above head height); side throws shoulder to head height. Never flat or hard.
- Never closer than 2 m. Keep the basket behind you.

**Everyone else:** silent during the take; no phones ringing; nobody talking near Pupper. To the microphones, any voice is a direction, and a voice close to Pupper is louder than the survivor's.

## 11. Where things are

| File | What |
|---|---|
| [`stripped-run.md`](stripped-run.md) | **The commands**: set-up, starting, one take, between takes, stopping, emergencies, precautions |
| [`improvements.md`](improvements.md) | What is still to do or redo on the robot, and why things changed on 30 Nov |
| `sound-navigation/DEPLOY.md` | Deploying sound navigation, including the first pull after the rename |
| `sound-navigation/README.md` | How navigation and the sound module work |
| `projectile-dodging/DEPLOY.md` | Dodging: calibration (step C), the robot's response (step F) |
| `personality/README.md` | Pupper's voice and the recorded lines |
| `subway-surfers/README.md` | The game |
