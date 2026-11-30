# Demo day: deploying and filming the search-and-rescue Pupper

> **Updated 2026-11-30 (commit bec804e).** The terminal-only procedure (no Mission Control) is in [`stripped-run.md`](stripped-run.md). The old parts are gone: there is no phrase detector in the mission any more ("You found me, Pupper!" does nothing; the operator ends the search with **Found: comfort** / `found`), and Pupper never walks around anything (a tall thing in front stops it until the operator says). Pupper now sets off on the first bearing it hears and steps towards it, listening between steps. Gemini Live is off unless started with `--gemini`.

Written 2026-11-29 for the filming session. This is the one page to follow on the day: set-up, the run, who does what, and what to do when something goes wrong. The detail behind each part is in `sound-navigation/README.md` (navigation, sound, Mission Control), `sound-navigation/DEPLOY.md` (deploying, starting, standing up and stopping from a terminal), `projectile-dodging/DEPLOY.md` (dodging) and `personality/README.md` (Pupper's voice).

## 0. Read this first

**The parts together have never run on the robot.** Each has been tested on its own, and the whole run has been tested in simulation (200 simulated runs on the measured layout, 29 Nov: all 200 ended in front of the cardboard, typically 0.09 m to one side, worst 0.37 m). After the 30 Nov changes (step and listen, stop for anything tall), 360 simulated runs: the first forward movement came after a median of 9.5 s instead of 30.6 s, success rose from 68.9 % to 84.2 %, and no run touched the cardboard. On the robot:

| Part | On the robot so far |
|---|---|
| Dodging | Run and armed with real throws (26–28 Nov); colour and rear-lens checks done 28 Nov |
| Walking along a line, turning to a bearing, step and listen | Never. The walking speed was measured once (0.80 m in 5 s) |
| Sound direction (Max's DJI script) | 29 Nov: receiver plugged in, script running alongside Gemini (shared through PipeWire), bearings arriving. **Channel 3 was silent** (TX3 off or not linked), so every bearing was rejected; never tried with calls from known directions |
| Ending the search | The operator's **Found: comfort** (`found`) since 30 Nov; the phrase detector is no longer part of the mission. Tested in simulation and the tests only |
| Terrain agility (see the cardboard, stop for anything tall) | Navigation no longer walks around anything (30 Nov): it stops. Finding the cardboard never tried on the robot |
| Projectiles signal, found from any stage, comfort hand-off | Projectiles signal and comfort hand-off new on 29 Nov (commit 27dde7c), **Found** on 30 Nov. Tested in simulation and in Mission Control only |
| Subway surfers (Ruikuan's `subway-surfers/`) | Started in comfort with Mission Control's **Start subway surfers** button or `tools/pupper game start` (since the evening of 29 Nov; no longer by itself), or from the laptop with `tools/play_game.sh`. Tested on a laptop with his pretend robot only; his player itself has never run on the real Pupper |
| Pupper's voice | 29 Nov: Gemini app on Pupper's screen, connected to the mission feed, a test line sent. The robot's own voice (recorded lines, else espeak-ng) played on its speaker. Never heard during a run. **Since 30 Nov Gemini is off by default** (`start.sh`; `--gemini` brings it back): Pupper speaks its scripted lines |

So **give the bring-up in section 5 an hour before the first take**, and expect to use a fallback for at least one part (section 9). Every fallback still films as the same story.

**Safety, always:** one person holds the gamepad the whole time Pupper is standing. **Right-stick press is the e-stop.** Pupper walks only after **Allow motion** is ticked in Mission Control. Never let anyone throw at Pupper from closer than 2 m. If no gamepad can be plugged in (`sound-navigation/DEPLOY.md`: the USB sockets may all be taken), keep a terminal on the Pupper with `bash ~/sar-pupper/sound-navigation/robot/relax.sh --now` typed and ready: it switches every leg controller off and Pupper settles onto the floor.

## 1. The flow you will film

| # | What happens | What makes it happen |
|---|---|---|
| 1 | Pupper stands on the start mark, listening | Operator presses **Start** in Mission Control |
| 2 | The survivor, behind the cardboard, calls **"Help!" every 5 seconds**. Pupper hears it and works out the direction | Max's sound script; **the first usable bearing is enough to set off** (since 30 Nov) |
| 3 | Pupper says "I hear you", turns towards the voice and **steps 0.3 m**, stops and listens (up to 6 s), re-aims, and steps again, until **3 bearings agree** (at most 6 steps). Then it walks towards the voice | Navigation's step and listen (`seek` and `sound.min_bearings` in `sound-navigation/config/demo.yaml`) |
| 4 | Pupper reaches the 3 m strips; the team signals that projectiles are coming | Operator presses **Arm dodging** in Mission Control as Pupper reaches the 3 m strips |
| 5 | Pupper **stops where it is** and only dodges, for as long as the throws go on | Navigation holds the legs still (`gauntlet.stand_for_throws`); the dodge node takes them for each dodge, then hands them back. No HOLD however long it stands |
| 6 | The team signals the end of the projectiles. Pupper stands still to listen once, turns toward the voice, and walks on to the survivor | Operator presses **Disarm** (the same button, which reads **Dodging ARMED · Disarm** while armed). The survivor must call "Help!" right after, since that listen is what re-aims Pupper after the dodges pushed it off its line |
| 7 | Pupper stops in front of the cardboard ("I'm here. I can't see you. Can you hear me?") and **waits**. The survivor answers; the operator presses **Found: comfort** and Pupper goes into comfort | The operator: **Found: comfort** in Mission Control (console or terminal: `found`). It works from **any** stage. Nothing Pupper hears ends the search |
| 8 | The survivor puts the cardboard down, Pupper comforts them, and they set Pupper in front of the monitor and play subway surfers together | Pupper's voice does the comfort lines; the operator presses **Start subway surfers** in Mission Control, and the game plays when Start is pressed on its page (section 6) |

One thing to know: until 3 bearings agree Pupper moves in short steps of 0.3 m with a listen after each, so the survivor must call from the start. Once it walks its line it stops for up to 6 s every metre to listen and turns toward the voice (since 29 Nov; `relisten` in `sound-navigation/config/demo.yaml`), so the survivor keeps calling the whole way. At about **2 m** it also stops for a few seconds to listen once more (the "second call") and corrects its direction. With the survivor calling every 5 s this costs about 5 s and halves the miss at the end. If you want it to walk without that pause, set `refix.enabled: false` in `sound-navigation/config/demo.yaml`.

**Anything tall in front stops Pupper** (since 30 Nov): within 0.6 m in its lane (`gauntlet.obstacle_stop_range`), or the cardboard at 0.45 m. It never walks around anything and never backs off; it stands there until the operator presses **Found: comfort** or, if it is not the cardboard, the thing is cleared away and the operator presses **Not the cover: walk on** (`resume`). It walks on only once its lane is clear.

## 2. Can it dodge and walk to the sound at the same time? (the CPU question)

**It no longer has to (since the evening of 29 Nov).** While projectiles are on, Pupper stands still and navigation only holds the legs; the dodge node, which ranks above it, takes them for the second or so of each dodge. After **Disarm** it listens once and walks on. To walk and dodge at the same time instead, as before, set `gauntlet.stand_for_throws: false` in `sound-navigation/config/demo.yaml`. Either way navigation needs very little computing.

**The risk is the cameras' frame rate, not whether it works.** The dodge node alone already keeps all four of the Pi's cores busy (measured 26 Nov with real throws: 15–21 pictures a second per camera). Everything else running for the full demo has never been measured together:

| Also running | Cost |
|---|---|
| Terrain agility | Decodes and analyses every front-camera picture, even when switched off. The biggest extra |
| Max's sound script | Reads four audio channels continuously |
| Phrase detector | Not started since 30 Nov (only with `--keyword`, and the mission no longer listens to it) |
| Pupper's voice (robot server; the Gemini kiosk face only with `--gemini`) | About a third of a core idle (measured with Gemini) |
| Navigation, Mission Control | Light (5 updates a second, only while the page is open) |

What to watch: Mission Control's **Projectiles** panel shows each camera's picture rate. **Below about 15 a second, dodging gets noticeably worse.** If that happens, in this order:

1. Close Pupper Dodging View (port 8077) and any second Mission Control tab (or restart with `--no-view`, which does not start Dodging View).
2. If you started with `--gemini`, restart without it (`start.sh`'s default: no Gemini face on Pupper's screen; the robot's own recorded voice says the lines instead).
3. Do **not** restart with `--no-terrain` for a take. Since 30 Nov navigation will not walk the approach without terrain agility (the run is held for a person: "terrain agility has gone quiet"), and nothing else stops Pupper at the cardboard. `start.sh` calls it "tests only".

## 3. Materials and the floor

| Item | Notes |
|---|---|
| Floor | At least **8 m long and 7 m wide**, flat, matte, evenly lit. The same light as the dodging colour calibration |
| Cardboard sheet | At least **1.2 m wide and 0.8 m tall**, matte, standing on its own, not green |
| Monitor for subway surfers | On a table or stand **beside** the cardboard, its nearest edge **at least 2 m from the line**, screen angled towards where Pupper stops. Dark, or on a still page with no green, during the take (see below) |
| Balls | The neon green foam pickleballs, 6–8, in a basket **behind** each thrower |
| Tape | Start mark; side markers at **2 m, 3 m and 5 m**; two thrower spots |
| Tape measure | 8 m. **Remove it before each take** (it is an obstacle) |
| DJI Mic 3 | Receiver in **Q (quadraphonic) mode** on the Pupper's USB; four transmitters on Pupper's back at the corners of a 120 × 234 mm rectangle (TX1 front-left, TX2 front-right, TX3 back-left, TX4 back-right). All charged |
| Gamepad | Charged. The e-stop |
| Batteries | Pupper's, charged, plus a spare. A take is 2–3 minutes, plus the game |
| Laptop | On the **same network as the Pupper**, showing Mission Control, where the operator, throwers and survivor's helper can see it |

The layout as measured on the demo floor (29 Nov), along the line from the start mark:

```
 start                 2 m        3 m                  5 m  ~5.1 m 5.52 m 5.97 m
   X--------------------|----------|--------------------|-----P----#####---S   cardboard, survivor S behind it
   Pupper listens        second     throwers stand level      Pupper          [monitor beside the cardboard,
   (first fix)           listen     with 4 m, 3 m out         stops here       nearest edge 2 m+ from the line]
```

**Pupper is never told where the survivor is, not the distance and not the direction.** It turns to the voice from its own sound fix, listens again at 2 m, and finds the cardboard with its camera at whatever distance it turns up (a tall thing ahead at least 0.8 m wide, `arrive.cover_min_width`). The survivor's place in `config/demo.yaml` (`course.cover_near`) is only for the simulation, Mission Control's map and the cues for people; a test checks that navigation behaves the same wherever the survivor is in the config. The cardboard's place above (5.52 m, 0.45 m in front of the survivor) is an assumption: put it where suits the take. Moving it needs no change on the robot.

- Survivor sits or kneels **behind the cardboard, near its middle**, about 0.4 m back.
- Throwers stand **3 m to each side of the line, level with the 4 m mark**, at least 2 m from Pupper at all times. Their baskets sit about 0.5 m further out, behind them.
- Nothing within 1 m of the line; nobody within 1.5 m of it. Operator and film camera stand behind the start mark or behind the throwers.
- **Floor size, 8 × 7 m:** 0.5 m behind the start and room to 7.2 m along the line, where Pupper stops whatever happens (`arrive.hard_stop`, a limit for the room, not the survivor's place: on a shorter floor, lower it to where the floor ends); 3 m out to each thrower plus 0.5 m for the basket, on each side.
- **Why the monitor must be 2 m out:** after the second listen, navigation takes any tall thing within 35° of straight ahead (`arrive.cover_cone_deg`) and 0.8 m or wider for the cardboard, and steers at it. The camera sees tall things out to 2.5 m, so a monitor first comes into view at that range. With its nearest edge 2 m from the line it is then 53° off, and still 41° off if Pupper has drifted 0.37 m towards it (the worst in simulation), and only further off as Pupper walks on. At 1.5 m it would come into view only 37° off, and a 0.1 m drift would put it inside the cone. Keep it dark or on a still page with no green during the take: the dodge node looks for the balls' green.
- **Projectiles from the 3 m strips.** Press **Arm dodging** as Pupper reaches the 3 m strips: it stands there for the whole volley (4 balls or so), then press **Disarm** and it walks on. Pressed later, Pupper may already be near the cardboard, and a dodge there can push it into the cardboard (seen in simulation).
- **Nothing on or across the line** up to the cardboard: no tape, cables, rugs or floor seams (terrain agility takes a stripe for an obstacle, and Pupper stops for anything tall in its lane rather than walking around it). Tape strips, about 30 cm, sit 1 m to the side.
- **At least 2.5 m clear overhead** where they throw: a high lob peaks about 1 m above the hand.
- **Check at bring-up, never tried on the robot:** walls (a reflection can give a wrong direction; if you can, keep the survivor 1.5 m from any wall and out of corners, and do not run the line along a wall; reasoned, not measured), and side throws from 3 m (dodging was tried from 2 m; if it misses, the throwers step in to 2.5 m).

## 4. Who does what

| Person | Job |
|---|---|
| **Operator** | Holds the gamepad (e-stop) the whole time; runs Mission Control: Start, **Arm dodging** / **Disarm**, **Found: comfort** when Pupper has stopped at the cardboard, **Start subway surfers**, and the fallback buttons |
| **Survivor** | Behind the cardboard: "Help!" every 5 s from the start until Pupper stops at the cardboard, then answers Pupper. Then puts the cardboard down and plays |
| **Throwers (2)** | Throw only between the operator's **Arm dodging** and **Disarm** |
| **Camera** | Films. Stays out of the line and behind the throwers |
| **Subway-surfers teammate** | Keeps the game's page open on the monitor, presses Stop at the end, watches the game (section 6) |

Mission Control shows the next thing each person should do in large type at the top of the page. Point the laptop at the room.

## 5. Set-up on the Pupper (do this once, before the first take)

### 5.1 Reach the Pupper and get the latest code

The laptop must be on the same network as the Pupper. On 2026-11-29 the Mac was on a different network (10.35.x) and could not reach it at its old address (192.168.1.73). Find its address on its screen or your router, then:

```bash
ssh pi@<pupper-address>
cd ~/sar-pupper && git pull
```

`git log --oneline -1` should show bec804e or later (30 Nov: step and listen, stop for anything tall, the operator's Found). **The first pull after the folder was renamed** (`path-navigation/` is now `sound-navigation/`, with `path-navigation` kept as a link) can stop, or delete the run logs and models in the old folder: follow "The first pull after the rename" in `sound-navigation/DEPLOY.md` instead of the plain `git pull`.

### 5.2 The phrase detector (no longer needed)

Since 30 Nov the phrase detector is not part of the mission: navigation no longer listens to it, `start.sh` does not start it, and nothing needs installing. The operator ends the search with **Found: comfort** (section 7.3).

### 5.3 The microphones (first time only)

Plug in the DJI receiver (on the USB controller the rear cameras are **not** on) and switch it to Q mode. Switch on all four transmitters and check the receiver shows all four linked.

```bash
arecord -l
python3 sound-localization/test_channels.py --device pulse --transmitters 4
```

- `arecord -l` should list the receiver (29 Nov: card 3, "Wireless Mic Rx").
- `test_channels.py` should show TX1 to TX4 each peaking on a different channel. It works with the demo running.

**On 29 Nov channel 3 carried nothing at all** (exact silence at the receiver), so TX3 was off, flat or not linked. While any channel is silent, every bearing fails the bridge's check and is not used: Pupper says "I can't hear anyone yet". Fix TX3 before anything else, and use `--no-sound` (the compass) if it cannot be fixed.

**Sharing the receiver:** Max's script (four channels) listens to it, and so does Gemini (in Chromium) when started with `--gemini`. Opening the receiver's raw ALSA device locks everyone else out, so everything goes through PipeWire, which shares it (set up 29 Nov):

- Max's script opens `pulse` (`dji.device` in `sound-navigation/config/demo.yaml`). `robot.log` says "sound module listening on pulse with 32 input channel(s)": PipeWire offers 32, and the script uses the first four.
- Gemini (with `--gemini`) uses the system's default input, which is the receiver. `python3 ~/sar-pupper/personality/doctor.py` says which input Gemini listens on.
- If the first start through PipeWire fails (it did once on 29 Nov, while the receiver was still waking up), the sound node notices and starts the script again by itself.

### 5.4 Dodging (each new room or light)

If the room or light differs from the last dodging calibration, do `projectile-dodging/DEPLOY.md` step C (colour and size with the ball, 30–40 min) **before** starting the demo stack. Same room and light as 28 Nov: skip it.

### 5.5 The subway-surfers hand-off

See section 6, and do its test before the first take.

## 6. Subway surfers: the game at the end

Ruikuan's code is in `subway-surfers/` (his README explains it). The player is `subway-surfers/surfer/server.py`: a web page with two runners side by side, the survivor on the left (arrow keys, or the webcam) and Pupper on the right. Pupper plays by moving its body: a sidestep of 0.25 m changes lane, and it also jumps and squats. Two games:

- **Lane Hound** (the default): his own runner, drawn so Pupper can read it.
- **The real Subway Surfers** (`--game real`): the laptop opens the real game twice with `subway-surfers/real/play.py`. His own README says Pupper does not survive it on colour rules alone (about 2 game seconds); it needs a model trained on a person's play first (`real/README.md`, "Teach Pupper"). Ask him which to film.

### Starting it: Mission Control's button

Once comfort starts (the operator's **Found: comfort**), Mission Control shows a yellow **Start subway surfers** button in the top bar and a **Subway surfers** panel above Systems. Press it: Mission Control runs `robot/start_game.sh` on the Pupper, which starts his player on the demo's robot stack (about 10 s; the panel then says the player is up). It does **not** move Pupper: Pupper stands up for the game and plays only when **Start** is pressed on the game's page. The button then reads **Stop subway surfers** (it runs `robot/stop_game.sh`). It works only in comfort. From a terminal: `sound-navigation/tools/pupper game start` and `game stop`.

**From the laptop, one command** (in the repo; the demo's robot stack must already be running on the Pupper):

```bash
sound-navigation/tools/play_game.sh <pupper-address>            # start the player, open the tunnel and the page
sound-navigation/tools/play_game.sh <pupper-address> --stop     # stop the player (Pupper lies down), close the tunnel
```

It runs `robot/start_game.sh` on the Pupper over ssh, opens the `8770` tunnel below in the background (or reuses one that works), and opens `http://localhost:8770`. Arguments after `--` go to the player (`-- --game real`). Ctrl+C closes the tunnel; the player keeps running until `--stop`.

Since the evening of 29 Nov the game no longer starts by itself at comfort. To have it do so again, set `comfort.command: "bash robot/start_game.sh"` in `sound-navigation/config/demo.yaml` (its output then goes to `sound-navigation/data/runs/comfort-<time>.log`).

Not his own `surfer/start.sh`: it starts its own robot stack first, and refuses next to the demo's. Never his plain `surfer/stop.sh` during the demo either: it kills every ROS launch on the Pupper, the demo included.

Options when starting the demo (section 7):

- `--game "--game real"`: the real Subway Surfers;
- `--game "--source camera"`: Pupper reads Lane Hound through its own camera, looking at the monitor (it must then really face the screen);
- `--no-game`: the button starts nothing (navigation still publishes `/mission/mode`, below).

### The monitor and the game's page

The monitor is the laptop's screen (plug it into the laptop). On the laptop, in its own terminal, keep this running:

```bash
ssh -N -L 8770:localhost:8770 pi@<pupper-address>
```

Then open `http://localhost:8770` on the monitor. The page answers only once **Start subway surfers** has started the player (the panel's link opens it). For the real game, run `python3 subway-surfers/real/play.py` on the laptop instead (Chrome; set-up in `subway-surfers/real/README.md`).

### The scene

1. The operator presses **Found: comfort**; comfort starts. Pupper is standing still, held by the demo's walking controller. The operator presses **Start subway surfers**.
2. The **operator drives Pupper with the gamepad** to face the monitor, about 1 m in front of it, with **0.5 m of clear floor on each side** (Pupper sidesteps). The joystick ranks above everything and nothing else drives in comfort. Lifting Pupper while it stands is not safe: if you must carry it, press **Relax** first, carry it, then **Stand up**.
3. The survivor presses **Start** (or Space) on the game's page. Pupper's player takes the legs (its own controller, `sar_walk`) and both play.
4. To end it: **Stop** on the page. Pupper stands still.

Pupper stops by itself if the page goes quiet, if it falls, or on the gamepad e-stop (right-stick press), which always works.

### Handing the legs back (before the next take)

While the player's controller holds the legs, the lab's Stand up and Relax cannot switch it off. So **Mission Control's Stand up and Relax first take the legs back from the game**: the game stops and lets the legs go (Pupper lies down), then they do their usual job. The game's page stays up, so Start on it plays again (useful if you Relax to carry Pupper to the monitor). If the game is not holding the legs, they leave it alone. Since 30 Nov the buttons run `robot/stand_up.sh` and `robot/relax.sh`, which do the same from a terminal on the Pupper (`bash ~/sar-pupper/sound-navigation/robot/stand_up.sh`, `… relax.sh`), with no gamepad or Gemini needed.

To stop the game altogether, on the Pupper:

```bash
bash ~/sar-pupper/sound-navigation/robot/stop_game.sh
```

`stop.sh` (and `robot/stop_demo.sh`) runs it first too. From the laptop: `sound-navigation/tools/play_game.sh <pupper-address> --stop`.

### Test the hand-off before the first take

Motion off, Pupper standing still:

```bash
sound-navigation/tools/pupper goto comfort
```

Then press **Start subway surfers** in Mission Control (or `sound-navigation/tools/pupper game start`). Within about 10 s the game's page opens at `http://localhost:8770` (with the tunnel). Do **not** press Start on it for this test. Then press **Stop subway surfers** (or `game stop`) and run `sound-navigation/tools/pupper end`.

### The signal, for anything else

Navigation also publishes `/mission/mode` (`std_msgs/String`): `search` during a run, `comfort` from the moment Pupper is found, `idle` otherwise, on every change and once a second. To watch it:

```bash
ros2 topic echo /mission/mode
```

### CPU

Dodging and terrain agility keep processing pictures in comfort. If the game is slow (its page shows the frames per second), close Pupper Dodging View, or start the demo with `--no-terrain`.

## 7. Mission Control: deploying it and using it (every session)

Mission Control is one web page that runs the whole demo. It is served **by the Pupper** (port 8078): nothing is installed on the laptop, and any browser on the same network opens it. `sound-navigation/start.sh` (which runs `robot/start_demo.sh` with the demo's flags) starts it with everything else.

### 7.1 Deploy it, step by step

1. **Laptop and Pupper on the same network.** The Pupper's address is on its screen or your router (29 Nov: `10.16.140.135`; it changes between networks).
2. **Log in to the Pupper** from a laptop terminal:

   ```bash
   ssh pi@<pupper-address>
   ```

3. **Get the latest code** (or later, from Mission Control's console: **Update code**):

   ```bash
   cd ~/sar-pupper && git pull
   ```

   (The first pull after the folder rename: section 5.1.)

4. **Start the demo.** Pupper should be lying on the start mark, someone holding the gamepad. Hold Pupper's legs off the floor for the first 10 s or so while the joints home (`sound-navigation/DEPLOY.md`, "Before you start").

   ```bash
   bash ~/sar-pupper/sound-navigation/start.sh --dodge
   ```

   It takes 1–4 minutes. If pieces of an earlier start are still running, it says so and stops them first. Then it starts the robot stack (the walking controller loaded but **not active**: Pupper stays lying down), the dodge node (not armed) and Pupper Dodging View (both from `--dodge`), terrain agility, Max's sound script, navigation (motion **off**), Pupper's scripted voice (**Gemini off**) and Mission Control. No phrase detector. Every check line should start with `ok:`, and one line should say **Mission Control is up**. `NOT YET`, `SOUND MODULE PROBLEM` or `MISSION CONTROL DID NOT START`: read the log it names (`/tmp/sar-demo/robot.log` or `/tmp/sar-demo/mission_control.log`).

5. **Open Mission Control on the laptop:** `http://<pupper-address>:8078` (29 Nov: `http://10.16.140.135:8078`). Put the laptop where the operator, throwers and survivor's helper can read it.
6. **Check the label next to the title says ROBOT**, and that the **Systems** panel is all green.

Options for step 4:

- `--motion`: navigation may walk as soon as a run starts (otherwise tick **Allow motion** on the page);
- `--stand`: stand Pupper up at the end (`robot/stand_up.sh`);
- leave out `--dodge`: no dodge node and no Dodging View; `--no-terrain`: no terrain agility (tests only: nothing then stops Pupper at the cardboard, section 2);
- `--no-sound`: start without Max's script (bearings come from the compass);
- `--gemini`: Gemini Live on Pupper's screen as well (off by default since 30 Nov); `--no-voice`: completely silent (lines only in Mission Control);
- `--no-game`, `--game "<args>"`: no subway surfers (the button starts nothing), or its options (section 6).

`bash ~/sar-pupper/sound-navigation/start.sh --help` lists them all; `sound-navigation/DEPLOY.md` has the details.

**Stop everything** (the motors relax; the game stops too):

```bash
bash ~/sar-pupper/sound-navigation/stop.sh
```

Always stop with this before starting again. Never start the demo twice, and never Ctrl+C only part of it.

**Rehearse without the robot.** On any laptop with Python and numpy, from `sound-navigation/`: `python3 tools/mission_control.py --sim --open`. Same page, the real mission code, a simulated room, speed buttons and **New room**.

**The same thing from a terminal.** Every button has a command: `sound-navigation/tools/pupper --url http://<pupper-address>:8078 watch` shows the run as text; `… start`, `… throws on` and so on act (section 11). The page's console (press `/`) takes the same words.

### 7.2 The page, part by part

| Part | What it shows | What you do there |
|---|---|---|
| **Top bar** | ROBOT / SIMULATION; the stage; seconds into the run; metres along and off the line; **legs:** which input drives the legs now (teleop, dodge, terrain, nav, llm or none) | **Allow motion**, **Arm dodging** (reads **Dodging ARMED · Disarm** while on), **Start subway surfers** (comfort only), **Found: comfort** (green while Pupper is stopped at the cover), **Pause** (reads **Not the cover: walk on** when Pupper has stopped for something), **End run**, **Start**, **Terminal** |
| **Cue band** (big type) | Who acts next (Everyone, Survivor, Throwers, Operator) and what to do; on the right, what Pupper is saying | Read it; it is written for the people in the room |
| **Stages row** | Seek, Step, Listen, Approach, Second call, Gauntlet, At the cover, Comfort. Tick = done, dark = now | While idle, click a stage to start from there (**Start from …**) |
| **The course** | Top view: start, throw window, throwers, cardboard, survivor. Solid Pupper = where it is; dashed = where it believes it is; violet = the line to the voice. Below it: what navigation asks for ("would ask for" in a dry run) | Look only |
| **Sound** | Compass of bearings (nose at the top), the fix; while stepping, **Going**: the direction, the step (of 6) and how many bearings agree | Click the dial to send a direction by hand (it becomes the line at once) |
| **Terrain and cover** | What the front camera sees (±80°, to 2.5 m); orange = tall, grey = low; mode | Look only |
| **Subway surfers** (comfort only) | Whether the player is up, standing or playing; a link to its page | **Start subway surfers** / **Stop subway surfers** |
| **Projectiles** | Balls tracked; **ARMED** while dodging is armed; dodges and hits; **frames per second per camera** | Below about 15 a second, see section 2 |
| **Systems** | A dot per part; red = needed and missing | **Stand up** / **Relax** (they take the legs back from the game first if it holds them) |
| **Console** (`/` or **Terminal**) | Every command and event, including refusals | Type commands; run checks: robot log, sound log, audio devices, ROS nodes, busiest processes, temperature, CPU load, code version, **Update code** |

Keys: **Space** pause/resume, **/** or **Ctrl+K** console, **?** the list. Start, Allow motion and Stand up have no key on purpose.

### 7.3 One take, click by click

1. **Systems** all green (or you know which button stands in for the missing part).
2. **Stand up.** Pupper stands on the start mark, and **Walking controller** in Systems turns green. `start.sh` never stands Pupper up by itself (unless started with `--stand`): this click does (it runs `robot/stand_up.sh`). (If you forget, **Start** with Allow motion on asks to stand Pupper up first.)
3. Tick **Allow motion**. Without it, Start runs a **dry run**: the stages advance and the course shows what navigation would ask for, but Pupper does not move.
4. **Start**. The cue band tells the survivor to call.
5. When the throwers are ready: **Arm dodging** (it turns green and reads **Dodging ARMED · Disarm**; the Projectiles panel says ARMED). Since 30 Nov, if Pupper is not standing or **Allow motion** is off, the button first asks (a confirm box) and then stands Pupper up and turns on Allow motion itself, arms, and checks that the dodge node says armed. It cannot arm before Pupper has set off (it reads **Not armed:** and the reason).
6. Last ball landed: **Disarm** (the same button).
7. Pupper stops at the cardboard and waits (the stage is **At the cover**, and **Found: comfort** turns green). Press **Found: comfort**: the stage jumps to **Comfort**. Stopped for something that is not the cardboard: clear it away, then **Not the cover: walk on**. Found pressed by mistake: `pupper resume` (console or terminal) goes back.
8. Comfort: press **Start subway surfers** (section 6).
9. **End run**, then the between-takes list below.

Pause stops navigation but is not an e-stop. Anything unsafe: right-stick press.

### 7.4 When a button seems to do nothing

| What you see | Why | Do |
|---|---|---|
| A red message pops up at the bottom | The page says why it refused | Read it; it names the fix |
| **Start** pressed, nothing moves, but the stages advance | **Allow motion** is off: a dry run | Tick **Allow motion** |
| Run paused: "the walking controller is not active" | Pupper was never stood up (or was relaxed): navigation needs a walking controller to move | **Stand up**, then **Resume** |
| **Start** pressed, nothing at all | A part is missing (the button then reads **Start anyway**), or the IMU is missing (no start at all) | Open the console (`/`): a `preflight failed: missing …` line names the part. Stand Pupper up for "walking"; check `robot.log` for the rest |
| **Arm dodging** reads **Not armed: …** | The reason is named: Pupper has not set off yet, the run is paused, comfort, or the dodge node is not running (start with `--dodge`) | Wait for the reason to clear, or restart with `--dodge` |
| Pupper stands still at **At the cover** and nothing happens | It stopped for the cardboard (or something tall) and waits for the operator; it never walks around anything | **Found: comfort**; or, if it is not the cardboard, clear it away and **Not the cover: walk on** |
| "Mission Control has lost ROS" | An old Mission Control whose ROS link was stopped | `bash stop.sh`, then `bash start.sh --dodge` (in `~/sar-pupper/sound-navigation`) |
| Label says **ROBOT: WAITING** | Navigation is not up yet | Wait a minute; then read `/tmp/sar-demo/robot.log` |
| Label says **ROBOT: NO DATA** | Navigation stopped sending | Read `robot.log`; stop and start the demo |
| "Mission Control's server did not answer" | The page lost the Pupper | Same network? Is the demo running? Reload |

What happened on 29 Nov, for the record: a Mission Control from an earlier start got a stop signal, which stopped its ROS link while its web page kept running on port 8078. The next start could not take the port, so the page you saw was the broken one, and Start did nothing. Since the fix (29 Nov) Mission Control exits when ROS stops, and `start_demo.sh` clears what is left of an earlier start.

### 7.5 Between takes

1. Press **End run**. If the game was played, press **Stand up** (it takes the legs back from the game, which lays Pupper down, then stands it up).
2. Drive Pupper back to the start mark with the gamepad and face it roughly away from the cardboard. The start direction is random on purpose: it shows the listening.
3. Collect the balls and stand the cardboard back up.
4. Press **Start**.

You do not need to restart the stack between takes.

## 8. Bring-up ladder (the first hour)

Do these in order. **Stop at the first that fails** and use section 9. The operator holds the gamepad from rung 2.

| Rung | Do | Want |
|---|---|---|
| 1 | `start.sh --dodge` (motion off). Open Mission Control | **Systems** all green: IMU, walking controller (once stood up, rung 2), sound module, terrain agility, dodge node, voice |
| 2 | **Stand up** in Mission Control. Push the stick: Pupper walks with the stick. Right-stick press: it stops | The e-stop works |
| 3 | **Sound.** Motion still off. Survivor behind the cardboard calls "Help!" a few times | Rays on the compass point at the cardboard. Then turn Pupper 90° and check the rays turn with it. Left and right swapped: `sound-navigation/README.md`, "Wiring in the sound module" |
| 4 | **Found.** Motion off. Press **Start**, then **Found: comfort** | The stage jumps to **Comfort**. Press **End run** |
| 5 | **A dry run.** Motion off. Press **Start**; survivor calls | Seek → Step; under the map, "navigation asks for" shows a turn the right way. Press **End run** |
| 6 | **Walking.** Tick **Allow motion**, press **Start**, no throws, survivor calls | Pupper turns to the voice and steps 0.3 m at a time, listening between steps, until 3 bearings agree; then walks, stops every metre to listen, pauses at 2 m, walks on, stops about 0.45 m from the cardboard ("I'm here. I can't see you. Can you hear me?") and waits. Press **Found: comfort**: comfort starts |
| 7 | **Dodging, standing still.** **Start from Gauntlet**: click the Gauntlet stage first, then **Start from Gauntlet**, with Pupper placed 3 m from the cardboard. Press **Arm dodging**. One thrower, 3 lobs from 2.5 m | Pupper stands and dodges. Press **Disarm**: it listens once and walks on along the line |
| 8 | **The whole take**, everyone in place (section 1) | Do it twice before filming |

Measure on rung 6 where Pupper stops against the tape. If it is short or long by more than 0.5 m, set `reckon.forward_factor` in `config/demo.yaml` to its present value × (real distance ÷ the distance Mission Control believed), then restart the stack (`stop.sh`, then `start.sh --dodge`).

## 9. If something goes wrong (and fallbacks that still film well)

| What happens | What to do |
|---|---|
| Pupper says "I can't hear anyone yet" | Survivor louder, steady 5 s rhythm; everyone else silent. If the console's sound log says "inconsistent" for every bearing, a transmitter is silent: run the channel test (section 5.3). Or the operator clicks the cardboard's direction on Mission Control's compass |
| The sound module gives no bearings at all | Restart with `--no-sound`; the operator clicks the cardboard's direction on the compass when the survivor calls. Pupper turns and walks the same way on film |
| Pupper turns the wrong way | **End run**, put it back, **Start** |
| Pupper stops at the cardboard and nothing happens | It is waiting for the operator: **Found: comfort** (terminal: `pupper found`) |
| Pupper stops early, in front of something that is not the cardboard | It never walks around anything. Clear it away, then **Not the cover: walk on** (`pupper resume`): it walks on once its lane is clear |
| **Found: comfort** pressed by mistake | `pupper resume` (console or terminal) goes back to where it was |
| Pupper walks towards the cardboard and is not stopping | The operator presses **Found: comfort** now (it ends the search anywhere). If in doubt: **e-stop** |
| Dodging is slow (camera rates under 15 a second) | Section 2: close Dodging View; if started with `--gemini`, restart without it |
| A ball knocks Pupper over | It pauses. Stand it up (**Stand up**), **Resume** |
| Pupper settles onto the floor | A safe stop. **Stand up**, then **Resume** |
| The voice says nothing | With no Gemini app connected, the robot's own voice says the lines (recordings in `personality/clips/`, else espeak-ng). If neither speaks, the lines still appear in Mission Control. Check `python3 ~/sar-pupper/personality/doctor.py` after the take |
| **Start subway surfers** does not start the game | The console shows the script's last line; read `/tmp/lane-hound/server.log`. Start it by hand: `bash ~/sar-pupper/sound-navigation/robot/start_game.sh` |
| Stand up fails after the game | Run `bash ~/sar-pupper/sound-navigation/robot/stop_game.sh` on the Pupper, then Stand up again |
| Anything looks unsafe | **E-stop. Always** |

If a part is not ready, it can be left out and the take still tells the story:

| Not ready | Start with | The take then |
|---|---|---|
| Sound direction | `--no-sound` | Operator clicks the voice's direction on the compass |
| Terrain agility | No fallback | Without it navigation will not walk the approach and nothing stops Pupper at the cardboard (section 2). Fix it before filming |
| Dodging | leave out `--dodge` | Throwers lob balls that miss; no dodging on film |
| Gemini voice | Nothing to do: off by default (`start.sh` without `--gemini`) | The robot's own recorded voice says the lines |
| Any voice | `--no-voice` | Lines shown in Mission Control only |

## 10. Rules for the people in the room

**Survivor**
- "Help!" once every 5 seconds, loud and clear, from the moment Pupper says "If you need help, call out" until it stops at the cardboard. At first it moves in short steps and stops to listen after each: keep calling. Wait for Pupper to finish talking before calling: while it speaks it cannot listen.
- When Pupper says "I'm here. I can't see you. Can you hear me?", answer it. The operator then presses **Found: comfort**; no phrase is needed (the old "You found me, Pupper!" does nothing now).
- Put the cardboard down slowly, away from Pupper, not onto it.

**Throwers**
- Only between **Arm dodging** and **Disarm** (Mission Control's button goes green and reads **Dodging ARMED · Disarm**).
- Underhand lobs from your mark, one ball in the air at a time, 3 s apart. Front and back throws high (above head height); side throws shoulder to head height. No flat or hard throws.
- Never closer than 2 m. Keep the basket behind you.

**Everyone else:** silent during the take. To the microphones, any voice is a direction.

## 11. Commands on one page

| Do | Mission Control | Terminal (`sound-navigation/tools/pupper …`) |
|---|---|---|
| Start a take | **Start** | `start` (`start --anyway` if a part is missing) |
| Allow walking | tick **Allow motion** | `motion on` |
| Projectiles coming | **Arm dodging** | `dodge arm` (or `throws on`) |
| Projectiles over | **Disarm** | `dodge disarm` (or `throws off`) |
| Arm dodging with no run (Pupper standing, Allow motion on): it only dodges | **Arm dodging** / **Disarm** | `dodge arm` / `dodge disarm` |
| Start / stop the game (comfort only) | **Start subway surfers** / **Stop subway surfers** | `game start` / `game stop`; from the laptop `sound-navigation/tools/play_game.sh <pupper-address>` (`--stop`) |
| The survivor is found: end the search, comfort | **Found: comfort** | `found` (`phrase`, the old name, still works) |
| Stopped for something that is not the cover: walk on once it is cleared | **Not the cover: walk on** | `resume` |
| Pause / resume | **Pause** (Space) / **Resume** | `pause` / `resume` |
| End the take | **End run** | `end` |
| Start from a stage | click the stage, then **Start from …** | `goto gauntlet`, `goto cover`, `goto comfort` |
| Send a direction by hand | click the compass | `bearing 30` (left positive) |
| Stand up / lie down | **Stand up** / **Relax** | `stand` / `relax`; on the Pupper `bash robot/stand_up.sh` / `bash robot/relax.sh` (`--now`: at once) |
| Start / stop everything | – | on the Pupper, in `~/sar-pupper/sound-navigation`: `bash start.sh --dodge` / `bash stop.sh` |
| Live view | – | `watch` |
| Robot log, audio devices, CPU, temperature | the checks under the console | `run log`, `run audio`, `run top`, `run temp` |

Add `--url http://<pupper-address>:8078` to every terminal command when it runs on the laptop.
