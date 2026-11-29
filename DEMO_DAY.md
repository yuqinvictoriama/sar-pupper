# Demo day: deploying and filming the search-and-rescue Pupper

Written 2026-11-29 for the filming session. This is the one page to follow on the day: set-up, the run, who does what, and what to do when something goes wrong. The detail behind each part is in `path-navigation/README.md` (navigation, sound, phrase, Mission Control), `projectile-dodging/DEPLOY.md` (dodging) and `personality/README.md` (Pupper's voice).

## 0. Read this first

**The parts together have never run on the robot.** Each has been tested on its own, and the whole run has been tested in simulation (200 simulated runs: all 200 ended in front of the cardboard, typically 0.10 m to one side, worst 0.46 m). On the robot:

| Part | On the robot so far |
|---|---|
| Dodging | Run and armed with real throws (26–28 Nov); colour and rear-lens checks done 28 Nov |
| Walking along a line, turning to a bearing | Never. The walking speed was measured once (0.80 m in 5 s) |
| Sound direction (Max's DJI script) | Never on the Pupper with the receiver plugged in |
| "You found me, Pupper!" detector | Never on the Pupper (synthetic voices on a laptop only) |
| Terrain agility (walk around, see the cardboard) | Walk-around shipped by the terrain team; finding the cardboard never tried on the robot |
| Projectiles signal, phrase from any stage, comfort hand-off | New today (commit 27dde7c). Tested in simulation and in Mission Control only |
| Subway surfers | Not in this repository: see section 6 |

So **give the bring-up in section 5 an hour before the first take**, and expect to use a fallback for at least one part (section 9). Every fallback still films as the same story.

**Safety, always:** one person holds the gamepad the whole time Pupper is standing. **Right-stick press is the e-stop.** Pupper walks only after **Allow motion** is ticked in Mission Control. Never let anyone throw at Pupper from closer than 2 m.

## 1. The flow you will film

| # | What happens | What makes it happen |
|---|---|---|
| 1 | Pupper stands on the start mark, listening | Operator presses **Start** in Mission Control |
| 2 | The survivor, behind the cardboard, calls **"Help!" every 5 seconds**. Pupper hears it and works out the direction | Max's sound script; three bearings that agree make a fix (typically 15–30 s) |
| 3 | Pupper turns to the voice, checks once more nose-on, says "I hear you", and walks towards it | Navigation |
| 4 | The team signals that projectiles are coming | Operator presses **Projectiles** in Mission Control |
| 5 | Pupper keeps walking along the direction it already has, and dodges each ball | Navigation walks the remembered line; the dodge node takes the legs for each dodge, then hands them back. It does not triangulate again while dodging |
| 6 | The team signals the end of the projectiles; Pupper carries on to the survivor | Operator presses **Projectiles over** |
| 7 | Pupper reaches the cardboard. The survivor says **"You found me, Pupper!"** and Pupper stops whatever it is doing and goes into comfort | The phrase detector (or the operator's button); this works from **any** stage now |
| 8 | The survivor puts the cardboard down, Pupper comforts them, and they set Pupper in front of the monitor and play subway surfers together | Pupper's voice does the comfort lines; the game is your teammate's code (section 6) |

One thing to know: at about **2 m** Pupper stops for a few seconds to listen once more (the "second call") and corrects its direction. With the survivor calling every 5 s this costs about 5 s and halves the miss at the end. If you want it to walk without that pause, set `refix.enabled: false` in `path-navigation/config/demo.yaml`.

## 2. Can it dodge and walk to the sound at the same time? (the CPU question)

**Yes, by design: that is exactly what it does.** While projectiles are on, navigation keeps sending "walk along the line to the voice" into the velocity mux, and the dodge node, which ranks above it, takes the legs only for the second or so of each dodge. Navigation does not listen or triangulate while walking; it follows the direction it fixed at the start (and at 2 m). That needs very little computing.

**The risk is the cameras' frame rate, not whether it works.** The dodge node alone already keeps all four of the Pi's cores busy (measured 26 Nov with real throws: 15–21 pictures a second per camera). Everything else running for the full demo has never been measured together:

| Also running | Cost |
|---|---|
| Terrain agility | Decodes and analyses every front-camera picture, even when switched off. The biggest extra |
| Max's sound script | Reads four audio channels continuously |
| Phrase detector | Small (a fraction of one core) |
| Pupper's voice (Gemini server, kiosk face) | About a third of a core idle |
| Navigation, Mission Control | Light (5 updates a second, only while the page is open) |

What to watch: Mission Control's **Projectiles** panel shows each camera's picture rate. **Below about 15 a second, dodging gets noticeably worse.** If that happens, in this order:

1. Close Pupper Dodging View (port 8077) and any second Mission Control tab.
2. Restart with `--no-kiosk` (no face on Pupper's screen; the voice still speaks).
3. Restart with `--no-terrain`. Pupper then cannot see the cardboard, so it stops when the survivor says the phrase, or by distance at 6.0 m. With the phrase now ending the search anywhere, this is a safe trade for filming.

## 3. Materials and the floor

| Item | Notes |
|---|---|
| Floor | About **8 m long and 6–7 m wide**, flat, matte, evenly lit. The same light as the dodging colour calibration |
| Cardboard sheet | At least **1.2 m wide and 0.8 m tall**, matte, standing on its own, not green |
| Monitor for subway surfers | On a table or stand **beside** the cardboard (about 1 m to one side), screen facing where Pupper will stand. Not in the walking line |
| Balls | The neon green foam pickleballs, 6–8, in a basket **behind** each thrower |
| Tape | Start mark; side markers at **2 m, 3 m and 5.2 m**; two thrower spots |
| Tape measure | 8 m. **Remove it before each take** (it is an obstacle) |
| DJI Mic 3 | Receiver in **Q (quadraphonic) mode** on the Pupper's USB; four transmitters on Pupper's back at the corners of a 120 × 234 mm rectangle (TX1 front-left, TX2 front-right, TX3 back-left, TX4 back-right). All charged |
| Gamepad | Charged. The e-stop |
| Batteries | Pupper's, charged, plus a spare. A take is 2–3 minutes, plus the game |
| Laptop | On the **same network as the Pupper**, showing Mission Control, where the operator, throwers and survivor's helper can see it |

The layout, measured along the line from the start mark:

```
 start                 2 m        3 m                       5.2 m       6.0 m  6.4 m
   X--------------------|----------|-------------------------|------------P----#####  cardboard (survivor behind)
   Pupper                second     throwers stand level with 4 m,          Pupper      [monitor ~1 m to one side
                         listen     3 m either side of the line             stops here   of the cardboard]
```

- Survivor sits or kneels **behind the cardboard, near its middle**, about 0.4 m back.
- Throwers stand **3 m to each side of the line, level with the 4 m mark**, at least 2 m from Pupper at all times.
- Nobody else stands in the line or within 1 m of it.

## 4. Who does what

| Person | Job |
|---|---|
| **Operator** | Holds the gamepad (e-stop) the whole time; runs Mission Control: Start, **Projectiles**, **Projectiles over**, and the fallback buttons |
| **Survivor** | Behind the cardboard: "Help!" every 5 s from the start, then "You found me, Pupper!" when Pupper reaches the cardboard. Then puts the cardboard down and plays |
| **Throwers (2)** | Throw only between the operator's **Projectiles** and **Projectiles over** |
| **Camera** | Films. Stays out of the line and behind the throwers |
| **Subway-surfers teammate** | Starts and watches the game (section 6) |

Mission Control shows the next thing each person should do in large type at the top of the page. Point the laptop at the room.

## 5. Set-up on the Pupper (do this once, before the first take)

### 5.1 Reach the Pupper and get the latest code

The laptop must be on the same network as the Pupper. On 2026-11-29 the Mac was on a different network (10.35.x) and could not reach it at its old address (192.168.1.73). Find its address on its screen or your router, then:

```bash
ssh pi@<pupper-address>
cd ~/sar-pupper && git pull
```

`git log --oneline -1` should show 27dde7c or later.

### 5.2 The phrase detector (first time only)

It has never been installed on the Pi:

```bash
cd ~/sar-pupper/path-navigation
pip install sherpa-onnx sounddevice --break-system-packages
bash tools/get_keyword_model.sh
python3 tools/keyword_test.py --wav tests/audio/yes_clean_1.wav
```

The last command should print one detection. If `pip` cannot find `sherpa-onnx` for the Pi, skip the detector (`--no-keyword`) and use the operator's button instead (section 9).

### 5.3 The microphones (first time only)

Plug in the DJI receiver (on the USB controller the rear cameras are **not** on) and switch it to Q mode.

```bash
arecord -l
python3 sound-localization/test_channels.py --transmitters 4
```

- `arecord -l` should list the receiver.
- `test_channels.py` should show TX1 to TX4 each peaking on a different channel.

**Sharing the receiver:** three things want it: Max's script (four channels), the phrase detector (one) and Pupper's voice. A raw ALSA device opens for one program only. If the phrase detector or voice cannot hear while Max's script runs, route both through PipeWire:

- in `path-navigation/config/demo.yaml`, under `dji:`, set `device: pulse`;
- in `path-navigation/config/keyword.yaml`, under `audio:`, set `device: pulse`;
- check that the four channels are still separate: `python3 sound-localization/test_channels.py --device pulse --transmitters 4`.

### 5.4 Dodging (each new room or light)

If the room or light differs from the last dodging calibration, do `projectile-dodging/DEPLOY.md` step C (colour and size with the ball, 30–40 min) **before** starting the demo stack. Same room and light as 28 Nov: skip it.

### 5.5 The subway-surfers hand-off

See section 6, and do its test before the first take.

## 6. Subway surfers: connecting your teammate's code

I could not find the subway-surfers code in this repository or on GitHub, so navigation offers two ways to hand over, and either works without changing navigation's code.

**Way A: navigation starts their program.** In `path-navigation/config/demo.yaml`:

```yaml
comfort:
  command: "python3 /home/pi/<their folder>/<their script>.py"
  cwd: "/home/pi/<their folder>"
```

The command is run once, the moment comfort starts. Its output goes to `path-navigation/data/runs/comfort-<time>.log`. Navigation never stops it, and does not start it a second time while it is still running.

**Way B: their program waits for the signal.** Navigation publishes `/mission/mode` (`std_msgs/String`):

- `search` during a run;
- `comfort` from the moment Pupper is found;
- `idle` otherwise.

It publishes on every change and once a second. Their node subscribes and starts playing on `comfort`. To watch it:

```bash
ros2 topic echo /mission/mode
```

**Questions to settle with your teammate before filming:**

| Question | Why it matters |
|---|---|
| Which camera does the game's CNN use, and how does it open it? | The front fisheye is shared through ROS (`/camera/image_raw/compressed`), so subscribing is fine. Opening a `/dev/video` device directly will fail while the camera node or the dodge node holds it |
| Does their code move Pupper (publish velocity)? On which topic? | In comfort, navigation, terrain and dodging send nothing. The mux order is joystick > dodge > terrain > navigation > Gemini. Something publishing on `/cmd_vel` directly fights the mux; tell me the topic and I will give it a slot |
| How much CPU does the CNN need? | Dodging and terrain agility keep processing pictures in comfort. If the game is slow, stop them once the search is over (section 7, "Between takes"), or start the demo with `--no-terrain` |

**Test the hand-off** before the first take, with Pupper standing still and motion off:

```bash
path-navigation/tools/pupper goto comfort
```

Comfort starts and the game should start (Way A) or see `comfort` (Way B). Then run `path-navigation/tools/pupper end`.

**Getting Pupper to the monitor.** After the cardboard comes down, the easiest way is for the **operator to drive Pupper with the gamepad** to face the monitor: the joystick ranks above everything, and nothing else is driving in comfort. Lifting Pupper while it stands is not safe. If you must carry it, press **Relax** first (it lies down), carry it, then **Stand up**.

## 7. Start-up, every session

On the Pupper:

```bash
bash ~/sar-pupper/path-navigation/robot/start_demo.sh
```

It takes 1–4 minutes. It starts:

- the robot stack and the dodge node (not armed);
- terrain agility;
- the phrase detector;
- Max's sound script;
- navigation, with motion **off**;
- Pupper's voice and Mission Control.

It ends with the addresses. Every line should say `ok:`. Anything that says `NOT YET` or `SOUND MODULE PROBLEM`: read `/tmp/sar-demo/robot.log`.

Options:

- `--no-terrain`, `--no-keyword`, `--no-dodge`: leave that part out;
- `--no-sound`: start without Max's script (bearings come from the compass);
- `--no-kiosk`: no face on Pupper's screen;
- `--no-voice`: no Gemini.

On the laptop, open **Mission Control** at `http://<pupper-address>:8078`. Optionally, in a terminal on the laptop, the live text view of the same thing:

```bash
path-navigation/tools/pupper --url http://<pupper-address>:8078 watch
```

**Stop everything:**

```bash
bash ~/sar-pupper/path-navigation/robot/stop_demo.sh
```

**Between takes:**

1. Press **End run**.
2. Drive Pupper back to the start mark with the gamepad and face it roughly away from the cardboard. The start direction is random on purpose: it shows the listening.
3. Collect the balls and stand the cardboard back up.
4. Press **Start**.

You do not need to restart the stack between takes.

## 8. Bring-up ladder (the first hour)

Do these in order. **Stop at the first that fails** and use section 9. The operator holds the gamepad from rung 2.

| Rung | Do | Want |
|---|---|---|
| 1 | `start_demo.sh` (motion off). Open Mission Control | **Systems** all green: IMU, walking controller, sound module, phrase detector, terrain agility, dodge node, voice |
| 2 | **Stand up** in Mission Control. Push the stick: Pupper walks with the stick. Right-stick press: it stops | The e-stop works |
| 3 | **Sound.** Motion still off. Survivor behind the cardboard calls "Help!" a few times | Rays on the compass point at the cardboard. Then turn Pupper 90° and check the rays turn with it. Left and right swapped: `path-navigation/README.md`, "Wiring in the sound module" |
| 4 | **Phrase.** Survivor says "You found me, Pupper!" three times from behind the cardboard, with Pupper about 0.5 m in front of it | "PHRASE HEARD" lights each time; nothing else ("Help!", talking) lights it |
| 5 | **A dry run.** Motion off. Press **Start**; survivor calls | SEEK → ORIENT; under the map, "navigation asks for" shows a turn the right way. Press **End run** |
| 6 | **Walking.** Tick **Allow motion**, press **Start**, no throws, survivor calls | Pupper turns to the voice, walks, pauses at 2 m, walks on, stops about 0.45 m from the cardboard ("I'm here. I can't see you. Can you hear me?"). Survivor says the phrase: comfort starts |
| 7 | **Dodging, standing still.** **Start from Gauntlet**: click the Gauntlet stage first, then **Start from Gauntlet**, with Pupper placed 3 m from the cardboard. Press **Projectiles**. One thrower, 3 lobs from 2.5 m | Pupper dodges and carries on along the line. Press **Projectiles over** |
| 8 | **The whole take**, everyone in place (section 1) | Do it twice before filming |

Measure on rung 6 where Pupper stops against the tape. If it is short or long by more than 0.5 m, set `reckon.forward_factor` in `config/demo.yaml` to its present value × (real distance ÷ the distance Mission Control believed), then restart the stack.

## 9. If something goes wrong (and fallbacks that still film well)

| What happens | What to do |
|---|---|
| Pupper says "I can't hear anyone yet" | Survivor louder, steady 5 s rhythm; everyone else silent. Or the operator clicks the cardboard's direction on Mission Control's compass |
| The sound module gives no bearings at all | Restart with `--no-sound`; the operator clicks the cardboard's direction on the compass when the survivor calls. Pupper turns and walks the same way on film |
| Pupper turns the wrong way | **End run**, put it back, **Start** |
| The phrase is not heard | Operator presses **Survivor said "You found me"** (terminal: `pupper phrase`). Same result |
| Pupper stops early as if it heard the phrase | **Not the phrase: carry on** |
| Pupper walks towards the cardboard and is not stopping | The survivor says the phrase now (it ends the search anywhere), or the operator presses the phrase button. If in doubt: **e-stop** |
| Dodging is slow (camera rates under 15 a second) | Section 2: close Dodging View, then `--no-kiosk`, then `--no-terrain` |
| A ball knocks Pupper over | It pauses. Stand it up (**Stand up**), **Resume** |
| Pupper settles onto the floor | A safe stop. **Stand up**, then **Resume** |
| The voice says nothing | Pupper's lines still appear in Mission Control. Check `personality/doctor.py` after the take |
| The game does not start at comfort | Teammate starts it by hand; check `data/runs/comfort-*.log` (Way A) or `ros2 topic echo /mission/mode` (Way B) |
| Anything looks unsafe | **E-stop. Always** |

If a part is not ready, it can be left out and the take still tells the story:

| Not ready | Start with | The take then |
|---|---|---|
| Sound direction | `--no-sound` | Operator clicks the voice's direction on the compass |
| Phrase detector | `--no-keyword` | Operator presses the phrase button when the survivor says it |
| Terrain agility | `--no-terrain` | Pupper stops when the survivor says the phrase (or at 6.0 m) |
| Dodging | `--no-dodge` | Throwers lob balls that miss; no dodging on film |
| Gemini voice | `--no-voice` | Lines shown in Mission Control only |

## 10. Rules for the people in the room

**Survivor**
- "Help!" once every 5 seconds, loud and clear, from the moment Pupper says "If you need help, call out" until it reaches you. Wait for Pupper to finish talking before calling: while it speaks it cannot listen.
- Say **"You found me, Pupper!"** in one go, toward Pupper, **only when Pupper is at the cardboard**. It ends the search from anywhere, so saying it early stops Pupper early. If Pupper does not react, say it again every 3 seconds.
- Never say "found me" or anything like it ("You found my puppy") at any other time, rehearsals included.
- Put the cardboard down slowly, away from Pupper, not onto it.

**Throwers**
- Only between **Projectiles** and **Projectiles over** (Mission Control's top line goes green and says PROJECTILES).
- Underhand lobs from your mark, one ball in the air at a time, 3 s apart. Front and back throws high (above head height); side throws shoulder to head height. No flat or hard throws.
- Never closer than 2 m. Keep the basket behind you.

**Everyone else:** silent during the take. To the microphones, any voice is a direction.

## 11. Commands on one page

| Do | Mission Control | Terminal (`path-navigation/tools/pupper …`) |
|---|---|---|
| Start a take | **Start** | `start` (`start --anyway` if a part is missing) |
| Allow walking | tick **Allow motion** | `motion on` |
| Projectiles coming | **Projectiles** | `throws on` |
| Projectiles over | **Projectiles over** | `throws off` |
| Survivor said the phrase | **Survivor said "You found me"** | `phrase` |
| Not the phrase | **Not the phrase: carry on** | `resume` |
| Pause / resume | **Pause** (Space) / **Resume** | `pause` / `resume` |
| End the take | **End run** | `end` |
| Start from a stage | click the stage, then **Start from …** | `goto gauntlet`, `goto cover`, `goto comfort` |
| Send a direction by hand | click the compass | `bearing 30` (left positive) |
| Stand up / lie down | **Stand up** / **Relax** | `stand` / `relax` |
| Live view | – | `watch` |
| Robot log, audio devices, CPU, temperature | the checks under the console | `run log`, `run audio`, `run top`, `run temp` |

Add `--url http://<pupper-address>:8078` to every terminal command when it runs on the laptop.
