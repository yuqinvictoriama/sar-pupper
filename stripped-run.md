# Stripped run: the whole demo from the terminal

No gamepad, no web page for the mission: only terminals. Mission Control (the web page and server on port 8078) was archived on 30 November, to `sound-navigation/archive/mission-control/`; the demo no longer uses it, and `start.sh` no longer starts it. Written on 30 November 2026 from the code (checked against commit `e4f8436`), not from the older docs; updated on 30 November for the archived Mission Control and the new `tools/pupper`. Where this page and `DEMO_DAY.md` disagree, this page follows the code: there is no phrase detector, no gamepad and no Gemini in the take.

**How to read it.** Every command is in its own block, with the machine it runs on: **Laptop** (the Mac) or **Pupper** (in an ssh session on the robot). `$PUPPER` is the robot's address, set once in each laptop terminal (section 2.1). Anything marked **UNVERIFIED** has not been checked against the code or the hardware; treat it with care.

**`tools/pupper` runs on the Pupper.** Since 30 November it talks to navigation over ROS directly, so it runs only in an ssh session on the robot, from `~/sar-pupper/sound-navigation`, as `python3 tools/pupper ...`. It sets up ROS by itself (no `source` step; **UNVERIFIED** on the Pupper: if it says ROS is not usable, run `source robot/env.sh` first). On the laptop it only prints how to log in and stops. `--url` and `PUPPER_URL` are gone, and so are the verbs `open`, `actions`, `run` and `sim`.

> **Before anything else: the Pupper has to pull the code.** The code is on GitHub at `e4f8436` or later (it includes the rename to `sound-navigation/` (`5ffcd24`), the voice clips (`d0ca994`), `bec804e` (`start.sh`, `stop.sh`, `stand_up.sh`, `relax.sh`, `legs.sh`, `play_game.sh`, the `found` command, step-and-listen) and `e4f8436`). The robot gets code only from GitHub (`git pull`), so until it has pulled **none of the commands below exist on the Pupper.** Check with 2.2, pull with 2.3; the first pull after the rename is 2.4.
>
> **The commands on this page also need the 30 November change** (Mission Control archived, `tools/pupper` rewritten, navigation publishing `/nav/telemetry`). It is the commit after `e320d17` on GitHub ("Archive Mission Control ..."): GitHub's latest commit must be newer than `e320d17`, and after the pull the Pupper must have the folder `~/sar-pupper/sound-navigation/archive/mission-control/` (2.3). With older code on the Pupper, `python3 tools/pupper` is the old Mission Control client and the commands here do not work as written.
>
> **Nothing in these commits had run on the robot when this was written** (`sound-navigation/DEPLOY.md`, last section). Give the first session an hour of rehearsal (section 2.8) before filming.

---

## 0. Cheat sheet: one take

Terminals: **STOP** = Pupper (the e-stop, and nothing else), **T1** = Pupper (start, stand up, relax, stop.sh), **T2** = Pupper (mission commands), **T3** = Laptop (the game), **T4** = Pupper (live view); optionally **T5** = Pupper (what Pupper hears, section 3.3). Every `python3 tools/pupper ...` runs on the Pupper. Mission Control is archived (`sound-navigation/archive/mission-control/`) and not used. Details in sections 3 to 5.

1. Laptop, every terminal you open (use the address of the day):

```bash
export PUPPER=10.16.140.135
```

2. Laptop, STOP, T1, T2 and T4: log in to the Pupper.

```bash
ssh -i ~/.ssh/id_ed25519_pupper -o IdentitiesOnly=yes pi@$PUPPER
```

3. Pupper, STOP, T1, T2 and T4:

```bash
cd ~/sar-pupper/sound-navigation
```

4. Pupper, T1. **Hold Pupper off the floor by its body** from the moment it prints `HOMING:` until T1 prints the homing times (`homing finished in ... s`, then `Look at the legs now`); then lay it on the start mark. That can be a minute or more. The whole start takes 1 to 4 minutes.

```bash
bash start.sh --dodge --no-view
```

5. Pupper, T4: the live view. Leave it running (Ctrl+C to leave).

```bash
python3 tools/pupper watch
```

6. Pupper, **STOP**: **type this and do NOT press Return.** It is the e-stop for the whole take. Press Return to stop Pupper; after using it, type it again. Never type anything else in STOP.

```bash
bash robot/relax.sh --now
```

7. Pupper, T1. **PUPPER STANDS UP.** Floor clear, nobody touching it.

```bash
bash robot/stand_up.sh
```

8. Pupper, T2: allow walking (it asks; answer `y`).

```bash
python3 tools/pupper motion on
```

9. Pupper, T2, when the room is silent:

```bash
python3 tools/pupper start
```

10. Pupper, T2, as Pupper reaches the 3 m strips (T4's top line reads about `3.00 m along`). It asks once (floor clear, STOP ready); answer `y`. Nobody throws until it prints `OK: dodging ARMED` or T4's `dodge` line says `ARMED`; `REQUESTED: ...` or `(cannot arm: ...)` means not armed yet (section 4, step 8):

```bash
python3 tools/pupper dodge arm
```

11. Pupper, T2, when the throwers have finished:

```bash
python3 tools/pupper dodge disarm
```

12. Pupper, T2, once Pupper has stopped in front of the cardboard:

```bash
python3 tools/pupper found
```

13. Pupper, T2, as soon as the comfort line has finished (about 6 s): end the run, then motion off.

```bash
python3 tools/pupper end
```

```bash
python3 tools/pupper motion off
```

14. Pupper, T1: lay Pupper down and stop the demo stack, in one command (the game needs its own stack; section 4, step 12). Wait for `4/4 all stopped`, about 5–10 s:

```bash
bash stop.sh
```

15. Laptop, T3, from the repo folder (`cd /Users/victoriama/Desktop/CS123/pi/sar-pupper`): the game. It starts the game's own robot stack: **hold Pupper off the floor for homing** when it asks, then put it down, lying, facing the laptop. Press **Start** on the game page to play.

```bash
sound-navigation/tools/play_game.sh $PUPPER
```

16. End of the take: press **Stop** on the game page; Ctrl+C in T3; then in T3:

```bash
sound-navigation/tools/play_game.sh $PUPPER --stop
```

17. End of the session, Pupper, T1:

```bash
bash stop.sh
```

---

## 1. What runs where

### The terminals

| Terminal | Machine | Used for | Stays open with |
|---|---|---|---|
| **STOP "e-stop"** | Laptop, ssh to the Pupper, in `~/sar-pupper/sound-navigation` | Only the e-stop: `bash robot/relax.sh --now`, typed and not sent; press Return to stop Pupper, then type it again. **Nothing else is ever typed here** (anything typed after it is added to the same line, and then nothing relaxes) | `bash robot/relax.sh --now` typed, not sent |
| **T1 "robot"** | Laptop, ssh to the Pupper, in `~/sar-pupper/sound-navigation` | `start.sh`, `stand_up.sh`, `relax.sh` (laying Pupper down on purpose), `stop.sh`, and any other Pupper command | a prompt |
| **T2 "control"** | Laptop, ssh to the Pupper, in `~/sar-pupper/sound-navigation` | `python3 tools/pupper ...`: motion, start, dodge, found, end, pause, resume | a prompt |
| **T3 "game"** | Laptop, in `/Users/victoriama/Desktop/CS123/pi/sar-pupper` | `sound-navigation/tools/play_game.sh` (starts the game on the Pupper with `subway-surfers/surfer/start.sh`, opens the tunnel and the game page) | the tunnel while the game runs |
| **T4 "watch"** (recommended) | Laptop, ssh to the Pupper, in `~/sar-pupper/sound-navigation` | `python3 tools/pupper watch`: stage, cue, what Pupper says, sound, terrain, dodge, systems, and the log | the live view |
| **T5 "hearing"** (optional) | Laptop, ssh to the Pupper | `tail -n 20 -f /tmp/sar-demo/robot.log \| grep --line-buffered "bearing"` (section 3.3): every bearing the sound module computes, degrees positive to the RIGHT | the raw hearing |

`tools/pupper` runs only on the Pupper: it sends each command to navigation over ROS (`/nav/command`) and reads navigation's snapshot (`/nav/telemetry`, five times a second while someone listens). Several can run at once: T4's log shows the commands sent from T2 (or any other terminal). Each command starts a small ROS node, so it takes a moment before it answers (expect 1 to 3 s on the Pi; **UNVERIFIED**, never timed). After each command it prints `sent. Pupper: <STATE>  motion ALLOWED` (or `motion off`) and the cue, then any new events; or `NOT SENT: ...` if navigation is not running.

### The processes on the Pupper (all started by `start.sh`)

| Process | What it does |
|---|---|
| The robot stack (`robot/demo.launch.py`, which includes `projectile-dodging/robot/sar_dodge.launch.py`) | Motors and homing, IMU, cameras, the velocity mux (navigation ranks below the gamepad, dodge and terrain inputs and above Gemini; with no gamepad and terrain only reporting, only a dodge overrides it), and the walking controller `gemini_walk`, **loaded but not active**: Pupper lies still until `stand_up.sh` |
| `robot/sound_node.py` | Runs the partner's `sound-localization/localize_angle.py` on the DJI receiver (through PipeWire, device `pulse`); publishes `/sound/bearing` and `/sound/status` |
| `robot/nav_node.py` | The mission. Starts with **motion off** (dry run). Arms and disarms the dodge node itself; publishes `/mission/mode` (`search`, `comfort`, `idle`). Obeys the commands on `/nav/command` (from `tools/pupper`) and publishes `/nav/telemetry`, which `tools/pupper` shows |
| `terrain-agility/robot/terrain_node.py` | Only reports what is in front (it never steers in the demo). This is how Pupper sees the cardboard and stops; without it Pupper cannot stop at the cover |
| `projectile-dodging/robot/dodge_node.py` (only with `--dodge`) | The dodge reflex, started **disarmed**. Uses the USB cameras |
| The voice: the lab's robot server on port 8000 (mission prompt and mission feed), `personality/event_bridge.py` | Pupper's scripted lines: a recording from `personality/clips/`, else espeak-ng. **Gemini is off** (no kiosk) |
| The subway-surfers player, `subway-surfers/surfer/server.py`, port 8770 | **Not** started by `start.sh`: only by `play_game.sh` on the laptop, after the run, once the demo stack is stopped. It runs `subway-surfers/surfer/start.sh`, the game's own robot stack (RUN_COMPONENTS.md §3). (`python3 tools/pupper game start` starts the player on the demo's stack instead; on 30 Nov that was unreliable: no `sar_walk` there, refused switches and 60 s timeouts. Do not use it in the take) |

`tools/pupper` is not among them: it is the terminal tool for the mission, run by hand on the Pupper (T2, T4).

### On the laptop

| Program | What it does |
|---|---|
| `sound-navigation/tools/play_game.sh` | ssh to the Pupper: refuses while another robot stack runs there, else runs `subway-surfers/surfer/start.sh` (the game's own robot stack, homing, and the player); an ssh tunnel `localhost:8770` to the Pupper; opens `http://localhost:8770` in the browser. `--stop` runs `surfer/stop.sh` (Pupper lies down, the game's stack stops) |
| The browser page `http://localhost:8770` | Lane Hound: the survivor's view (laptop webcam) and Pupper's view, streamed to the player on the Pupper |

---

## 2. Once per session

### 2.1 Find the Pupper's address

The address changes with the network (10.16.140.135 on 29 November, 192.168.1.73 at home). The laptop must be on the same network. Try, in order:

Laptop (needs mDNS on the network; often blocked on university Wi-Fi: **UNVERIFIED** on the venue network). The address is printed in brackets:

```bash
ping -c 1 pupper6.local
```

Otherwise: the router's list of connected devices (look for `pupper6`), or the robot's own screen if it shows the address. Once you are logged in, the Pupper prints its own addresses with:

```bash
hostname -I
```

Then, in **every** laptop terminal (STOP and T1 to T4, and T5 if used; a variable does not carry over to a new terminal):

```bash
export PUPPER=10.16.140.135
```

Log in once by hand to a new address **before** running `play_game.sh`: the first login asks to trust the host key (answer `yes`), and `play_game.sh` runs ssh in batch mode, where that question makes it fail with "cannot reach".

```bash
ssh -i ~/.ssh/id_ed25519_pupper -o IdentitiesOnly=yes pi@$PUPPER
```

### 2.2 Laptop: check the code on GitHub

Laptop:

```bash
cd /Users/victoriama/Desktop/CS123/pi/sar-pupper
```

```bash
git fetch && git status -sb
```

The first line must read `## main...origin/main`, with no `[ahead N]`. The code is on GitHub at `e4f8436` or later; this shows what GitHub has:

```bash
git log --oneline -1 origin/main
```

For this page it must be newer than `e320d17` and include the 30 November change (Mission Control archived). This prints the archived files if GitHub has it, and nothing if not:

```bash
git ls-tree --name-only origin/main sound-navigation/archive/mission-control/
```

If the first line does say `[ahead N]`, the laptop has commits GitHub does not: push them (`git push`) only if the team agrees they are ready. (The laptop repo is in the iCloud Desktop, which has cut files short before. The robot never reads the iCloud copy: it pulls from GitHub.)

### 2.3 Pupper: get the code

Pupper:

```bash
ls -ld ~/sar-pupper/path-navigation
```

- The line starts with `l` (`path-navigation -> sound-navigation`): the rename has already been pulled. Go to **Every pull**.
- It starts with `d` (a real folder): this is **the first pull after the rename**. Do 2.4 first.

**Every pull.** Stop the stack first if it is running (running nodes keep the old code until restarted):

```bash
bash ~/sar-pupper/sound-navigation/stop.sh
```

If it says `No such file` (a Pupper still on code from before 30 Nov), use `bash ~/sar-pupper/sound-navigation/robot/stop_demo.sh` instead.

```bash
(cd ~/sar-pupper && git pull --ff-only)
```

```bash
git -C ~/sar-pupper log --oneline -1
```

It should show the same commit as GitHub in 2.2 (newer than `e320d17`). The new `tools/pupper` is there if this lists the archived Mission Control files:

```bash
ls ~/sar-pupper/sound-navigation/archive/mission-control/
```

If the pull refuses because a calibration file (`projectile-dodging/config/calib/*.yaml`) was changed on both sides, do not force it: see `projectile-dodging/DEPLOY.md`, reference section 1.

### 2.4 Pupper: the first pull after the rename (once)

From `sound-navigation/DEPLOY.md`. On the Pupper, `~/sar-pupper/path-navigation` is still a real folder holding files git does not track (`data/` run logs, `models/`, caches). Git deletes ignored files there without asking when it turns the folder into a link, and refuses if there are untracked ones. So move them out, pull, move them back. Pupper, one at a time:

```bash
cd ~/sar-pupper
```

```bash
bash path-navigation/robot/stop_demo.sh
```

```bash
git status --short
```

It must show no ` M` lines (changed tracked files). If it does: `git diff > ~/robot-changes.patch && git stash`, carry on, and `git stash pop` after the pull.

```bash
git status --short --ignored --untracked-files=all path-navigation
```

That lists what will be moved (`??` and `!!` lines). Move them (the next commands use `$KEEP`: keep to this one terminal until the end of 2.4):

```bash
KEEP=~/sar-pupper-before-rename; mkdir -p "$KEEP"
```

```bash
git status --porcelain --ignored --untracked-files=all path-navigation | awk '$1=="??" || $1=="!!" {print $2}' | while read -r f; do mkdir -p "$KEEP/$(dirname "$f")" && mv "$f" "$KEEP/$f"; done
```

```bash
git status --short --ignored --untracked-files=all path-navigation
```

It must print nothing now. Then:

```bash
git pull --ff-only
```

```bash
ls -l path-navigation
```

It must show `path-navigation -> sound-navigation`. Put the run logs and the model back (never over a file the pull brought):

```bash
cp -an "$KEEP/path-navigation/." sound-navigation/
```

```bash
ls sound-navigation/data sound-navigation/models
```

Keep `~/sar-pupper-before-rename` until a run has worked. If `git pull --ff-only` says "Not possible to fast-forward", the Pupper has commits of its own (`git log --oneline origin/main..HEAD`): tell the team; do not reset them away.

### 2.5 Tests

On the laptop (the laptop's own `python3` has numpy but not PyYAML or pytest, so use a virtual environment; 30 November, morning: 96 passed, 1 skipped, about 30 s; 30 November, afternoon, with the new `tools/pupper` and its 14 tests in `tests/test_pupper_cli.py`: 123 passed on a laptop that also has sherpa-onnx and the keyword model; with only `pytest numpy pyyaml`, the 24 phrase-detector tests are skipped, so expect 99 passed, 1 skipped). Laptop, once:

```bash
python3 -m venv ~/sar-venv
```

```bash
~/sar-venv/bin/pip install pytest numpy pyyaml
```

Then, from the repo folder:

```bash
~/sar-venv/bin/python -m pytest sound-navigation/tests -q
```

On the Pupper (**UNVERIFIED**: whether pytest is installed on the robot's image). Pupper:

```bash
cd ~/sar-pupper/sound-navigation && python3 -m pytest tests -q
```

If it says `No module named pytest`, rely on the laptop run.

### 2.6 Hardware checks

**Battery** (Pupper; `start.sh` prints it too). Under 16.5 V the motors cannot keep up, homing stops short and Pupper may not stand; under 15.5 V the Pi switches itself off. Change it before starting.

```bash
python3 ~/sar-pupper/projectile-dodging/robot/homing_report.py --battery-only
```

**The `llm-agent` service** takes processor time and camera pictures from dodging. Pupper:

```bash
systemctl is-active llm-agent
```

If it says `active`:

```bash
sudo systemctl stop llm-agent
```

It may come back after a reboot (**UNVERIFIED**: whether it is enabled at boot; `systemctl is-enabled llm-agent` tells you). `start.sh` warns if it is running.

**The DJI Mic 3 receiver**: plugged into a USB socket of the Pupper, in **Q (quadraphonic)** mode, all four transmitters on and linked (TX1 front-left, TX2 front-right, TX3 back-left, TX4 back-right, on the 120 × 234 mm rectangle). Pupper:

```bash
arecord -l
```

It should list a card named "Wireless Mic Rx" or DJI. `start.sh` checks this first.

**Each transmitter on its own channel** (works with the stack running; it prompts you to speak near TX1, TX2, TX3, TX4 in turn; each should peak on a different channel). On 29 November channel 3 was silent, and then every bearing is rejected. Pupper:

```bash
cd ~/sar-pupper/sound-navigation && python3 sound-localization/test_channels.py --device pulse --transmitters 4
```

**Homing** happens at every `start.sh`: every leg joint drives to its end stop the moment the stack starts. Hold Pupper off the floor by its body (or on its stand) so no leg touches anything, from the line `HOMING:` until `start.sh` prints the homing times (`homing finished in ... s`, then `Look at the legs now`), not for a fixed time: the times come only once the controllers have loaded, which can take a minute or more. `start.sh` names an uneven leg pair there too. To read them again, Pupper:

```bash
python3 ~/sar-pupper/projectile-dodging/robot/homing_report.py --log /tmp/sar-demo/robot.log
```

Then look: all four legs folded the same way. If one sits further forward, home again (`bash stop.sh`, then `bash start.sh ...` with the legs free); it cannot be corrected while running.

**Cameras, for dodging.** In a new room or new light, the ball-colour calibration must be done again first: `projectile-dodging/DEPLOY.md`, step C (30 to 40 min, with the dodge node **not** running). Same room and light as the last calibration: skip it. With the demo stack running with `--dodge` and Pupper standing (section 3), Pupper:

```bash
(cd ~/sar-pupper/projectile-dodging && source robot/env.sh && python3 tools/check_setup.py)
```

Every line should say `OK` (**UNVERIFIED** with the demo's stack: the script was written for dodging's own `robot/start.sh`, and its mux line may read differently). The cameras' picture rates, live (Ctrl+C to leave). Below about 15 pictures a second, dodging gets noticeably worse. Pupper:

```bash
bash ~/sar-pupper/projectile-dodging/robot/watch.sh
```

### 2.7 Pupper's voice (Gemini off)

The 14 scripted lines are recorded in `sound-navigation/voice-clips/`; `start.sh` copies them into `personality/clips/` (since 2 Dec an eager male voice, Piper `en_US-libritts_r-medium` speaker 678; before, macOS `say`, Samantha; one voice for every line). A different recording already on the robot (an older one, or Gemini's from 29 Nov) is replaced and kept in `personality/clips/replaced/`; `start.sh` says so (`voice: replaced the robot's own saved.wav ...`). Until the 30 Nov night it used `cp -n` and kept them, which is how the comfort line came to play in a deep voice. It prints `voice: N recordings in personality/clips/`. A line with no recording is spoken by espeak-ng, if installed. Pupper:

```bash
ls ~/sar-pupper/personality/clips/
```

```bash
which espeak-ng
```

If it prints nothing and you want the fallback voice (**UNVERIFIED** whether it is installed on this Pupper):

```bash
sudo apt install espeak-ng
```

With the stack running (section 3), a voice check; nothing moves. Pupper should say "Voice check. Pupper here." Pupper:

```bash
python3 ~/sar-pupper/personality/run.py say test
```

Why it is silent, link by link (reads only). Pupper:

```bash
python3 ~/sar-pupper/personality/doctor.py
```

### 2.8 First session: rehearse before filming

In this order; stop at the first that fails and use section 7.

1. Start the stack (section 3) and stand Pupper up. Check `bash robot/legs.sh status` (T1) says `ACTIVE`, and practise the stop: in STOP, press Return on the typed `bash robot/relax.sh --now` and watch Pupper settle; type it again in STOP; stand Pupper up again (T1). Time one `tools/pupper` command, so everyone knows how long a command takes to answer (T2; it only reads): `time python3 tools/pupper`.
2. **Sound**, motion off: the clap test in section 3.3, then the survivor calls "Help!" from behind the cardboard; T4's `sound` line should point at the cardboard.
3. **Dry run**, motion off: `python3 tools/pupper start`; the survivor calls. T4 shows `SEEK` then `ORIENT` with a turn the right way; nothing walks. Then `python3 tools/pupper end`.
4. **Walking**, motion on, no throws: the whole walk to the cardboard and the stop in front of it. Measure where it stops. If Pupper's distance in T4 differs from the tape by more than 0.5 m, `reckon.forward_factor` in `sound-navigation/config/demo.yaml` needs changing (commit, push, pull, restart).
5. **Dodging alone**: Pupper on open floor, no run, floor clear, STOP ready. T2: `python3 tools/pupper dodge arm`. It asks once (answer `y`), stands Pupper up if it is lying down, allows motion if it is off, then arms and waits for the dodge node to say `ARMED`. One thrower, three lobs from 2.5 m, then `python3 tools/pupper dodge disarm` and `python3 tools/pupper motion off`.
6. **The game hand-off**, Pupper lying: T1 `bash stop.sh` (the demo stack), then `sound-navigation/tools/play_game.sh $PUPPER` on the laptop (hold Pupper for homing when it asks); check the game page opens; do not press Start; `sound-navigation/tools/play_game.sh $PUPPER --stop`; then T1 `bash start.sh --dodge --no-view` again (homing) for the next take.
7. The whole take twice.

---

## 3. Start the stack

### 3.1 The command

Pupper, T1, in `~/sar-pupper/sound-navigation`. **Someone holds Pupper off the floor for homing**, from the line `HOMING:` until T1 prints `homing finished in ... s` and `Look at the legs now`.

**Full demo, with dodging** (the take):

```bash
cd ~/sar-pupper/sound-navigation
```

```bash
bash start.sh --dodge --no-view
```

**Sound navigation only** (no dodge node; the throwers do not throw):

```bash
bash start.sh
```

What `start.sh` turns on, from the code: robot stack with `gemini_walk` loaded but not active, sound module, navigation with motion **off**, **terrain agility on**, Pupper's scripted voice, **Gemini off**, no phrase detector; `--dodge` adds the dodge node (disarmed). `--no-view` leaves out Pupper Dodging View (a web page on port 8077), which only costs processor time here; the dodge node still saves every throw, and Dodging View can be started later with `bash ~/sar-pupper/projectile-dodging/robot/dodging_view.sh`.

Do **not** add `--motion` (navigation could walk as soon as a run starts), `--gemini`, `--keyword` or `--no-terrain` (nothing then stops Pupper at the cardboard). `bash start.sh --help` lists the flags (`--no-view` is listed too from the commit after `e4f8436`; at `e4f8436` it works but is not listed). `stop.sh` takes no options: `--help` prints its help, any other option is refused ("nothing stopped"), and it refuses to run on a Mac (since the commit after `e4f8436`; at `e4f8436` itself even `--help` stopped everything).

The stack runs on its own (`setsid nohup`): if the ssh connection drops, everything keeps running; log in again. Log: `/tmp/sar-demo/robot.log` (the stack, navigation and the sound module).

### 3.2 What "ready" looks like

It takes one to four minutes. In order, it prints:

- `sound: the DJI receiver is plugged in: card ...` (else `sound: NO DJI RECEIVER`), and `voice: 14 recordings in personality/clips/` (or more);
- the battery line and the `HOMING:` warning;
- `[1/4] robot stack, navigation (motion: false), dodging (not armed), terrain agility, sound module`, then the homing times, then these five lines, all `ok` (`dodge node up` only with `--dodge`):

```
      ok: path navigation up
      ok: dodge node up
      ok: terrain agility ready
      ok: starting the sound module
      ok: with 4 or more input channels
```

- `[2/4] Pupper's scripted voice (the robot server, the mission feed, the event bridge); Gemini off` and `Gemini: off (no app connected to the mission feed)`;
- `[3/4] Pupper Dodging View (Mission Control is archived: the demo runs from tools/pupper)`; if an old Mission Control from before the 30 November change was still running, also `closed an old Mission Control ...`;
- `[4/4] ready.`, a short list including `Live view: python3 .../tools/pupper watch`, and last, the walking controller:

```
      walking controller gemini_walk: loaded and ready, NOT active (Pupper is lying down, motors relaxed). Stand up: bash .../stand_up.sh
      Pupper is lying down and nothing may move it. Stand up (bash .../stand_up.sh), then tools/pupper motion on, tools/pupper start.
```

Bad signs: `NOT YET: ...` (that part is not up: look in `/tmp/sar-demo/robot.log`), `SOUND MODULE PROBLEM: ...`, `Gemini: N app(s) STILL CONNECTED`, `NOT LOADED`, `NO CONTROLLER MANAGER`, `PUPPER CANNOT STAND UP YET`. Section 7 has the fixes.

### 3.3 Checking each part from the terminal

The live view of everything (Pupper, T4, in `~/sar-pupper/sound-navigation`; Ctrl+C to leave):

```bash
python3 tools/pupper watch
```

At the top: the stage, the cue (who does what now), Pupper's last line, the `sound` line (listening or not, the last bearing, marked `(not used: moving or unsure)` when navigation ignored it (since the 30 Nov evening only while Pupper moves or talks: `sound.min_confidence` is 0, so every bearing above the script's loudness threshold is used, whatever its check), the fix and how many bearings it came from, and while turning `going N deg left/right (step N)`), the `terrain` line (the nearest tall obstacle, and the cover's range once seen), the `dodge` line (armed or not, and `(cannot arm: ...)` with the reason) and `systems`. Below: the log, built from navigation's snapshots: the commands sent from any terminal, events, Pupper's lines and stage changes. Lines from before `watch` started are tagged `earlier`. If navigation stops answering, the top line says `NAVIGATION SILENT FOR N s` (or `NO DATA` if it never answered): see section 7.2.

One look instead (Pupper, T2):

```bash
python3 tools/pupper
```

Only the log, as it comes (Pupper, any terminal; Ctrl+C to leave):

```bash
python3 tools/pupper log
```

The status block's last line, `systems`, lists IMU, walking, sound, terrain, dodge, voice; a required part that is down reads `... missing`. `voice` is green when Pupper can speak (its recordings, espeak-ng or a Gemini app). `voice missing` means Pupper will be silent: run `personality/doctor.py` (2.7). It does not block a start. `walking` is present only while Pupper stands.

The walking controller (Pupper; exit code 0 = ACTIVE, 1 = loaded not active, 2 = not loaded, 3 = no controller manager):

```bash
bash robot/legs.sh status
```

For `ros2` commands, a terminal on the Pupper needs the ROS environment once (Pupper, in `~/sar-pupper/sound-navigation`; `tools/pupper` does not need it, it sets this up by itself):

```bash
source robot/env.sh
```

**The sound module**, motion off. `"alive": true` once a second means the partner's script runs with the receiver open (Ctrl+C to leave). Pupper:

```bash
ros2 topic echo /sound/status
```

Then the bearings, one message per located sound (Pupper):

```bash
ros2 topic echo /sound/bearing
```

Clap once 1 m from Pupper on each side in turn: in front, left, right, behind. **`bearing` is in degrees, 0 = nose, positive to the RIGHT**, so they should read near 0, −90, +90 and ±180. Front reading near ±180 (and behind near 0) means two microphone channels are swapped front to back; left and right the wrong way round means they are swapped left to right. Then, from the left, call one long "Heeelp" the way the survivor will: it should read near −90 like the clap (before 1 Dec a long call was often placed wrongly while claps were right). `check` other than `ok` means the four delays disagree or the fit is off; since the 30 Nov evening navigation uses that bearing anyway (`sound.min_confidence: 0`), the check is only a label. (In `tools/pupper` the same sound is shown as "N deg left/right", already converted.) The sign has never been checked on the hardware: do this test.

**What Pupper hears, live** (optional, T5 or any spare Pupper terminal; no ROS set-up needed). The sound module writes every bearing it computes to the robot log, with its check (`ok`, `fit` or `inconsistent`), its fit and its loudness (`rms`). The bearings so far (Pupper):

```bash
grep --line-buffered "bearing" /tmp/sar-demo/robot.log
```

`grep` alone reads the log once and stops. To keep it running as new bearings come in (Ctrl+C to leave), Pupper:

```bash
tail -n 20 -f /tmp/sar-demo/robot.log | grep --line-buffered "bearing"
```

These degrees are the sound module's: **positive to the RIGHT**, like `/sound/bearing`. `tools/pupper` says left or right in words, and `python3 tools/pupper bearing 30` means 30° to the **LEFT**.

**The mission's mode** (`search`, `comfort` or `idle`; Pupper):

```bash
ros2 topic echo /mission/mode
```

**Terrain**: navigation switches terrain off while `IDLE`, so check it during a dry run: motion off, Pupper standing on open floor, after `python3 tools/pupper start` (T2). The `terrain` line in `tools/pupper` should then say `nothing tall in view`; `python3 tools/pupper end` afterwards. If it reads a tall thing at about 0.17 m, the front microphone housings are in the camera's view (they are ignored under 0.25 m, `gauntlet.min_obstacle_range`).

**The dodge node**: the `dodge` line in `tools/pupper` (`not armed` is right before a take), and `bash ~/sar-pupper/projectile-dodging/robot/watch.sh` for the camera rates (section 2.6).

The robot log, live (Pupper; Ctrl+C to leave):

```bash
tail -f /tmp/sar-demo/robot.log
```

---

## 4. One take, step by step

People: **Operator** at the laptop (STOP, T1, T2, T4, all ssh sessions on the Pupper, and T3 on the laptop for the game), behind the start mark; **Survivor** behind the cardboard; **two Throwers** 3 m out on each side, level with the 4 m mark; **Camera**; a **Spotter** near Pupper during stand-up (hands off). There is no gamepad: the operator's stop is `bash robot/relax.sh --now`, typed and unsent in the STOP terminal.

The course (along the line from the start mark): throw strips at 3 m and 5 m; cardboard near face about 5.5 m from the start mark, survivor at about 6 m (about 0.45 m behind the cardboard). Pupper is never told where the survivor is.

1. **Place.** Pupper lying on the start mark, facing any way (a random direction shows the listening). Cardboard standing; the survivor behind it, near its middle, about 0.45 m back. Tape measure removed. Laptop with the operator behind the start mark.

2. **Arm the stop first.** Operator, **STOP** terminal: type and leave unsent. Press Return only to stop Pupper; after using it, type it again. Nothing else is ever typed in STOP.

```bash
bash robot/relax.sh --now
```

3. **Stand up.** Operator, Pupper, T1. **PUPPER STANDS UP.** It refuses if Pupper is tilted more than 20° or moving: set it on the floor and let go.

```bash
bash robot/stand_up.sh
```

It must end with `stand up: OK through ... walking controller gemini_walk: ACTIVE (Pupper is standing)`.

4. **Allow motion.** Operator, T2. It asks "Allow motion? Pupper will walk when a run starts. Keep the stop typed and ready: bash robot/relax.sh --now (no gamepad). [y/N]"; answer `y`. T2 then prints `sent. Pupper: IDLE  motion ALLOWED`, and T4 shows `MOTION ALLOWED`.

```bash
python3 tools/pupper motion on
```

5. **Start**, with the room silent. Operator, T2:

```bash
python3 tools/pupper start
```

`sent. Pupper: ...` means navigation received it; the state it shows may still be the old one. Look at T4: the state goes `PREFLIGHT`. `NOT SENT: ...` or `SENT, BUT NO ANSWER: ...` means navigation is not running or not answering (section 7.2). If T4's log says `preflight failed: missing ...`, a required part (IMU, walking, sound, terrain) is down: fix it (section 7). `python3 tools/pupper start --anyway` starts without the missing parts except the IMU; use it only knowingly (never with terrain missing).

6. **Pupper's opening line** (`PREFLIGHT`): "Pupper, on duty. If you need help, call out. I will come to your voice." **Survivor: wait until it has finished**, then call "Help!" once every 5 s, loud and steady, until Pupper reaches the cardboard. While Pupper speaks it does not listen. Everyone else silent.

7. **What Pupper does**, as T4 shows it:
   - `SEEK`: stands and listens. No usable bearing in 20 s: "I can't hear anyone yet. Call out if you need help. Still searching." After 60 s it turns a quarter and listens again.
   - `ORIENT` / `CONFIRM` (**listen, turn, step**; since the 30 Nov evening the whole search): on the first usable bearing it says "I hear you. Keep calling. I'm coming to you.". Then, over and over: it turns to what it heard, walks 0.3 m, stops and listens (up to 6 s, ending at the first good bearing), and turns to the new bearing. Nothing heard at a stop: it steps on the way it was going. A bearing more than 45° off its way counts only if a second call comes from there too (one alone is taken for an echo). It never commits to a line by itself: no `ZONE1`, no `REFIX`, no stops every metre.
   - It stops stepping while dodging is armed (step 8), and for good on **`python3 tools/pupper straight`** (T2): no more listening, it walks straight on the way it is heading (`ZONE2`) and still stops for the cardboard. Optional: use it if Pupper is heading for the cardboard and you want it to stop turning. `found` and `end` stop it too.

8. **Projectiles (only with `--dodge`).** As Pupper reaches the **3 m strips** (T4's top line reads about `3.00 m along`), Operator, T2:

```bash
python3 tools/pupper dodge arm
```

   It checks the dodge node is running, then asks once: "Arm dodging? Pupper may jump sideways at any moment. Floor clear around it; STOP typed and ready (bash robot/relax.sh --now). [y/N]". Answer `y` only if that is true. Pupper is already standing with motion allowed here, so it goes straight to arming (`[1/3] Pupper is standing`, `[2/3] motion is allowed`, `[3/3] arming`) and waits up to 6 s for the dodge node. It ends with one of:
   - `OK: dodging ARMED (the dodge node says so)`: armed.
   - `REQUESTED: dodging is on, but navigation holds the arm for now: <reason>`: not armed YET (see below).
   - `FAILED: ...` or `Dodging NOT armed: ...` or `Cannot arm dodging: ...`: not armed; it says why. Nobody throws (section 7.2).

   **Throwers throw only once T4's `dodge` line says `ARMED`** (or T2 printed `OK: dodging ARMED`). If T2 printed `REQUESTED` or T4 says `(cannot arm: ...)`, it is not armed YET. The request is kept, and it arms by itself as soon as the reason clears; from `dodge arm` until `dodge disarm` (once it has set off) Pupper stands still, armed or not. If you armed too early, send `python3 tools/pupper dodge disarm` now and arm again at the strips. The reasons: "Allow motion is off", "the run is paused", "Pupper has stopped (hold)", "Pupper has not set off yet" (`PREFLIGHT` or `SEEK`), "Pupper is at the cover: no dodging there (a dodge could push it into the cardboard)". (In simulation, an arm sent in `PREFLIGHT` armed itself later and Pupper stood at the start mark until `dodge disarm`.) `start` clears an arm left from before the run. Armed, Pupper **stands still** and only dodges. Underhand lobs, one ball in the air at a time, 3 s apart, from at least 2 m. About four balls. Then, Operator, T2:

```bash
python3 tools/pupper dodge disarm
```

   **Survivor: call "Help!" right after**: Pupper listens once, turns to the voice (the dodges pushed it off its line) and walks on. Arm at the 3 m strips, not later: a dodge near the cardboard can push Pupper into it.

9. **The stop at the cardboard.** Terrain agility sees the cardboard (a tall thing at least 0.8 m wide ahead). Straight ahead, Pupper stops about 0.6 m from the camera to the cardboard (`gauntlet.obstacle_stop_range`, checked first); the 0.45 m of `arrive.stop_range` applies only when the cardboard is off to the side. **Pupper never decides it has arrived** (since the 30 Nov evening): it stays in its walking stage, stands still and says nothing, and T4's cue says "Pupper is standing still: the cover is in front of me". Only the operator's `found` (step 10) ends the search. It stands still the same way for anything else tall in its lane ("something tall is in my way") and **walks on by itself** 1 s after that is gone (`gauntlet.lane_clear_s`): clear it away, no command needed. Dodging can be armed while it stands, except right in front of the cardboard. (On 30 Nov at 15:46 a tall thing 0.26 m wide, 0.56 m ahead, stopped the first step: before this change that stop was final, "I'm here", and `dodge arm` was refused.)

10. **Found.** The survivor answers Pupper (for the film); then Operator, T2:

```bash
python3 tools/pupper found
```

   State `RESCUE` (comfort), `/mission/mode` = `comfort`, dodging disarmed. Pupper stands still and says the comfort line, about 6 s: "I've got you. You're not alone now. Would you like to play a game with me? It's called Lane Hound, my version of Subway Surfers." (no breathing exercise since the 30 Nov night). `found` works from any stage of a run, so never send it early by mistake; if you do, `python3 tools/pupper resume` puts the run back where it was (only before `end`).

11. **End the run.** As soon as the comfort line has finished (about 6 s), Operator, T2:

```bash
python3 tools/pupper end
```

```bash
python3 tools/pupper motion off
```

   T4: `IDLE`, `dry run (motion off)`. Navigation sends nothing to the legs in comfort or after `end`, and the game does not need comfort (`play_game.sh` and the player never look at the mission's state), so ending here changes nothing for the game. The demo stack is stopped before the game (step 12). Pupper is still standing.

12. **To the game.** To move Pupper to the laptop, lay it down first (never lift a standing Pupper). `stop.sh` does that and then stops the demo stack, so no `relax.sh` is needed before it. Operator, T1 (not STOP). The game runs on its own robot stack (`subway-surfers/surfer/start.sh`, the way it works in RUN_COMPONENTS.md §3), which refuses to start beside the demo's; `play_game.sh` checks, and names this command if you forget:

```bash
bash stop.sh
```

   Wait for `4/4 all stopped`. If it says `THE LEGS DID NOT RELAX`, hold Pupper by its body.

   Carry Pupper, lying, to about 1 m in front of the laptop, facing it, with **0.5 m of clear floor on each side** (it sidesteps) and room to jump. The survivor stands in front of the laptop's webcam.

13. **Start the game.** Laptop, T3, in the repo folder:

```bash
sound-navigation/tools/play_game.sh $PUPPER
```

   It checks that no other robot stack runs on the Pupper, then starts the game's robot stack. **That homes the legs: it asks you to press Return once someone holds Pupper off the floor by its body**, and says when homing is over (about a minute); then put Pupper down, lying, facing the laptop. It starts the player, opens the tunnel and opens the game page `http://localhost:8770` (if laptop port 8770 is taken it picks another and says so). Do not use `python3 tools/pupper game start` here: it starts the player on the demo's stack, which did not work on 30 Nov. The STOP terminal's `bash robot/relax.sh --now` asks the player to let go and switches the leg controllers off (not yet tried on the game's stack); `play_game.sh $PUPPER --stop` also lays Pupper down. On the game page: allow the camera, press **Use webcam**, then **Calibrate** (the survivor's hips and shoulders in view); pick the Level. **Pressing Start stands Pupper up and it plays** (its own controller, `sar_walk`, takes the legs). The left runner is the survivor's (webcam, or arrow keys), the right is Pupper's.

14. **End the game.** Press **Stop** on the game page: Pupper stands still. Then Ctrl+C in T3 (closes the tunnel; the player keeps running), and Laptop, T3:

```bash
sound-navigation/tools/play_game.sh $PUPPER --stop
```

   It runs `subway-surfers/surfer/stop.sh` on the Pupper: the player lets go, Pupper lies down, the game's robot stack stops; the laptop's tunnels to it are closed. The next take needs the demo stack again: T1 `bash start.sh --dodge --no-view` (homing: hold Pupper).

**Without the game**: steps 10 and 11 as above, then T1 `bash robot/relax.sh`.

---

## 5. Between takes

Without the game the stack stays up between takes: no restart, no homing. **After the game** the demo stack was stopped (section 4, step 12): `play_game.sh $PUPPER --stop` (if not done yet), then T1 `bash start.sh --dodge --no-view` (hold Pupper for homing), then carry on from step 2.

1. If the game ran and is still up, Laptop, T3: `sound-navigation/tools/play_game.sh $PUPPER --stop`.
2. If the run has not ended, Operator, T2: `python3 tools/pupper end`, then `python3 tools/pupper motion off`.
3. If Pupper is still standing, Operator, T1:

```bash
bash robot/relax.sh
```

4. Carry Pupper, lying, back to the start mark, facing a new random direction. Stand the cardboard up, collect the balls, remove anything from the line.
5. Check, Pupper T2: `python3 tools/pupper` shows `IDLE`, `dry run (motion off)`, `dodge ... not armed`. Check T4's `watch` is still running (restart it with `python3 tools/pupper watch` if its ssh dropped). Check STOP still shows `bash robot/relax.sh --now` typed and unsent (type it again if it was used).
6. Start again from section 4, step 2 (type the stop, then stand up).

Restart the stack (`bash stop.sh`, then `bash start.sh --dodge --no-view`, holding Pupper for homing) only after a `git pull`, a config change, a battery change, or a crash.

---

## 6. Stopping everything

Pupper, T1, in `~/sar-pupper/sound-navigation`. It first makes the game player let go of the legs, then relaxes them (Pupper settles onto the floor), then force-kills, all at once, the launch (navigation, the sound node, terrain, dodging, the robot stack), the sound script (`localize_angle.py`), the voice, the robot server, any Gemini kiosk and the sound-nav side demo. It prints each step (`[stop] 1/4` to `4/4`) and should take about 5–10 s (not yet timed on the robot; until 2 Dec it waited 20 s for the launch, which never heard the request to quit, and killed it anyway):

```bash
bash stop.sh
```

It should end with `[stop] 4/4 all stopped: nothing of the demo is running (N s)` (exit 0). If it ends with `4/4 NOT everything stopped:`, it lists exactly what is still running and exits 1: run it again; if that stays, `sudo reboot` with Pupper lying down. (Since the 30 Nov evening; before, it often left nodes running and still said all stopped.) Never pass it an option. Since the commit after `e4f8436` it refuses any option but `--help`, and refuses to run on a Mac; at `e4f8436` itself even `--help` stopped everything. Ctrl+C in T4 (and T5) on the Pupper, and in T3 on the laptop; clear the typed line in STOP (Ctrl+U) or close it.

To switch the robot off afterwards, shut the Pi down before removing the battery (Pupper):

```bash
sudo poweroff
```

---

## 7. Emergency, and when something fails

### 7.1 Stopping Pupper with no gamepad

Keep `bash robot/relax.sh --now` **typed and unsent in the STOP terminal** whenever Pupper stands, and type nothing else there (anything typed after it joins the same line, `--nowbash ...`, and `relax.sh` then refuses with "unknown option": nothing relaxes). After using it, type it again. From fastest-acting to most complete:

| Level | Where | Command | Effect |
|---|---|---|---|
| Soft stop | Pupper, T2 | `python3 tools/pupper pause` | Navigation stops walking as soon as it gets the command and holds Pupper still, standing; dodging is disarmed while paused. `python3 tools/pupper resume` carries on. The command itself takes a moment to start (expect 1 to 3 s; **UNVERIFIED**, never timed). Does nothing in comfort or during the game |
| **The e-stop** | Pupper, STOP (press Return) | `bash robot/relax.sh --now` | Every leg controller off: Pupper drops to the floor. Takes the legs back from the game first. Takes a few seconds to act (ROS start-up on the Pi; **UNVERIFIED**, never timed) |
| Everything | Pupper, T1 | `bash stop.sh` | Relaxes first, then stops the whole stack |
| ssh dead (STOP, T1, T2 and T4 frozen) | At Pupper | No remote stop | Every terminal that could stop Pupper is an ssh session, so with ssh dead **nothing on the laptop can stop it**; the stack keeps running and navigation keeps doing what it was doing. (It still stops by itself at the cardboard, if terrain sees it, and at `arrive.hard_stop`, 7.2 m.) The Spotter (or whoever is nearest) goes to Pupper and holds it still by its body (not lifting it while it stands), and uses the last resort below if needed. Meanwhile try to log in again from a new laptop terminal (section 2.1) and use `bash robot/relax.sh --now` there |
| During the game | The game page | **Stop** | Pupper stands still; then the e-stop if needed |
| Nothing answers | The robot | Switch off its power | Last resort (where the switch is on this build: **UNVERIFIED**) |

`relax.sh` without `--now` goes through the lab's robot server first and can wait behind its queue: for an emergency always use `--now`. It ends with `relax: OK ...` or `relax: FAILED ...`; if FAILED, run `bash stop.sh`.

After a fall (T4: paused, "not standing level"): Pupper may lie limp although `legs.sh status` says `ACTIVE` (the controller latched its own e-stop). Pupper, T1, then T2:

```bash
bash robot/stand_up.sh --again
```

```bash
python3 tools/pupper resume
```

### 7.2 When X fails

All commands on the Pupper in `~/sar-pupper/sound-navigation` unless marked Laptop.

| Symptom | Do |
|---|---|
| `git pull` says "would lose untracked files in them: path-navigation" | The first pull after the rename: section 2.4 |
| `git pull` brings nothing new / `start.sh` not found | Check 2.2: GitHub must have `e4f8436` or later. Then pull again (2.3; the first pull after the rename is 2.4) |
| `start.sh`: "A robot stack is already running" | `bash stop.sh`, then start again |
| `start.sh`: `NO DJI RECEIVER` | Plug it in (Q mode, transmitters on), check `arecord -l`, then `bash stop.sh` and start again |
| `start.sh`: `SOUND MODULE PROBLEM`, or `/sound/status` has `"alive": false` | `grep -a -e Selected -e Four-channel -e "Could not" /tmp/sar-demo/robot.log`; replug the receiver; `bash stop.sh`, start again. The node restarts the script by itself if the receiver was still waking up |
| Claps give no `/sound/bearing`, or every `check` is not `ok` | A silent transmitter: `python3 sound-localization/test_channels.py --device pulse --transmitters 4`. Too quiet: `dji.threshold` (0.01) in `config/demo.yaml` |
| Pupper says "I can't hear anyone yet" | Survivor louder, steady 5 s rhythm, after Pupper finishes talking; everyone else silent. As a last resort the operator gives the direction by hand, T2: `python3 tools/pupper bearing 30` (degrees, **positive to the LEFT** here, the opposite of `/sound/bearing` and the robot log; refused unless the stage is `SEEK` to `ZONE2`) |
| `walking controller gemini_walk: NOT LOADED` | `bash robot/legs.sh load`; `grep spawn_controllers /tmp/sar-demo/robot.log` shows why |
| `NO CONTROLLER MANAGER` | The stack is not running or crashed: `tail -40 /tmp/sar-demo/robot.log`, then `bash stop.sh` and start again |
| `stand up: REFUSED ...` (the reason, e.g. tilted or moving, is on the line above it or in the robot server's message) | Pupper is on its side or being held: set it on the floor, let go, run `bash robot/stand_up.sh` again |
| `stand up: OK` but Pupper does not get up, or one leg sits wrong | Battery or homing: `python3 ../projectile-dodging/robot/homing_report.py --log /tmp/sar-demo/robot.log`. Change the battery, or home again (`bash stop.sh`, start with the legs free) |
| `~/gemini_pupper` missing (no `gemini_walk`) | `PUPPER_WALKER=neural_controller_default bash robot/stand_up.sh` |
| `tools/pupper`: `NOT SENT: nobody listens on /nav/command ...`, or `SENT, BUT NO ANSWER: ...` (T4 then shows `NO DATA` or `NAVIGATION SILENT`) | Navigation (`robot/nav_node.py`) is not running. `tail -40 /tmp/sar-demo/robot.log`, then restart the stack (`bash stop.sh`, `bash start.sh --dodge --no-view`, holding Pupper for homing) |
| `tools/pupper`: `No word from navigation (/nav/telemetry) yet`; T4: `Pupper: NO DATA` or `NAVIGATION SILENT FOR N s` | The same: navigation is not running, or has stopped. `tail -40 /tmp/sar-demo/robot.log`; it respawns by itself (then motion is off again); if it stays silent, restart the stack as above |
| `tools/pupper` prints `tools/pupper runs ON THE PUPPER` | It was run on the laptop: run it in an ssh session on the Pupper, in `~/sar-pupper/sound-navigation` |
| `tools/pupper` prints `ROS is not usable here even after .../robot/env.sh` | Not on the Pupper, or the robot's ROS set-up is missing; check you are in `~/sar-pupper/sound-navigation` on the Pupper |
| `tools/pupper` prints `--url is gone` or `... was Mission Control's, which is archived` | An old command from before the 30 November change: drop `--url ...` and run it on the Pupper |
| `python3 tools/pupper watch` on the Pupper fails, or behaves like the old Mission Control client | The Pupper has code from before the 30 November change: pull (2.3) and restart the stack |
| `start` does nothing; T4's log: `preflight failed: missing ...` | The named part is down. `walking`: stand Pupper up first. `terrain`: do not start; restart the stack. `sound`: see above |
| `dodge arm` prints `REQUESTED: ...`, or T4 shows `(cannot arm: ...)` | Not armed YET: the request is kept and arms by itself as soon as the reason clears (motion off, run paused, hold, Pupper not set off yet, or at the cover); from `dodge arm` until `dodge disarm` (once it has set off) Pupper stands still, armed or not. Armed too early: `python3 tools/pupper dodge disarm`, and arm again at the 3 m strips |
| `dodge arm` prints `Cannot arm dodging: ...` | Nothing changed; it says why: the dodge node is not running (stack started without `--dodge`), comfort (`RESCUE`: dodging is not for comfort), or the dodge node cannot dodge |
| `dodge arm` prints `Dodging NOT armed: ...` | A step failed and it says which: Pupper did not stand up (see the `stand_up.sh` output above it), navigation did not allow motion, or `NOT SENT` (navigation not running, above). Nobody throws |
| `dodge arm` prints `FAILED: ... does not say ARMED after 6 s` | Nobody throws. `python3 tools/pupper dodge disarm`; check the camera rates (`bash ~/sar-pupper/projectile-dodging/robot/watch.sh`) and `tail -40 /tmp/sar-demo/robot.log` |
| T4 shows `dodge NOT RUNNING` | The stack was started without `--dodge` |
| Dodging slow (camera rates under 15 a second) | `sudo systemctl stop llm-agent`; make sure Dodging View is not running (`--no-view`) |
| A ball knocks Pupper over | T4 shows paused. `bash robot/stand_up.sh --again`, then `python3 tools/pupper resume` |
| Pupper settles onto the floor mid-run | Paused ("the walking controller is not active"). `bash robot/stand_up.sh`, then `python3 tools/pupper resume` |
| T4: `HOLD`, "terrain agility has gone quiet" | The camera or terrain node stopped: look at the end of `/tmp/sar-demo/robot.log` (`tail -n 80 /tmp/sar-demo/robot.log`). `python3 tools/pupper end`, restart the stack |
| Pupper stops mid-walk for no visible reason, then walks on | The camera's obstacle scans paused for more than 0.75 s (`safety.scan_stale_s`): it never takes a step it has not looked at. Nothing to do |
| T4: `HOLD`, "no camera scan of what is in front for 10 s" | Terrain agility is talking but its scans stopped (camera, or a busy Pi). `tail -n 80 /tmp/sar-demo/robot.log`. `python3 tools/pupper resume` is safe to try (with the scans still missing it stands still again and holds after 10 s); if it holds again, `end` and restart the stack |
| T4: `HOLD`, "no progress along the line for 25 s" | Not in the take (only without `seek.until_told`). Something blocks it or the legs slip: clear it, `python3 tools/pupper resume` |
| T4's `systems` line says `IMU missing` for a moment; the log shows `imu_quiet` then `imu_back` | Nothing to do. The IMU itself does not stop (the robot's recordings: a reading every 3.9 ms, never a gap over 17 ms); navigation read it late because the Pi was busy. Pupper stands still where it is and carries on by itself once it reads the IMU again (since 1 Dec; before, any second of it was `HOLD`). The run log (`data/runs/*.jsonl`) records each hold-up as `"k": "stall"` and each IMU gap over 0.25 s as `"k": "imu_gap"` |
| T4: `HOLD`, "the IMU has gone quiet for 3 s" | The IMU really stopped, or the Pi is overloaded: `tail -40 /tmp/sar-demo/robot.log`; `bash robot/legs.sh status`. If the stack is up, `python3 tools/pupper resume`; else restart the stack |
| Pupper stopped in front of something that is not the cardboard | Remove it: it walks on by itself 1 s after the lane is clear. Nothing there that you can see (the camera's mistake)? `python3 tools/pupper end`, and note what T4 said (range, width) |
| Pupper walks toward the cardboard and does not stop | **E-stop now** (Return in STOP). Then check terrain was on (`grep "terrain agility ready" /tmp/sar-demo/robot.log`) and the cardboard is at least 0.8 m wide, tall and matte |
| `found` sent by mistake | `python3 tools/pupper resume` |
| Pupper turns the wrong way at the start | `python3 tools/pupper end`, put it back, `start` again. Repeated: check the sound sign (section 3.3, clap test) |
| T4 suddenly `IDLE`, `dry run` mid-session | The navigation node restarted by itself (it respawns): motion is off again. `python3 tools/pupper motion on` before the next start |
| Pupper talks like Gemini, or `Gemini: N app(s) STILL CONNECTED` | A browser is connected to the robot server on port 8000 (a laptop tunnel): close that tab and tunnel |
| Pupper silent | Lines still appear in T4. `python3 ~/sar-pupper/personality/doctor.py`; `ls ~/sar-pupper/personality/clips/` |
| Laptop: `play_game.sh` says "cannot reach" | Wrong `$PUPPER`, another network, or the host key was never accepted: log in once by hand (section 2.1) |
| Laptop: `play_game.sh` says "ANOTHER ROBOT STACK IS STILL RUNNING" | Lay Pupper down and stop it, as printed (the demo's: T1 `bash stop.sh`), then run `play_game.sh` again |
| Laptop: `play_game.sh` says "surfer/start.sh is not on the Pupper" | Pull on the Pupper (section 2.3) |
| The game page does not open or the player did not start | Pupper: `tail /tmp/lane-hound/server.log /tmp/lane-hound/robot.log`. By hand, as RUN_COMPONENTS.md §3: `cd ~/sar-pupper/subway-surfers && bash surfer/start.sh` on the Pupper, then on the laptop re-run `play_game.sh` (it reuses the running stack and tunnel) |
| After the game, `start.sh` refuses or the demo misbehaves | The game's stack is still up: `play_game.sh $PUPPER --stop` (or on the Pupper `bash ~/sar-pupper/subway-surfers/surfer/stop.sh`), then `bash start.sh --dodge --no-view` |

---

## 8. Precautions and things to beware of

**Safety**
- **No gamepad, so no joystick e-stop.** The stop is `bash robot/relax.sh --now` in the STOP terminal, typed and unsent whenever Pupper stands; nothing else is ever typed there, and after using it you type it again. Practise it once at the start of the session. It is not instant (a few seconds); `python3 tools/pupper pause` in T2 stops the walking but leaves Pupper standing, and it too takes a moment to start (neither has been timed).
- **Motion is off when the stack starts** and stays off until `python3 tools/pupper motion on`. Turn it off again at the end of every take. If the navigation node restarts, motion is off again.
- Pupper stands up only with `stand_up.sh` (also run by `python3 tools/pupper stand` and, if Pupper is lying down, by `python3 tools/pupper dodge arm`) or the game's Start (and by `start.sh --stand`, which the take never uses). Floor clear, 1.5 m around it, nobody touching it. **Never lift a standing Pupper**: relax it first.
- During homing (every `start.sh`) the legs drive to their end stops: hold Pupper off the floor, no leg touching anything, from `HOMING:` until T1 prints `homing finished in ... s`.
- Nobody within 1.5 m of the line during a take; nothing within 1 m of it. Operator and camera behind the start mark or behind the throwers.
- The game: Pupper sidesteps and jumps. 0.5 m clear each side, nobody between Pupper and the laptop.
- **If ssh dies, there is no remote stop**: STOP, T1, T2 and T4 are all ssh sessions. Agree before the take who goes to Pupper and holds it still by its body if that happens (the Spotter; section 7.1).
- During the game the laptop's screen shows the game page, and the terminals are behind it. Keep the STOP terminal reachable (Cmd+Tab, or a corner of the screen), or keep a second STOP session with the e-stop typed on another device.

**Throwing**
- Throw **only while T4 shows `ARMED`** (or `dodge arm` printed `OK: dodging ARMED`). `REQUESTED`, `FAILED` or `NOT armed` after `dodge arm` does not mean armed. If T4 says `(cannot arm: ...)`, it is not armed YET. The request is kept, and it arms by itself as soon as the reason clears; from `dodge arm` until `dodge disarm` (once it has set off) Pupper stands still, armed or not. If you armed too early, send `python3 tools/pupper dodge disarm` now and arm again at the strips. If in doubt, do not throw.
- From at least 2 m, underhand lobs, one ball in the air at a time, 3 s apart; front and back throws high. Baskets behind the throwers.
- Arm at the 3 m strips, disarm when the throws end. `found` and `end` disarm for good. `pause` and `motion off` disarm only for as long as they last: `resume` or `motion on` arms it again if `dodge disarm` was never sent.
- Use `python3 tools/pupper dodge arm`, never `projectile-dodging/robot/watch.sh arm` during the demo: navigation re-sets the dodge node to its own arm state about once a second, so a hand-armed node is disarmed again (or the reverse).
- Dodging needs: the stack started with `--dodge`, Pupper standing, motion on, a run under way (or idle with motion on, for dodging alone), cameras calibrated for this room and light, `llm-agent` stopped. `dodge arm` stands Pupper up and allows motion itself if needed (after asking once); the rest is up to you.

**Sound**
- Any voice is a direction to the microphones. Everyone but the survivor silent during the take; no phones ringing; the operator says nothing near Pupper.
- A voice close to Pupper is louder than the survivor's: keep the team away and quiet.
- Echoes: keep the survivor about 1.5 m from walls and out of corners; do not run the line along a wall.
- The survivor calls only after Pupper has finished speaking (it does not listen while it talks), and once every 5 s.
- Pupper stops to listen after every 0.3 m step (up to 6 s, less once it hears a call), all the way to the cardboard, until `python3 tools/pupper straight`. That is the design, not a fault. There are no stops every metre and no second listen at 2 m (since the 30 Nov evening).

**Gemini and the voice**
- Gemini is off by default (it caused false "found" and language switches). Never add `--gemini`. Never open a browser tab or tunnel to the Pupper's port 8000 during a take: a Gemini app connecting there would start talking.
- The phrase detector is off: the survivor's words do not end the search. Only the operator's `found` does. Send it only when Pupper has stopped at the cardboard.

**Terrain and the course**
- **Terrain agility must be on** (it is, by default in `start.sh`). Without it nothing stops Pupper at the cardboard. Never use `--no-terrain` for a take, and never `start --anyway` with terrain missing.
- The cardboard: at least 1.2 m wide and 0.8 m tall, matte, not green, standing on its own.
- Nothing on or across the line up to the cardboard: no tape, cables, rugs, floor seams, tape measure.
- The laptop or a monitor near the course: at least 2 m from the line, screen dark or still with no green during the search (terrain could take it for the cardboard; the dodge node looks for the balls' green).
- `arrive.hard_stop` is 7.2 m, in a straight line from the start mark: Pupper stops there whatever happens (while stepping toward the voice too, since 1 Dec). On a shorter floor, lower it in `config/demo.yaml` (commit, push, pull, restart).

**Code and network**
- **After a `git pull`, restart the stack** (`bash stop.sh`, `bash start.sh ...`). The running nodes keep the old code until then.
- **Never put `pkill -f <pattern>` on an ssh command line** (`ssh pi@... 'pkill -f ...'`): it matches and kills its own ssh. Run it inside an interactive session, or in a script.
- The address changes with the network: check it at the start of each session and set `$PUPPER` in every laptop terminal. Accept the host key of a new address by hand before `play_game.sh`.
- Do not edit or commit from the laptop during the session; the laptop repo is in iCloud, which has cut files short before. The robot only ever runs what is on GitHub.
- `tools/pupper motion on`, `tools/pupper stand` and `tools/pupper dodge arm` ask before acting (answer `y`); from a script or a non-interactive ssh line they refuse unless `--yes` is added.
- `tools/pupper` runs only on the Pupper. Each call starts a small ROS node and waits for navigation, so a command takes a moment to answer (expect 1 to 3 s; untimed).

**Power**
- Battery above 16.5 V before starting (`start.sh` prints it). Time budget for one take: opening line about 4 s; about 1.5 min from `start` to the cover (77 s in a clean simulated take, including about 15 s standing for the throws); comfort line about 6 s; `play_game.sh` 1 to 2 minutes to open the game page, homing included; then the game. If T4 is still in `SEEK` after 60 s with the survivor calling, `end` and restart the take. Keep a charged spare. Changing the battery means `bash stop.sh`, swap, `bash start.sh ...` with homing again.

---

## Not verified

Checked on the laptop on 30 November: every script passes `bash -n`; the `--help` of `start.sh`, `stand_up.sh`, `relax.sh`, `legs.sh` and `play_game.sh`; the sound-navigation tests (96 passed, 1 skipped).

Checked on the laptop on 1 December: the sound-navigation suite, 127 passed, 1 skipped (15 tests in `tests/test_pupper_cli.py`), including the IMU hold-up and end-of-floor changes; 300 randomised simulated runs before and after them, the same results seed for seed.

Checked on the laptop on 30 November: the new `tools/pupper`, against the real navigation node (`robot/nav_node.py`) on a fake ROS: 14 tests in `tests/test_pupper_cli.py`; the whole sound-navigation suite, 123 passed. Then an independent check of every command on this page against the code (about 150), whose findings are fixed here: among them, a command sent while T4's `watch` was open could say "sent" with navigation dead (now `NOT SENT`), and on a Mac `tools/pupper relax` ran the robot script locally (now refused). The checks made on 30 November against the Mission Control simulator no longer apply: Mission Control is archived.

Not checked:

- Anything on the robot: nothing in the commits up to `e4f8436` had run there when this was written (they are on GitHub; the Pupper still has to pull them). Nor has the 30 November change (committed and pushed on 30 November, not yet pulled on the Pupper).
- The new `tools/pupper` on the Pupper, in particular: how long each command takes (each call starts a ROS node and waits for DDS discovery; expect 1 to 3 s per command on the Pi, never timed); and whether it sets up ROS by itself (sourcing `robot/env.sh`) in a plain ssh session.
- `tools/pupper stand`, `relax`, `game start|stop`, and the stand-up step inside `dodge arm` (they run the scripts in `robot/`; robot only).
- `ping -c 1 pupper6.local` on the venue network; the robot's screen showing its address.
- pytest on the Pupper; espeak-ng on the Pupper; whether `llm-agent` starts at boot.
- How long `relax.sh --now` takes to act.
- `check_setup.py` against the demo's stack (rather than dodging's own).
- The subway-surfers player on the real Pupper (it had only run against a pretend robot by 29 November).
- Where the power switch is.
