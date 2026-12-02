# Sound navigation on the Pupper: deploy, start, stand up, search, stop

Sound navigation is the search: Pupper hears a cry for help through the DJI microphones on its back, turns to it, walks towards it, listens again on the way, and stops when the operator says the survivor is found. This page is how to put it on the Pupper and run it from a terminal. How the mission works and the full demo script are in [`README.md`](README.md) and [`../DEMO_DAY.md`](../DEMO_DAY.md); the take, terminal by terminal, is [`../stripped-run.md`](../stripped-run.md). Mission Control (the page on port 8078) was archived on 30 Nov: [`archive/mission-control/`](archive/mission-control/README.md).

All commands run **on the Pupper**, from `~/sar-pupper/sound-navigation`, unless a line says **on the laptop**. Log in with:

```bash
ssh -i ~/.ssh/id_ed25519_pupper -o IdentitiesOnly=yes pi@<pupper-address>      # on the laptop
```

The address changes with the network (10.16.140.135 on 29 November). On the Pupper, `hostname -I` shows it.

**Safety, throughout.** There is **no gamepad** (all four USB sockets are taken), so there is no joystick e-stop. Instead:

- Keep a terminal on the Pupper open with `bash robot/relax.sh --now` typed and ready. It switches every leg controller off at once and Pupper settles onto the floor. `bash stop.sh` stops everything.
- **Motion is off when the stack starts.** Navigation publishes no velocity until `python3 tools/pupper motion on`.
- Pupper only stands up when you run `robot/stand_up.sh` (or `start.sh --stand`, `python3 tools/pupper stand`, or `python3 tools/pupper dodge arm`, which stands it up if needed). Floor clear, someone beside it, 1.5 m clear around it.

## What starts

`bash start.sh` runs `robot/start_demo.sh` with these choices:

| Part | Default | Flag |
|---|---|---|
| Robot stack: motors, IMU, camera, the velocity mux; **the walking controller `gemini_walk` loaded but not active** (Pupper lies still) | on | |
| Sound module: `robot/sound_node.py` running the partner's `sound-localization/localize_angle.py` (unchanged but for the voice-band limit in `audio_utils.py`, 1 Dec) on the DJI receiver; publishes `/sound/bearing` and `/sound/status` | on | `--no-sound` |
| Navigation: `robot/nav_node.py`, the mission | on, **motion off** | `--motion` (may walk as soon as a search starts) |
| Pupper's scripted voice: the robot server on port 8000, the mission feed, the event bridge; call-outs from clips or espeak-ng | on | `--no-voice` (silent) |
| Gemini Live on Pupper's screen (the kiosk) | **off** | `--gemini` |
| Terrain agility: Pupper **stops** for anything tall in front, the cardboard included. Without it nothing stops Pupper at the cardboard | **on** | `--no-terrain` (tests only) |
| Dodge node (needs the USB cameras) and Pupper Dodging View | off | `--dodge` |
| Phrase detector ("You found me, Pupper!") | off: the operator ends the search with `found` | `--keyword` |
| Stand up at the end | off | `--stand` |
| Subway-surfers player offered in comfort | on | `--no-game` |

`bash start.sh --help` lists them. Logs are in `/tmp/sar-demo/` (`robot.log` is the stack). Mission Control is archived and no longer started: `--mission-control` and `--no-mission-control` are accepted and ignored.

## Before you start

- **The DJI Mic 3 receiver** is plugged into one of the Pupper's four USB-A sockets, in **Q (Quadraphonic)** mode, and the four transmitters are on, fixed at the corners of the 120 mm × 234 mm rectangle on Pupper's back (TX1 front-left, TX2 front-right, TX3 back-left, TX4 back-right). `arecord -l` lists it as a "Wireless Mic Rx" or DJI card; `start.sh` checks this first and says so. The other sockets hold the rest of Pupper's USB devices (the dodging cameras among them), which is why there is no socket for the gamepad.
- **Battery** charged (`start.sh` prints the voltage; under 16.5 V the motors cannot keep up, homing stops short, and Pupper may not stand).
- **Homing.** The moment the stack starts, every leg joint drives to its end stop to find its zero. **Hold Pupper off the floor by its body, or put it on its stand, so no leg touches anything, until the legs stop moving (about 10 s).** A leg held back during homing is why Pupper stands unevenly or cannot stand at all. `start.sh` prints the homing times afterwards and points out a leg pair that looks uneven.
- `~/gemini_pupper` is on the Pupper (it provides `gemini_walk` and the robot server). Without it, stand up with `PUPPER_WALKER=neural_controller_default bash robot/stand_up.sh`.
- If `start.sh` says the `llm-agent` service is running, stop it (`sudo systemctl stop llm-agent`): it takes processor time and the camera pictures.

## Deploying: get the code onto the Pupper

The Pupper runs whatever its clone at `~/sar-pupper` holds. Push from the laptop, then pull there.

### The first pull after the rename (once)

The folder was renamed from `path-navigation` to `sound-navigation`; `path-navigation` is now a link to it. On the Pupper `~/sar-pupper/path-navigation` is still a real folder, and it holds files git does not track: `data/` (every run's log), `models/` (the phrase detector's model) and Python caches. To turn the folder into a link, git must empty it, and:

- if any **untracked** file is in it, `git pull` stops with "Updating the following directories would lose untracked files in them: path-navigation";
- if there are only **ignored** files (`data/`, `models/`, caches), git **deletes them without asking** (tried on a copy, 30 November).

So move them out first, pull, then move them back. On the Pupper:

```bash
cd ~/sar-pupper
bash path-navigation/robot/stop_demo.sh            # nothing may run from the old folder while it is replaced
git status --short                                 # must show no " M" (changed tracked files): see below if it does
git status --short --ignored --untracked-files=all path-navigation    # what will be moved (?? and !! lines)

KEEP=~/sar-pupper-before-rename; mkdir -p "$KEEP"
git status --porcelain --ignored --untracked-files=all path-navigation \
  | awk '$1=="??" || $1=="!!" {print $2}' \
  | while read -r f; do mkdir -p "$KEEP/$(dirname "$f")" && mv "$f" "$KEEP/$f"; done
git status --short --ignored --untracked-files=all path-navigation    # must print nothing now

git pull --ff-only
ls -l path-navigation                              # path-navigation -> sound-navigation

cp -an "$KEEP/path-navigation/." sound-navigation/  # data/, models/ ... back, never over a file the pull brought
ls sound-navigation/data sound-navigation/models   # the run logs and the model are there
```

Keep `~/sar-pupper-before-rename` until a run has worked, then `rm -rf ~/sar-pupper-before-rename`.

- **If `git status --short` shows changed tracked files** (` M`), keep them first: `git diff > ~/robot-changes.patch && git stash`, do the steps above, then `git stash pop` (git follows the rename) and check `git diff`.
- **If `git pull --ff-only` refuses** ("Not possible to fast-forward"), the Pupper has commits of its own: `git log --oneline origin/main..HEAD` shows them. Push them from the Pupper, or tell the team, before going on; do not reset them away.
- Every old command still works through the link (`~/sar-pupper/path-navigation/robot/start_demo.sh`), so notes and scripts written before the rename keep working.

### Every pull after that

```bash
cd ~/sar-pupper && git pull --ff-only
```

Running nodes keep the old code until `bash stop.sh` and `bash start.sh` again.

## Starting

```bash
cd ~/sar-pupper/sound-navigation
bash start.sh                     # everything listed above with its default; Pupper stays lying down
```

It takes one to four minutes (the controllers load slowly). It ends with the walking controller's state, in plain words, for example:

```
walking controller gemini_walk: loaded and ready, NOT active (Pupper is lying down, motors relaxed). Stand up: bash .../stand_up.sh
```

`ACTIVE` means Pupper is standing; `NOT LOADED` or `NO CONTROLLER MANAGER` means it cannot stand yet (see Troubleshooting). Start-up loads `gemini_walk` itself if the launch's own loader gave up on it.

Common variants:

```bash
bash start.sh --stand                     # and stand up at the end
bash start.sh --dodge                     # dodging too (the full demo)
bash start.sh --gemini                    # Gemini Live on Pupper's screen
bash start.sh --no-voice                  # completely silent
```

## Standing up and lying down

```bash
bash robot/stand_up.sh            # PUPPER STANDS UP
bash robot/relax.sh               # the legs go limp; Pupper settles onto the floor
bash robot/relax.sh --now         # the same, straight away (skips the robot server's queue)
bash robot/legs.sh status         # one line: is the walking controller loaded, is it active
```

`python3 tools/pupper stand` and `relax` run these same scripts. They work in this order:

1. If the subway-surfers player holds the legs, it is asked to stop and let go (`POST /stop`, `POST /lie_down` on port 8770).
2. If the lab's robot server answers on port 8000 (the voice is on): `POST /walking/activate` (or `/walking/deactivate`), exactly the button's request.
3. If it does not answer (`--no-voice`), or the controller has not changed 12 s later (5 s for relax), the same switch goes straight to the controller manager (`robot/legs.sh`): `gemini_walk` on and every other leg controller off in one strict switch, after checking Pupper is level (under 20°) and still (under 0.5 rad/s for 1 s). A refusal for safety is never bypassed.

Each prints which route it used and ends with `stand up: OK ...` or `stand up: FAILED ...` (exit code 0 only when `gemini_walk` is active). `stand_up.sh --again` stands Pupper up although `gemini_walk` already counts as active: after a fall the controller latches its e-stop and Pupper lies limp while it still says "active". `--direct` skips the robot server.

## Checking the sound module

Motion off. In a second terminal on the Pupper:

```bash
cd ~/sar-pupper/sound-navigation && source robot/env.sh
ros2 topic echo /sound/status        # once a second; "alive": true = the partner's script runs with the receiver open
ros2 topic echo /sound/bearing       # one message per sound it locates
```

Clap once 1 m in front of Pupper, then once 1 m to its left. Each clap gives a message such as `{"bearing": 1.8, "confidence": 1.0, "check": "ok", ...}`. **`bearing` is in degrees, 0 = nose, positive to the RIGHT** (the partner's convention), so the clap on the left reads near −90. `check` other than `ok` means the four delays disagree and navigation will not use that bearing. In `/tmp/sar-demo/robot.log` look for "starting the sound module" and "Selected [n] pulse with 32 input channel(s)". Nothing at all: see Troubleshooting. More checks: README "Wiring in the sound module" and `SOUND_INTEGRATION.md`.

## Running a search from the terminal

`tools/pupper` runs **on the Pupper** and talks to ROS directly: it reads `/nav/telemetry` and sends commands on `/nav/command`. It sources `robot/env.sh` by itself; on the laptop it only says how to log in and run it here. The take, terminal by terminal, is [`../stripped-run.md`](../stripped-run.md).

```bash
cd ~/sar-pupper/sound-navigation
python3 tools/pupper watch        # live view; leave it running in its own terminal
python3 tools/pupper start        # start --anyway if a part is off on purpose
```

| Command | Does |
|---|---|
| `python3 tools/pupper` | One look: state, cue, Pupper's last line, sound, terrain, dodge, what is missing |
| `python3 tools/pupper watch` · `log` | Live view · the log only |
| `python3 tools/pupper motion on` · `motion off` | Allow navigation to walk (asks first; someone beside Pupper) · the dry run |
| `python3 tools/pupper start` · `start --anyway` | Start the search. Plain `start` refuses while a part listed in `safety.require` (IMU, walking controller, sound, terrain) is missing; `start --anyway` starts without the missing ones, but never without the IMU. The dodge node is optional |
| `python3 tools/pupper pause` · `resume` · `end` | Pause, carry on, end the run |
| `python3 tools/pupper found` | **The survivor is found:** the search ends and Pupper goes to comfort. `phrase` is the same command |
| `python3 tools/pupper bearing 30` | Stand in for the sound module: a cry 30° to the **left** (navigation's convention; the robot log's raw bearings are positive to the right) |
| `python3 tools/pupper dodge arm` · `dodge disarm` | Dodging on: checks the dodge node runs, stands Pupper up and turns motion on if needed (asks first), arms, and checks it says ARMED within 6 s · dodging off |
| `python3 tools/pupper goto <stage>` | Start the run from a stage (`approach`, `second-call`, `gauntlet`, `cover`, `comfort`) |
| `python3 tools/pupper stand` · `relax` | `robot/stand_up.sh` · `robot/relax.sh` (`stand` asks first) |
| `python3 tools/pupper game start` · `game stop` | Comfort only: subway surfers on the Pupper (`robot/start_game.sh`) |
| `python3 tools/pupper --help` | Everything else; `--yes` skips the questions |

A search, motion on: `bash robot/stand_up.sh`, `python3 tools/pupper motion on`, `python3 tools/pupper start`, the survivor calls "Help!", Pupper turns and walks; when it reaches them, `python3 tools/pupper found`. Then `python3 tools/pupper end`, `bash robot/relax.sh`.

## Subway surfers from the laptop

In comfort, the player can be started from the laptop with one command (**on the laptop**, in the repo):

```bash
sound-navigation/tools/play_game.sh <pupper-address>                    # start the player, tunnel, open the page
sound-navigation/tools/play_game.sh <pupper-address> -- --game real     # arguments after -- go to the player
sound-navigation/tools/play_game.sh <pupper-address> --stop             # stop the player (Pupper lies down)
```

It runs `robot/start_game.sh` on the Pupper over ssh (through the `path-navigation` link, so it works before and after the rename is pulled), opens `ssh -N -L 8770:localhost:8770` in the background (or reuses one that already works; if macOS holds port 8770 it uses another), waits for the player, and opens `http://localhost:8770` in the browser. The page uses the laptop's webcam, which browsers only allow on `localhost`. **Pressing Start on the page stands Pupper up and it moves**: 0.5 m clear each side. Ctrl+C closes the tunnel; the player keeps running until `--stop`. The robot stack must already be running.

## Stopping

```bash
bash stop.sh
```

It relaxes the legs first, then stops the subway-surfers player, navigation, an old Mission Control if one still runs, the voice, the robot stack and any Gemini kiosk, and lists anything still running.

## Troubleshooting

| What you see | Why, and what to do |
|---|---|
| `git pull` says "would lose untracked files in them: path-navigation" | The first pull after the rename: do the steps under "The first pull after the rename" |
| `walking controller gemini_walk: NOT LOADED` at the end of start-up | Its loader gave up (the Pi is busy while every node starts). `bash robot/legs.sh load`; `grep spawn_controllers /tmp/sar-demo/robot.log` shows what failed |
| `NO CONTROLLER MANAGER` | The robot stack is not running or has crashed: `tail -40 /tmp/sar-demo/robot.log`, then `bash stop.sh` and `bash start.sh` |
| `stand up: REFUSED ... tilted` or `... moving` | Pupper is on its side, or someone is holding it. Put it on the floor, let go, run it again |
| `stand_up.sh` says OK but Pupper does not get up, or one leg sits wrong | Battery or homing: `python3 ../projectile-dodging/robot/homing_report.py --log /tmp/sar-demo/robot.log`. Change the battery, or home again (`bash stop.sh`, `bash start.sh` with the legs held off the floor) |
| Pupper lies limp although `legs.sh status` says ACTIVE | It fell and the controller latched its e-stop: `bash robot/stand_up.sh --again` |
| `start.sh` says NO DJI RECEIVER | Plug it in (Q mode), check `arecord -l`, then `bash stop.sh` and `bash start.sh` |
| `/sound/status` has `"alive": false` | The partner's script is not running or found no four-channel device: its last line is in the status and in `robot.log` ("SOUND MODULE PROBLEM") |
| Claps give no `/sound/bearing` | Too quiet for `dji.threshold` (0.01 RMS) in `config/demo.yaml`, or the room is loud enough that the script never re-arms: see `SOUND_INTEGRATION.md` point 4 |
| `tools/pupper` says it runs on the Pupper | It was run on the laptop: ssh to the Pupper, `cd ~/sar-pupper/sound-navigation`, `python3 tools/pupper ...` |
| `tools/pupper` says "--url is gone" | An old command from before the 30 Nov change: drop `--url ...` and run it on the Pupper |
| `start` does nothing; `tools/pupper watch` says "preflight failed" | A required part is off on purpose: `tools/pupper start --anyway` |
| Pupper talks like Gemini although `--gemini` was not given | Start-up prints `Gemini: N app(s) STILL CONNECTED`: a browser on port 8000 (a laptop tunnel). Close that tab |
| `play_game.sh` says the robot stack is not running | Start it on the Pupper first (`bash start.sh`) |

## What has and has not been verified (30 November)

- Written and checked on the laptop only: every script passes `bash -n`; `robot/legs.sh`'s logic was run against a stand-in controller manager and IMU (stand, relax, refusals, a missing controller); `play_game.sh` was run against a stand-in ssh; the rename steps were tried on a copy of a repository with the same layout. **None of it has run on the Pupper**: it could not be reached over the network that day.
- `stand_up.sh`'s route through port 8000 is the request Mission Control's **Stand up** button sent (archived 30 Nov); the direct route uses the controller manager's `list_controllers` and `switch_controller` services, the same ones the lab's server uses.
