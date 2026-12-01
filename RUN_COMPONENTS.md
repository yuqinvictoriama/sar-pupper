# Running each component on its own

How to run **sound navigation**, **projectile dodging** and **Lane Hound** (the game) independently. For the whole demo together, see `stripped-run.md`.

Each component has its own start script, and **each one starts its own robot stack**. Run only one at a time, and stop whatever is already running first.

Written on 30 November 2026 from the scripts and runbooks in the repo (`stripped-run.md`, `projectile-dodging/DEPLOY.md`, `subway-surfers/README.md`). None of it has been run on the Pupper in this form.

## Common setup (every component)

Run this on the laptop in each new terminal (the Pupper's address changes between networks; use the one for the day):

```bash
export PUPPER=10.16.140.135
```

```bash
ssh -i ~/.ssh/id_ed25519_pupper -o IdentitiesOnly=yes pi@$PUPPER
```

On the Pupper, get the latest code and make sure nothing else is running:

```bash
cd ~/sar-pupper && git pull
```

```bash
bash ~/sar-pupper/sound-navigation/stop.sh; bash ~/sar-pupper/projectile-dodging/robot/stop.sh; bash ~/sar-pupper/subway-surfers/surfer/stop.sh
```

Whenever a start script prints `HOMING:`, hold Pupper off the floor by its body until homing finishes.

## 1) Sound navigation (without dodging or the game)

Before starting, plug the DJI receiver into the Pupper in Q mode and switch the four transmitters on. All commands run on the Pupper from `~/sar-pupper/sound-navigation`.

1. Start it in T1. Without `--dodge` there is no dodge node, and `--no-game` means comfort won't offer the game:
   ```bash
   bash start.sh --no-game
   ```
2. Open the live view in T4:
   ```bash
   python3 tools/pupper watch
   ```
3. Type the e-stop in its own terminal **without pressing Return** (press Return only to stop Pupper):
   ```bash
   bash robot/relax.sh --now
   ```
4. Stand Pupper up in T1:
   ```bash
   bash robot/stand_up.sh
   ```
5. Run the mission in T2, one command at a time, in this order:
   - `python3 tools/pupper motion on` (it asks you to confirm; answer `y`)
   - `python3 tools/pupper start`
   - `python3 tools/pupper found` (once Pupper stops at the cardboard)
   - `python3 tools/pupper end`
   - `python3 tools/pupper motion off`
6. Shut down in T1:
   ```bash
   bash robot/relax.sh
   ```
   ```bash
   bash stop.sh
   ```
   It prints `[stop] 1/6` to `6/6` (about 10 to 40 s) and ends with `all stopped` (exit 0), or lists what is still running (exit 1): then run it again.

To test without the microphones, add `--no-sound` to the start command and send bearings by hand, for example `python3 tools/pupper bearing 30`. Logs are in `/tmp/sar-demo/`.

## 2) Projectile dodging (by itself)

All commands run on the Pupper from `~/sar-pupper/projectile-dodging`. It starts in dry run: it reports hits but never moves.

1. Start it:
   ```bash
   bash robot/start.sh
   ```
2. In every new terminal, set up the environment first:
   ```bash
   source robot/env.sh
   ```
3. Check that every line says OK:
   ```bash
   python3 tools/check_setup.py
   ```
4. Watch the state and camera rates:
   ```bash
   bash robot/watch.sh
   ```
5. Stand up (**Pupper stands up**):
   ```bash
   bash robot/walk.sh
   ```
6. Arm it, so that a predicted hit now moves Pupper (`bash robot/watch.sh disarm` goes back to dry run):
   ```bash
   bash robot/watch.sh arm
   ```
7. Finish:
   ```bash
   bash robot/walk.sh relax
   ```
   ```bash
   bash robot/stop.sh
   ```

The recorded throws are at `http://$PUPPER:8077` (Pupper Dodging View). If the lighting has changed since the last calibration, redo step C of `projectile-dodging/DEPLOY.md` first. Logs are in `/tmp/sar-dodge/`.

## 3) Lane Hound (the game, by itself)

1. On the Pupper, start the game. It brings up its own robot stack and the player on port 8770:
   ```bash
   cd ~/sar-pupper/subway-surfers && bash surfer/start.sh
   ```
2. On the laptop, open the tunnel:
   ```bash
   ssh -i ~/.ssh/id_ed25519_pupper -o IdentitiesOnly=yes -N -L 8770:localhost:8770 pi@$PUPPER
   ```
3. Open `http://localhost:8770` and press **Start**. Pupper stands up and plays, so leave 0.5 m clear on each side.
4. Stop it on the Pupper:
   - `bash surfer/stop.sh --player` stops only the game.
   - `bash surfer/stop.sh` stops the game and the robot stack, and lays Pupper down.

`sound-navigation/tools/play_game.sh $PUPPER` does steps 1 to 3 in one command from the laptop: it runs `surfer/start.sh` on the Pupper (asking you to hold Pupper for homing if the stack has to start), opens the tunnel and the page; `play_game.sh $PUPPER --stop` runs `surfer/stop.sh`. It refuses while another robot stack (the demo's, the dodging one) runs on the Pupper. If macOS is holding port 8770, use another laptop port, for example `-L 8772:localhost:8770`. Logs are in `/tmp/lane-hound/`.

## Not tested on the robot

- The 30 November sound-navigation changes had not been pulled onto the Pupper when this was written. Until they are, the sound-navigation commands above won't exist there.
- Running Lane Hound standalone from `~/sar-pupper/subway-surfers` comes from the game's original README, which assumed its own clone (`~/pupper-sar`). The team reports `surfer/start.sh` works on the Pupper (1 Dec); the old `play_game.sh`, which ran the player on top of the sound-navigation stack, did not, so `play_game.sh` now runs `surfer/start.sh`. The new `play_game.sh` has not run on the robot yet.
