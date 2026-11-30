#!/bin/bash
# Play subway surfers against Pupper, from the LAPTOP (macOS). One command:
#
#   sound-navigation/tools/play_game.sh 10.16.140.135          start the player on the Pupper, open the tunnel,
#                                                               open the page; Ctrl+C closes the tunnel
#   sound-navigation/tools/play_game.sh 10.16.140.135 -- --game real   arguments after -- go to the player
#   sound-navigation/tools/play_game.sh 10.16.140.135 --stop   stop the player on the Pupper (it lets go of the legs:
#                                                               Pupper lies down) and close the laptop's tunnels to it
#   PUPPER_ADDR=10.16.140.135 sound-navigation/tools/play_game.sh   the address from the environment
#   --port 8772     open the tunnel on another laptop port (macOS sometimes holds 8770 itself; picked automatically)
#
# What happens:
#   1. ssh runs  bash ~/sar-pupper/path-navigation/robot/start_game.sh  on the Pupper (path-navigation is the old name
#      of sound-navigation and stays as a link to it, so this works before and after the rename is pulled). It starts
#      surfer/server.py on the Pupper's port 8770, bound to 127.0.0.1 there, on the demo's robot stack, which must
#      already be running (sound-navigation/start.sh). Nothing moves yet.
#   2. ssh -N -L 8770:localhost:8770 in the background (an existing tunnel that already answers is reused).
#   3. Waits for http://localhost:8770/status, then opens http://localhost:8770 in the browser. The page uses the
#      laptop's webcam for you; browsers only allow the camera on a secure page, and localhost counts as one.
#   4. Press Start on the page: Pupper stands up and plays (its sar_walk controller takes the legs).
#      PUPPER STANDS UP AND MOVES. 0.5 m clear on each side; relax.sh on the Pupper lets it down.
#   5. Ctrl+C here closes the tunnel. The player keeps running on the Pupper until --stop (or stop.sh there).
set -uo pipefail
KEY=${PUPPER_SSH_KEY:-$HOME/.ssh/id_ed25519_pupper}
REMOTE_DIR='~/sar-pupper/path-navigation/robot'          # the link: works before and after the rename is pulled
REMOTE_PORT=8770
ADDR=${PUPPER_ADDR:-}; STOP=false; PORT=""; PLAYER_ARGS=""
usage() { sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'; }
while [ $# -gt 0 ]; do
  case "$1" in
    --stop) STOP=true ;;
    --port) shift; PORT=${1:-}; case "$PORT" in ''|*[!0-9]*) echo "--port needs a number"; exit 2 ;; esac ;;
    -h|--help) usage; exit 0 ;;
    --) shift; for a in "$@"; do PLAYER_ARGS="$PLAYER_ARGS $(printf %q "$a")"; done; break ;;
    -*) echo "unknown option $1 (--stop, --port N, --help)"; exit 2 ;;
    *) ADDR=$1 ;;
  esac
  shift
done
if [ -z "$ADDR" ]; then
  echo "Which Pupper? Give its address:  $0 <pupper-address>   (or export PUPPER_ADDR=...)"; exit 2
fi
case "$ADDR" in *@*) TARGET=$ADDR ;; *) TARGET=pi@$ADDR ;; esac
SSH_OPTS=(-i "$KEY" -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=8)
[ -f "$KEY" ] || echo "note: no key at $KEY (set PUPPER_SSH_KEY); ssh may refuse the login"

player_answers() { curl -s -m 2 "http://localhost:$1/status" 2>/dev/null | grep -q '"state"'; }   # the player, not any server
our_tunnels() { pgrep -f "ssh.*-L [0-9]*:localhost:$REMOTE_PORT.*$TARGET" 2>/dev/null; }

if [ $STOP = true ]; then
  echo "stopping the player on $TARGET ($REMOTE_DIR/stop_game.sh)"
  RC=0
  ssh "${SSH_OPTS[@]}" "$TARGET" "bash $REMOTE_DIR/stop_game.sh" || { echo "could not reach $TARGET over ssh"; RC=1; }
  PIDS=$(our_tunnels)
  if [ -n "$PIDS" ]; then
    # shellcheck disable=SC2086
    kill $PIDS 2>/dev/null && echo "closed the laptop's tunnel(s) to the player (pid $(echo $PIDS))"
  fi
  exit $RC
fi

# 1. The player on the Pupper.
echo "[1/4] starting the player on $TARGET"
if ! ssh "${SSH_OPTS[@]}" "$TARGET" true 2>/dev/null; then
  echo "      cannot reach $TARGET over ssh (wrong address, or not on the same network). Its address: on the Pupper's"
  echo "      screen, or  hostname -I  there."; exit 1
fi
if ! ssh "${SSH_OPTS[@]}" "$TARGET" "pgrep -f '[r]os2_control_node' >/dev/null"; then
  echo "      the robot stack is not running on the Pupper: start it first there:"
  echo "        bash ~/sar-pupper/sound-navigation/start.sh      (before the rename is pulled: ~/sar-pupper/path-navigation/robot/start_demo.sh)"
  exit 1
fi
if ! ssh "${SSH_OPTS[@]}" "$TARGET" "test -f $REMOTE_DIR/start_game.sh"; then
  echo "      $REMOTE_DIR/start_game.sh is not on the Pupper: git pull there first (sound-navigation/DEPLOY.md)"; exit 1
fi
ssh "${SSH_OPTS[@]}" "$TARGET" "bash $REMOTE_DIR/start_game.sh$PLAYER_ARGS" 2>&1 | sed 's/^/      /'
if [ "${PIPESTATUS[0]}" != 0 ]; then echo "      the player did not start (above; on the Pupper: /tmp/lane-hound/server.log)"; exit 1; fi

# 2. The tunnel.
TUNNEL=""
cleanup() {
  if [ -n "$TUNNEL" ] && kill -0 "$TUNNEL" 2>/dev/null; then
    kill "$TUNNEL" 2>/dev/null; echo; echo "tunnel closed. The player still runs on the Pupper:  $0 $ADDR --stop  stops it."
  fi
}
trap cleanup EXIT
trap 'exit 0' INT TERM
if [ -z "$PORT" ]; then
  PORT=$REMOTE_PORT
  # Reuse a tunnel that already answers; else find a free laptop port (macOS's sharingd can hold 8770).
  if ! player_answers $PORT; then
    while lsof -nP -iTCP:"$PORT" -sTCP:LISTEN >/dev/null 2>&1; do PORT=$((PORT + 2)); done
    [ $PORT != $REMOTE_PORT ] && echo "      laptop port $REMOTE_PORT is taken by something else: using $PORT"
  fi
fi
if player_answers "$PORT"; then
  echo "[2/4] a tunnel on localhost:$PORT already reaches the player: reusing it (this script will not close it)"
else
  echo "[2/4] tunnel: ssh -N -L $PORT:localhost:$REMOTE_PORT $TARGET"
  ssh "${SSH_OPTS[@]}" -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -N -L "$PORT:localhost:$REMOTE_PORT" "$TARGET" &
  TUNNEL=$!
fi

# 3. Wait for the page.
echo "[3/4] waiting for http://localhost:$PORT/status"
for _ in $(seq 1 20); do player_answers "$PORT" && break; sleep 1; done
if ! player_answers "$PORT"; then
  echo "      the player does not answer through the tunnel. On the Pupper: tail /tmp/lane-hound/server.log"; exit 1
fi

# 4. The page.
echo "[4/4] opening http://localhost:$PORT  (allow the camera; press Start to play: PUPPER STANDS UP AND MOVES)"
open "http://localhost:$PORT" 2>/dev/null || echo "      open http://localhost:$PORT in a browser"
if [ -n "$TUNNEL" ]; then
  echo "      Ctrl+C closes the tunnel. Stop the player:  $0 $ADDR --stop"
  wait "$TUNNEL"
  echo "the tunnel ended by itself (the Pupper went away?)"; TUNNEL=""
fi
