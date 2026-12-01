#!/bin/bash
# Stop everything robot/start_demo.sh (and start.sh) started. The motors relax first: Pupper settles onto the floor.
# Prints each step as it goes, then a final check of every process the demo can start: exit 0 only when none is left.
#
#   bash robot/stop_demo.sh            (bash stop.sh runs this)
#
# The order matters (rewritten 30 Nov evening; before, the stop often left pieces running):
#   1. the subway-surfers player lets go of the legs;
#   2. the legs relax (robot/relax.sh --now, at most 25 s), while the controller manager is still there to ask;
#   3. the launches get SIGINT and are given 20 s to stop their own nodes. Navigation and the sound node are
#      launched with respawn=True, so killing them one by one while the launch runs only restarts them; and until
#      30 Nov the lab's Gemini stop (through personality/stop.sh) ran first and kill -9'd ros2_control_node, so the
#      wait for the launch ended at once and the launch was kill -9'd before it had stopped its children;
#   4. everything outside the launches: the sound script (localize_angle.py, which holds the receiver), Pupper's
#      voice (personality/run.py server, the event bridge), the lab's robot server, the Gemini kiosk, the game,
#      Dodging View, the old Mission Control, the sound-nav side demo;
#   5. kill -9 for whatever is still there, and the robot stack's own binaries;
#   6. the final check; then the robot's own screen app (pupper-gui) back on, as the lab's stop does.
HERE=$(cd "$(dirname "$0")" && pwd)
case "${1:-}" in
  "") ;;
  -h|--help) sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) echo "stop_demo.sh takes no options: nothing stopped"; exit 2 ;;
esac
# These scripts stop processes by name: on a laptop they would kill the laptop's own copies. They belong on the Pupper.
if [ "$(uname -s)" = "Darwin" ]; then echo "$(basename "$0") runs on the Pupper, not on this Mac: ssh to the Pupper first"; exit 2; fi

# Everything the demo can leave running, as extended regular expressions over the command line.
LAUNCHES='demo\.launch\.py|sar_dodge\.launch\.py|gemini_pupper\.launch\.py'
OUTSIDE='localize_angle\.py|personality/(run|event_bridge|mission_feed)\.py|robot/(server|kiosk)\.py|gemini-pupper-kiosk|surfer/server\.py|tools/dodging_view\.py|mission_control\.py|sound-nav-demo/listen_step\.py|follow_service\.py'
NODES='robot/(nav_node|sound_node|keyword_node|terrain_node|dodge_node|fast_mux|estop_guard|spawn_controllers)\.py'
STACK='/opt/ros/jazzy/lib/|/home/pi/pupperv3-monorepo/ros2_ws/install/|multiprocessing\.(spawn|resource_tracker) import'
EVERYTHING="$LAUNCHES|$OUTSIDE|$NODES|$STACK"

say() { echo "[stop] $*"; }
# The pids whose command line matches $1. Never this script or its parent (the ssh session or terminal that ran
# it). The pattern goes to awk through the environment, so no command line ever contains it (awk's own included).
pids_of() {
  ps -eo pid=,args= | SAR_RE="$1" SAR_ME="$$" SAR_PARENT="$PPID" awk '
    { pid = $1; line = $0; sub(/^ *[0-9]+ +/, "", line) }
    pid == ENVIRON["SAR_ME"] || pid == ENVIRON["SAR_PARENT"] { next }
    line ~ ENVIRON["SAR_RE"] { print pid }'
}
list_of() {
  local p; for p in $(pids_of "$1"); do ps -o pid=,args= -p "$p" 2>/dev/null | cut -c1-110; done
}
signal_all() {  # signal_all SIGNAL REGEX
  local pids; pids=$(pids_of "$2"); [ -n "$pids" ] && kill -s "$1" $pids 2>/dev/null; return 0
}
wait_gone() {  # wait_gone REGEX SECONDS WHAT: 0 once nothing matches
  local i
  for i in $(seq 1 "$2"); do
    [ -z "$(pids_of "$1")" ] && return 0
    [ $((i % 5)) = 0 ] && say "   still waiting for $3 ($i s)"
    sleep 1
  done
  [ -z "$(pids_of "$1")" ]
}

# 1. The subway-surfers player: it lets go of the legs if its controller holds them.
say "1/6 the subway-surfers player"
bash "$HERE/stop_game.sh" 2>&1 | sed 's/^/       /'

# 2. The legs relax while the controller manager can still be asked.
if [ -n "$(pids_of 'ros2_control_node')" ]; then
  say "2/6 relaxing the legs (robot/relax.sh --now)"
  timeout 25 bash "$HERE/relax.sh" --now 2>&1 | sed 's/^/       /'
  [ "${PIPESTATUS[0]}" = 124 ] && say "   relax took more than 25 s: going on (stopping the stack makes the motors go limp)"
else
  say "2/6 no robot stack running: nothing to relax"
fi

# 3. The launches, which stop their own nodes (and stop respawning them).
if [ -n "$(pids_of "$LAUNCHES")" ]; then
  say "3/6 stopping the launch (SIGINT; up to 20 s)"
  signal_all INT "sound-nav-demo/listen_step\.py|mission_control\.py"     # nothing else asks for motion meanwhile
  signal_all INT "$LAUNCHES"
  if wait_gone "$LAUNCHES|ros2_control_node|$NODES" 20 "the launch and its nodes"; then
    say "   the launch has stopped"
  else
    say "   not all gone after 20 s: they get kill -9 in step 5"
  fi
else
  say "3/6 no launch running"
fi

# 4. Everything outside the launches. The lab's robot server is asked to relax first, as its own stop does.
say "4/6 the voice, the robot server, the kiosk, the sound script, the game, the views"
curl -s -m 2 -X POST localhost:8000/stop/immediate >/dev/null 2>&1
signal_all TERM "$OUTSIDE"
PORT_PIDS=$(ss -ltnpH "sport = :8000" 2>/dev/null | grep -o "pid=[0-9]*" | cut -d= -f2 | sort -u)
[ -n "$PORT_PIDS" ] && kill $PORT_PIDS 2>/dev/null
wait_gone "$OUTSIDE" 5 "the voice and the rest" >/dev/null

# 5. Whatever is left, and the robot stack's own binaries (ros2_control_node, the camera, the joystick, ...).
LEFT=$(pids_of "$EVERYTHING")
if [ -n "$LEFT" ]; then
  say "5/6 kill -9 for what is still there:"
  list_of "$EVERYTHING" | sed 's/^/       /'
  signal_all KILL "$EVERYTHING"
  sleep 1
else
  say "5/6 nothing left to kill"
fi

# 6. The final check.
LEFT=$(list_of "$EVERYTHING")
PORT=$(curl -s -m 2 -o /dev/null -w '%{http_code}' localhost:8000/health 2>/dev/null)
sudo -n systemctl start pupper-gui 2>/dev/null          # the robot's own screen app, as the lab's stop does
if [ -z "$LEFT" ] && { [ -z "$PORT" ] || [ "$PORT" = 000 ]; }; then
  say "6/6 all stopped: nothing of the demo is running"
  exit 0
fi
say "6/6 NOT everything stopped:"
[ -n "$LEFT" ] && echo "$LEFT" | sed 's/^/       /'
[ -n "$PORT" ] && [ "$PORT" != 000 ] && echo "       something still answers on port 8000: ss -ltnp 'sport = :8000'"
echo "       Run this again; if it stays, reboot the Pupper (sudo reboot) with Pupper lying down."
exit 1
