#!/bin/bash
# Stop everything robot/start_demo.sh started. The motors relax: Pupper settles onto the floor.
HERE=$(cd "$(dirname "$0")" && pwd)
case "${1:-}" in
  "") ;;
  -h|--help) echo "bash robot/stop_demo.sh: stops everything start_demo.sh started (no options)"; exit 0 ;;
  *) echo "stop_demo.sh takes no options: nothing stopped"; exit 2 ;;
esac
# These scripts stop processes by name: on a laptop they would kill the laptop's own copies (Mission Control's
# simulator, for one). They belong on the Pupper only.
if [ "$(uname -s)" = "Darwin" ]; then echo "$(basename "$0") runs on the Pupper, not on this Mac: ssh to the Pupper first"; exit 2; fi
REPO=$(dirname "$(dirname "$HERE")")
# 0. The subway-surfers player, if comfort started it: it lets go of the legs if its controller holds them.
bash "$HERE/stop_game.sh" 2>/dev/null
# 1. Navigation first, so nothing asks for motion while the rest goes down.
pkill -INT -f "[r]obot/nav_node.py" 2>/dev/null
pkill -f "[t]ools/mission_control.py" 2>/dev/null
# 2. Pupper's voice and the lab's server (this relaxes the motors and frees port 8000).
if [ -f "$REPO/personality/stop.sh" ]; then bash "$REPO/personality/stop.sh" >/dev/null 2>&1; fi
# 3. The launch and everything under it.
pkill -INT -f "[d]emo.launch.py" 2>/dev/null
for i in $(seq 1 15); do pgrep -f "[r]os2_control_node" >/dev/null || break; sleep 1; done
pkill -9 -f "[d]emo.launch.py" 2>/dev/null
for p in "[r]obot/nav_node.py" "[r]obot/keyword_node.py" "[r]obot/terrain_node.py" "[r]obot/sound_node.py" \
         "[r]obot/estop_guard.py" "[r]obot/spawn_controllers.py" "[t]ools/mission_control.py"; do pkill -9 -f "$p" 2>/dev/null; done
# 4. The dodging component's own stop: its node, camera processes, the mux, the course stack, the GUI back on.
if [ -f "$REPO/projectile-dodging/robot/stop.sh" ]; then bash "$REPO/projectile-dodging/robot/stop.sh"; else echo "stopped"; fi
# 5. Nothing of Gemini left: a kiosk still running would reconnect to the next start's robot server.
KIOSK_PROCS="[g]emini-pupper-kiosk|[p]ersonality/run.py kiosk|[r]obot/kiosk.py"
if pgrep -f "$KIOSK_PROCS" >/dev/null; then
  pkill -f "$KIOSK_PROCS" 2>/dev/null; sleep 1; pkill -9 -f "$KIOSK_PROCS" 2>/dev/null
  echo "closed a Gemini kiosk that was still running"
fi
pgrep -f "$KIOSK_PROCS" >/dev/null && echo "WARNING: a Gemini kiosk is still running: $(pgrep -fa "$KIOSK_PROCS" | head -1 | cut -c1-100)"
curl -s -m 2 -o /dev/null localhost:8000/health && echo "WARNING: something still answers on port 8000 (a robot server): bash $REPO/personality/stop.sh"
pgrep -f "[r]os2_control_node" >/dev/null && echo "WARNING: ros2_control_node is still running" || true
