#!/bin/bash
# Stop sound navigation on the Pupper: everything start.sh started (robot/stop_demo.sh). The motors relax first, so
# Pupper settles onto the floor; then the subway-surfers player, navigation, an old Mission Control if one runs, the voice, the robot
# stack, and any Gemini kiosk left running. Prints what, if anything, is still up.
#
#   bash stop.sh
HERE=$(cd "$(dirname "$0")" && pwd)
case "${1:-}" in
  "") ;;
  -h|--help) sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) echo "stop.sh takes no options (only --help): nothing stopped"; exit 2 ;;
esac
# These scripts stop processes by name: on a laptop they would kill the laptop's own copies (Mission Control's
# simulator, for one). They belong on the Pupper only.
if [ "$(uname -s)" = "Darwin" ]; then echo "$(basename "$0") runs on the Pupper, not on this Mac: ssh to the Pupper first"; exit 2; fi
# Lay Pupper down first, through the controller manager, while the stack is still there to ask (quick; skipped
# when no stack is running).
if pgrep -f "[r]os2_control_node" >/dev/null; then
  bash "$HERE/robot/relax.sh" --now 2>&1 | tail -1 | sed 's/^/relax first: /'
fi
bash "$HERE/robot/stop_demo.sh"
LEFT=$(pgrep -fa "[r]os2_control_node|[r]obot/nav_node.py|[r]obot/sound_node.py|[m]ission_control.py|[s]urfer/server.py|[g]emini-pupper-kiosk" | cut -c1-100)
if [ -n "$LEFT" ]; then echo "still running:"; echo "$LEFT" | sed 's/^/    /'; else echo "sound navigation: all stopped"; fi
