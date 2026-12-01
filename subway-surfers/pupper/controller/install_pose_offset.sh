#!/usr/bin/env bash
# Add pose offsets (the game's squat and bob) to the walking controller, on the Pupper.
#
#   bash ~/sar-pupper/subway-surfers/pupper/controller/install_pose_offset.sh
#
# Applies pose_offset.patch to the course's controller repo (~/pupper_gait_deploy,
# or $PUPPER_GAIT_DEPLOY), then runs its install.py, which copies the controller
# into the monorepo and rebuilds it (a few minutes). Restart the robot stack
# afterwards. Safe to run twice: an applied patch is left alone.
# Undo: cd ~/pupper_gait_deploy && git apply -R <this folder>/pose_offset.patch && python3 install.py
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=${PUPPER_GAIT_DEPLOY:-$HOME/pupper_gait_deploy}
cd "$REPO"
if git apply --reverse --check "$HERE/pose_offset.patch" 2>/dev/null; then
  echo "pose offsets: already in $REPO"
else
  git apply "$HERE/pose_offset.patch"
  echo "pose offsets: patched $REPO"
fi
python3 install.py
echo "done: restart the robot stack (surfer/stop.sh, then surfer/start.sh)"
