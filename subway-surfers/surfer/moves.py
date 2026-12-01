"""The five moves, on the dog.

    game move (phone)      Pupper
    ---------------------  ---------------------------------------------------
    nothing                RUN      run in place, in one of three spots
    swipe left / right     SHUFFLE  sidestep one lane (LANE_SPACING_M)
    swipe up               JUMP     a quick bob: knees bend and spring back, feet stay down
    swipe down             SQUAT    knees bend a little, hold, come back up

Everything goes through the walking policy (the sar_walk controller,
pupper/walk_controller.py), which is what makes the moves fast enough for a
game: no controller switch, so no 4-second stand-up between moves.

  - RUN and SHUFFLE are speed commands. With no forward speed and a
    command of at least 0.1, the policy plays the *lift gait*: it steps in
    place (its own gait, one step cycle every 0.75 s). So "running in place" is
    a small sideways speed that flips sign once a step cycle (RUN_VY,
    RUN_SWITCH_S): the feet keep stepping and the body stays put. A shuffle is
    the same gait with a real sideways speed.
  - JUMP and SQUAT are *knee bends* (pose_offsets.py): the controller adds a
    small joint offset on top of the policy's command, eased in and out, and
    stands the policy still meanwhile. Pupper never leaves the floor: a real
    jump was hard on the joints and tipped it over once. A controller without
    the patch (pupper/controller/) gets the old reference tables instead
    (jump_reference.py, squat_reference.py), with their own timings below.

The timings below were measured on the simulated Pupper (sim/moves_sim.py: the
same policy, controller and physics it was trained in, 40 robots with the spread
of real ones). The game is told about a move so that its runner is in the air
(or down) at the same moment as the dog, not when the table is sent: the dog's
legs need a few tenths of a second to wind up first.

Surfer is a state machine with a clock: tick() runs
50 times a second, sends one speed command, and moves on when a phase is over.
It never sleeps, so it never blocks the server (or the stop button).

Signs are the robot's: +vy is LEFT, +wz is counter-clockwise (a left turn).
Lanes are the game's: 0 left, 1 centre, 2 right.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Callable

from policy import Timing

# --- the three spots ----------------------------------------------------------
LANE_SPACING_M = 0.25   # m between two lanes on the floor
SHUFFLE_VY = 0.40       # m/s sideways during a shuffle (the policy's cap is 0.5)
SHUFFLE_S = 0.80        # s one shuffle takes: LANE_SPACING_M / SHUFFLE_VY, plus getting going
# Tune SHUFFLE_S on the floor: put tape at the three spots, shuffle left and
# right a few times, and change it until Pupper lands on the tape.

SHUFFLE_RAMP_S = 0.15   # s to ease the sideways speed in and out (sim: 15% less bounce)

# --- running in place ---------------------------------------------------------
RUN_VY = 0.08           # m/s: still steps (57% of the time in sim) with 35% less sway than 0.10
RUN_SWITCH_S = 0.75     # s between sign flips: one step cycle each way, so Pupper steps instead of wiggling.
RUN_RAMP_S = 0.30       # s to swing from +RUN_VY to -RUN_VY: a smooth flip, not a jolt
# Until 30 Nov: 0.12 m/s flipped every 0.4 s, out of step with the gait: in simulation it swayed and wandered
# twice as far (10 cm in 5 s against 5 cm).

# --- jump (the bob) and squat ---------------------------------------------------
# Stand still for SETTLE_S, send the move, leave the legs alone while it plays
# and for RECOVER_S after. PEAK_S is the moment the game's runner is shown up
# (or down), measured in simulation (sim/moves_sim.py) from the moment the move
# is sent: for the bob, when it springs back up; for the squat, the middle of the hold.
JUMP_SETTLE_S = 0.10
JUMP_RECOVER_S = 0.15
JUMP_APEX_S = 0.26
SQUAT_SETTLE_S = 0.10
SQUAT_RECOVER_S = 0.15
SQUAT_LOW_S = 0.50
# The old reference tables, for a controller without pose offsets. The controller
# refuses a new table for 1.0 s after the last one started, so playback + recover
# + settle must stay above 1.0 there.
TABLE_TIMING = {   # name: (settle, recover, peak)
    "jump": (0.0, 0.30, 0.48),     # the trained jump at 0.6: top of the jump
    "squat": (0.10, 0.20, 0.28),   # the jump's wind-up: bottom of the dip
}
# The game's runner jumps (or ducks) for SHOW_S, centred on that moment.
SHOW_S = 0.6


def move_timing(name: str, poses: bool) -> tuple[float, float, float]:
    """(settle, recover, peak) of the jump or squat, for knee bends (poses) or the old tables."""
    if not poses:
        return TABLE_TIMING[name]
    if name == "jump":
        return JUMP_SETTLE_S, JUMP_RECOVER_S, JUMP_APEX_S
    return SQUAT_SETTLE_S, SQUAT_RECOVER_S, SQUAT_LOW_S

# --- keeping its heading (the IMU) --------------------------------------------
# The walking controller holds a heading of its own, but only while it is told
# to walk: during a jump Pupper stands still, the hold lets go, and on landing
# it captures whatever way Pupper now faces. A jump can land it 15 degrees
# turned. So Pupper remembers the heading it started the game with and turns
# back to it while running in place or shuffling. Inside the deadband it sends
# no turn, and the controller's own hold takes over from there.
HEADING_KP = 1.5           # deg/s of turn per degree off the starting heading
HEADING_DEADBAND_DEG = 4.0
HEADING_MIN_DEG_S = 6.0    # the controller treats a turn under 0.1 rad/s (5.7 deg/s) as no turn
HEADING_MAX_DEG_S = 30.0

# --- holding the spot with the camera (off unless --hold) ----------------------
# When Pupper sees the game's frame it knows where it stands (screen_finder.py).
# Then a shuffle ends where the lane really is, not after a fixed time, and
# running in place steers back to the spot.
KP_LANE = 2.0           # m/s of sideways speed per m of error
HOLD_VY_MAX = 0.30      # m/s
LANE_TOLERANCE_M = 0.04
KP_DISTANCE = 1.0       # m/s forward per m too far from the screen
HOLD_VX_MAX = 0.15
DISTANCE_TOLERANCE_M = 0.06
KP_YAW = 1.0            # deg/s of turn per degree of facing error
YAW_DEADBAND_DEG = 6.0
YAW_MAX_DEG_S = 25.0
SHUFFLE_TIMEOUT = 1.8   # x SHUFFLE_S: give up steering to the lane after this long


def ramp(t: float, total: float, ramp_s: float) -> float:
    """0..1: eased up over the first ramp_s of total, down over the last ramp_s (1 throughout if ramp_s is 0)."""
    if ramp_s <= 0.0:
        return 1.0
    return max(0.0, min(1.0, t / ramp_s, (total - t) / ramp_s))


def run_vy(elapsed: float) -> float:
    """Running in place: +RUN_VY for RUN_SWITCH_S, then -RUN_VY, swinging across over RUN_RAMP_S."""
    phase = elapsed % (2.0 * RUN_SWITCH_S)
    sign = 1.0 if phase < RUN_SWITCH_S else -1.0
    into = phase if phase < RUN_SWITCH_S else phase - RUN_SWITCH_S   # time since the last flip
    if RUN_RAMP_S > 0.0 and elapsed >= RUN_SWITCH_S and into < RUN_RAMP_S:
        return sign * RUN_VY * (2.0 * into / RUN_RAMP_S - 1.0)
    return sign * RUN_VY


class State(Enum):
    IDLE = 0      # not playing: silent, so the joystick still works
    RUN = 1       # running in place, ready for a move
    SHUFFLE = 2   # changing lane
    JUMP = 3
    SQUAT = 4


@dataclass
class Position:
    """Where Pupper stands, from the game's frame in its camera."""

    left: float       # m to the left of the frame's centre line (+ is Pupper's left)
    distance: float   # m in front of the screen
    facing_right_deg: float  # degrees Pupper is turned clockwise away from square-on


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class Surfer:
    def __init__(self, robot, emit: Callable[[dict], None], hold: bool = False):
        """robot: send_speed(vx, vy, wz_deg), play_move(name), move_seconds(name)
        and uses_poses() (robot_io.py). emit: called with each move's
        message for the game, the moment the move starts. hold: steer to the
        lane with the camera (Position) instead of by the clock."""
        self.robot = robot
        self.emit = emit
        self.hold = hold
        self.state = State.IDLE
        self.lane = 1
        self.since = 0.0          # when the current state began
        self.sent_table = False   # jump/squat: has the table been sent yet?
        self.direction = 0        # shuffle: +1 left, -1 right
        self.came_from = 1        # shuffle: the lane it left
        self.home: Position | None = None  # where the centre lane is (set when a game starts)
        self.heading: float | None = None  # IMU heading at the start of the game (degrees)
        self.show: tuple[float, dict] | None = None  # (when, message): the game hears of a trick then
        self.run_clock = 0.0      # when the game began: the run-in-place sway keeps this one rhythm

    # -------------------------------------------------------------- timing
    def timing(self) -> Timing:
        """How long the moves take, for the policy: when must it decide?"""
        poses = self.poses()
        jump, squat = move_timing("jump", poses), move_timing("squat", poses)
        return Timing(
            shuffle_s=SHUFFLE_S,
            jump_lead_s=jump[0] + jump[2],
            squat_lead_s=squat[0] + squat[2],
        )

    def poses(self) -> bool:
        uses = getattr(self.robot, "uses_poses", None)
        return bool(uses()) if uses else True

    # -------------------------------------------------------------- start, stop
    def start(self, now: float) -> None:
        """Begin a game: this spot is the centre lane."""
        self.state, self.since, self.lane, self.home = State.RUN, now, 1, None
        self.run_clock = now
        self.heading = None   # taken on the first tick, from the IMU

    def stop(self) -> None:
        """Stand still. (One zero command: after that, IDLE says nothing.)"""
        if self.state != State.IDLE:
            self.robot.send_speed(0.0, 0.0, 0.0)
        self.state = State.IDLE
        self.show = None

    @property
    def lanes(self) -> tuple[int, ...]:
        """The lane(s) the runner on screen is in: two of them during a shuffle."""
        return (self.came_from, self.lane) if self.state == State.SHUFFLE else (self.lane,)

    @property
    def free(self) -> bool:
        """Can a new move start right now?"""
        return self.state == State.RUN

    # -------------------------------------------------------------- the moves
    def begin(self, move: str, now: float) -> bool:
        """Start one of the moves. Returns False if it can't start (busy, or no lane there)."""
        if not self.free or move == "run":
            return False
        if move in ("left", "right"):
            target = self.lane + (-1 if move == "left" else 1)
            if not 0 <= target <= 2:
                return False
            self.came_from, self.lane = self.lane, target
            self.direction = 1 if move == "left" else -1
            self.state = State.SHUFFLE
            # The game's runner starts across now, and takes as long as the dog does.
            self.emit({"type": "move", "move": move, "duration": SHUFFLE_S, "lane": self.lane})
        elif move in ("jump", "squat"):
            self.state = State.JUMP if move == "jump" else State.SQUAT
            self.sent_table = False
        else:
            return False
        self.since = now
        return True

    def target_left(self) -> float:
        """Where the current lane is, in m left of the screen's centre line."""
        home = self.home.left if self.home else 0.0
        return home + (1 - self.lane) * LANE_SPACING_M

    def steer(self, position: Position | None) -> tuple[float, float, float] | None:
        """(vx, vy, wz_deg) that brings Pupper back to its spot, or None without a position."""
        if not self.hold or position is None:
            return None
        if self.home is None:
            self.home = position
        error = self.target_left() - position.left
        vy = clamp(KP_LANE * error, HOLD_VY_MAX) if abs(error) > LANE_TOLERANCE_M else 0.0
        too_far = position.distance - self.home.distance
        vx = clamp(KP_DISTANCE * too_far, HOLD_VX_MAX) if abs(too_far) > DISTANCE_TOLERANCE_M else 0.0
        facing = position.facing_right_deg
        wz = clamp(KP_YAW * facing, YAW_MAX_DEG_S) if abs(facing) > YAW_DEADBAND_DEG else 0.0
        return vx, vy, wz

    def turn_back(self) -> float:
        """wz (deg/s) that turns Pupper back to the heading it started the game with, from the IMU."""
        yaw = self.robot.yaw_deg()
        if yaw is None:
            return 0.0
        if self.heading is None:
            self.heading = yaw
        error = self.heading - yaw          # + : turned clockwise, so turn left (+wz)
        if abs(error) <= HEADING_DEADBAND_DEG:
            return 0.0
        wz = clamp(HEADING_KP * error, HEADING_MAX_DEG_S)
        return wz if abs(wz) >= HEADING_MIN_DEG_S else (HEADING_MIN_DEG_S if wz > 0 else -HEADING_MIN_DEG_S)

    def tick(self, now: float, position: Position | None = None) -> None:
        """Run 50 times a second: send this moment's speed command."""
        if self.state == State.IDLE:
            return
        if self.show and now >= self.show[0] - 1e-6:
            self.emit(self.show[1])
            self.show = None
        elapsed = now - self.since
        vx = vy = wz = 0.0
        steer = self.steer(position)
        # Without the camera's view of the screen, the IMU keeps Pupper facing the way it started.
        turn = self.turn_back() if steer is None and self.state in (State.RUN, State.SHUFFLE) else 0.0

        if self.state == State.RUN:
            # Left, right, left, right: stepping without going anywhere. The rhythm runs on the game's
            # clock, not this state's: restarting it after every move always began with a step left,
            # so a busy game drifted left (0.6 m of command in 20 s). Eased in after a move.
            vy = run_vy(now - self.run_clock) * min(1.0, elapsed / RUN_RAMP_S) if RUN_RAMP_S > 0 else run_vy(now - self.run_clock)
            wz = turn
            if steer and any(steer):
                vx, vy, wz = steer

        elif self.state == State.SHUFFLE:
            if steer:
                error = self.target_left() - position.left
                done = abs(error) <= LANE_TOLERANCE_M and elapsed >= 0.5 * SHUFFLE_S
                vx, vy, wz = steer[0], clamp(KP_LANE * error * 2.0, SHUFFLE_VY), steer[2]
                if done or elapsed >= SHUFFLE_TIMEOUT * SHUFFLE_S:
                    self.state, self.since = State.RUN, now
            else:
                vy = self.direction * SHUFFLE_VY * ramp(elapsed, SHUFFLE_S, SHUFFLE_RAMP_S)
                wz = turn
                if elapsed >= SHUFFLE_S:
                    self.state, self.since = State.RUN, now
                    vy = 0.0

        else:  # JUMP or SQUAT: stand still, send the move once, wait for it
            name = "jump" if self.state == State.JUMP else "squat"
            settle, recover, peak = move_timing(name, self.poses())
            seconds = self.robot.move_seconds(name)
            if not self.sent_table and elapsed >= settle:
                self.robot.play_move(name)
                self.sent_table = True
                # The runner on screen is up (or down) when the dog is: SHOW_S around the peak, or from
                # now if that is sooner.
                start = max(0.0, peak - 0.5 * SHOW_S)
                duration = 2.0 * (peak - start)
                self.show = (now + start, {"type": "move", "move": name, "duration": round(duration, 3), "lane": self.lane})
            if elapsed >= settle + seconds + recover:
                self.state, self.since = State.RUN, now

        self.robot.send_speed(vx, vy, wz)
