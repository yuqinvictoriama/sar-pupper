"""The demo mission: one state machine that strings the other components together.

    IDLE -> PREFLIGHT -> SEEK -> ORIENT -> CONFIRM -> ZONE1 -> REFIX -> ZONE2 -> ARRIVE -> RESCUE -> DONE
                          ^_______|  (fix rejected)
    any active state <-> PAUSED (joystick, e-stop, fall, operator)     any active state -> HOLD (needs a person)

It decides which zone Pupper is in, where the line is, and which reflexes are
switched on. It never decides a dodge or a footstep: projectile dodging and
terrain agility sit above it in the velocity mux and interrupt it as designed.

`tick(Inputs)` is called 20 times a second and returns the velocity to publish
(or None for nothing at all), the events that happened, and the settings it
wants for the two reflexes. Nothing in here knows about ROS.

Two rules of the mux shape the code:
  - any message, even zeros, takes the mux input. So during a run navigation
    publishes zeros whenever it has nothing else to say: that holds the legs
    against the inputs below it (Gemini's /llm_cmd_vel). Before 2026-11-29 a
    listening state published nothing, Gemini's own motion tools took the legs
    while the survivor called, and with the legs moving no bearing was trusted,
    so Pupper never turned to the voice;
  - terrain agility acts only while a driver is asking to move (faster than
    0.05 m/s). So zeros let it stand down, and a state that wants to move keeps
    publishing while terrain or dodging has the legs.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from . import events as EV
from .config import DemoConfig
from .heading import Fix, FixCollector, circular_mean, diff, wrap
from .reckon import Reckoner
from .steer import line_command, turn_command

IDLE, PREFLIGHT, SEEK, ORIENT, CONFIRM, ZONE1, REFIX, ZONE2, ARRIVE, RESCUE, DONE, PAUSED, HOLD = (
    "IDLE", "PREFLIGHT", "SEEK", "ORIENT", "CONFIRM", "ZONE1", "REFIX", "ZONE2", "ARRIVE", "RESCUE", "DONE",
    "PAUSED", "HOLD")

RUN_ORDER = [SEEK, ORIENT, CONFIRM, ZONE1, REFIX, ZONE2, ARRIVE, RESCUE]
ACTIVE = {PREFLIGHT, SEEK, ORIENT, CONFIRM, ZONE1, REFIX, ZONE2, ARRIVE}
LISTENING = {SEEK, CONFIRM, REFIX}
TERRAIN_IDLE = {"", "CRUISE", "REPORT", "DISABLED", "OFF"}
JOYSTICK = ("/teleop_cmd_vel", "/joystick_cmd_vel")
ZERO = (0.0, 0.0, 0.0)


@dataclass
class Inputs:
    t: float                                    # seconds, any steady clock
    yaw: float = 0.0                            # rad, IMU heading (any fixed zero)
    imu_ok: bool = True
    tilt_deg: float = 0.0
    cmd_vel: tuple | None = None                # what the mux last sent to the legs; None if nothing lately
    mux_source: str = ""                        # the mux input that has the legs
    bearings: list = field(default_factory=list)    # new since the last tick: (rad from the nose, left positive, confidence)
    keyword: str = ""                           # the phrase variant just heard, "" for none
    terrain: dict = field(default_factory=dict)     # {"alive", "state", "mode", "reason", "scan_fresh"}
    obstacles: list = field(default_factory=list)   # /terrain/obstacles, if fresh
    dodge: dict = field(default_factory=dict)       # {"alive", "state", "armed", "can_dodge"}
    dodge_events: list = field(default_factory=list)
    estop: bool = False                         # the gamepad e-stop was pressed since the last tick
    alive: dict = field(default_factory=dict)       # imu, walking, sound, keyword, terrain, dodge, voice -> bool
    commands: list = field(default_factory=list)    # operator: start, start!, pause, resume, end, abort, phrase,
    #                                                 motion_on, motion_off, goto:<STATE>, bearing:<degrees>


@dataclass
class Outputs:
    cmd: tuple | None = None                    # (vx, vy, wz) to publish on /nav_cmd_vel, or None = publish nothing
    events: list = field(default_factory=list)  # [(name, details dict)]
    arm_dodge: bool = False                     # what the dodge node should be
    terrain_mode: str = "off"                   # avoid | report | off
    state: str = IDLE


class Mission:
    def __init__(self, cfg: DemoConfig | None = None, motion: bool = False):
        self.cfg = cfg or DemoConfig()
        self.motion = bool(motion)              # False: dry run. Listens, reports, publishes no velocity
        r = self.cfg.reckon
        self.reck = Reckoner(r.forward_factor, r.sideways_factor, r.lag_s)
        self.state = IDLE
        self.t = 0.0
        self.t_state = 0.0
        self.t_run = None
        self._events: list = []
        self._reset_run()

    # ------------------------------------------------------------------ bookkeeping
    def _reset_run(self) -> None:
        s = self.cfg.sound
        self.collector = FixCollector(s.min_bearings, math.radians(s.spread_deg), s.window_s)
        self.heard: list = []                   # recent bearings, for the display: [t, heading, used]
        self.first_fix: Fix | None = None
        self.target = None                      # rad, start frame: where the cry is
        self.reorients = 0
        self.quiet_until = -1e9                 # Pupper is talking until then: do not listen
        self.still_since = None
        self.brake_until = -1e9
        self.settle_t = None
        self.listen_from = None
        self.no_sound_said = -1e9
        self.seek_turn = None
        self.operator_bearing = None
        self.doubted = False                    # confirm heard one bearing far from the first fix
        # listening stops on the way (relisten)
        self.relisten_mark = 0.0                # s along the line at the last stop (or where walking began)
        self.relisten_until = None              # standing to listen until then
        self.relisten_from = 0.0                # when this stop began
        self.line_support = 0                   # bearings behind the line being walked (1: a weak line)
        # zone 1
        self.terrain_prev = ""
        self.terrain_idle_since = None
        self.terrain_hold_since = None
        self.terrain_holds: list = []           # when terrain agility last gave up on a way round
        self.back_off_until = -1e9              # reversing a little to give it a second look
        self.back_offs = 0
        self.back_off_len = self.cfg.walk.back_off_m
        self.progress_mark = None               # (time, s): the last time it had clearly moved on
        # zone 2
        self.dodges = 0
        self.last_dodge_said = -1e9
        self.blocked_since = None
        self.blocked_avoiding = False
        self.cover_seen = False
        self.cover_range = None
        self.blind_noted = False                # "camera_quiet" noted once per run
        self.keyword_ignored = 0
        self.throws = False                     # the team has said projectiles are coming (team_signal)
        # arrive
        self.arrived_said = -1e9
        self.gave_up = False
        self.arrive_why = ""
        # pause / hold
        self.resume_state = None
        self.reason = ""
        self.joystick_last = -1e9
        self.missing: list = []
        self.checks: dict = {}
        self.would = None

    def _go(self, state: str) -> None:
        self.state = state
        self.t_state = self.t
        self.settle_t = None
        self.progress_mark = None
        self.listen_from = None
        if state in LISTENING or state in (ARRIVE, RESCUE, PAUSED, HOLD, DONE):
            self.brake_until = self.t + self.cfg.walk.brake_s
        if state in LISTENING:
            self.collector.clear()
            self.operator_bearing = None
            self.doubted = False

    def _say(self, name: str, **details) -> None:
        self._events.append((name, details))
        if EV.is_spoken(name):
            self.quiet_until = max(self.quiet_until, self.t + EV.speak_time(name))

    def _note(self, name: str, **details) -> None:
        self._events.append((name, details))

    @property
    def quiet(self) -> bool:
        """Pupper is speaking (or has only just stopped): the microphones cannot be trusted."""
        return self.t < self.quiet_until

    # ------------------------------------------------------------------ operator
    def _preflight(self, inp: Inputs) -> list:
        self.checks = {name: bool(inp.alive.get(name, False)) for name in
                       ["imu", "walking", "sound", "keyword", "terrain", "dodge", "voice"]}
        return [n for n in self.cfg.safety.require if not self.checks.get(n, False)]

    def _command(self, text: str, inp: Inputs) -> None:
        text = text.strip()
        if text == "motion_on":
            self.motion = True
            self._note("motion", on=True)
        elif text == "motion_off":
            self.motion = False
            self._note("motion", on=False)
        elif text in ("start", "start!"):
            if self.state not in (IDLE, DONE):
                return
            self.missing = self._preflight(inp)
            blocking = [m for m in self.missing if m == "imu" or text == "start"]
            if blocking:
                self._note("preflight_failed", missing="+".join(blocking))
                return
            self._reset_run()
            self.missing = self._preflight(inp)
            self.reck.reset()
            self.t_run = self.t
            self._go(PREFLIGHT)
            self._say("start")
        elif text == "pause":
            if self.state in ACTIVE:
                self._pause("operator")
        elif text == "resume":
            if self.state in (PAUSED, HOLD) and self.resume_state:
                back, self.resume_state = self.resume_state, None
                self._go(back)
                self._note("resumed", state=back)
            elif self.state == RESCUE and self.resume_state:
                # the phrase was heard by mistake: back to where it was
                back, self.resume_state = self.resume_state, None
                self._go(back)
                self._note("resumed", state=back)
        elif text in ("end", "abort"):
            if self.state == RESCUE:
                self._note("stand_down")
                self._go(DONE)
            elif self.state not in (IDLE, DONE):
                self._say("cancelled")
                self._go(DONE)
        elif text == "phrase":
            self._keyword("OPERATOR", operator=True)
        elif text in ("throws_on", "throws_off"):
            on = text == "throws_on"
            # On in a run, or outside one (idle: dodging alone, like projectile-dodging's `watch.sh arm`). Never
            # in comfort: the game has the legs there.
            if on != self.throws and (self.state != RESCUE or not on):
                self.throws = on
                self._note("throws_on" if on else "throws_off", s=round(self.reck.s, 1))
                if not on and self.cfg.gauntlet.stand_for_throws:
                    # it stood (and dodged) through the throws: listen once, right away, and turn to the voice
                    self.relisten_mark = self.reck.s - self.cfg.relisten.every_m
                    self.progress_mark = None
        elif text.startswith("bearing:"):
            try:
                self.operator_bearing = math.radians(float(text.split(":", 1)[1]))
            except ValueError:
                pass
        elif text.startswith("goto:"):
            self._jump(text.split(":", 1)[1].strip().upper(), inp)

    def _jump(self, state: str, inp: Inputs) -> None:
        """Start the run from a later stage: Pupper has been placed there, facing along the line."""
        if state not in RUN_ORDER or self.state not in (IDLE, DONE):
            return                                  # only from idle, as Mission Control's stage buttons are
        c = self.cfg.course
        at = {SEEK: 0.0, ORIENT: 0.0, CONFIRM: 0.0, ZONE1: 0.0, REFIX: c.refix_at, ZONE2: c.refix_at,
              ARRIVE: c.length, RESCUE: c.length}[state]
        self._reset_run()
        self.reck.reset()
        self.reck.yaw = inp.yaw
        self.t_run = self.t
        if state not in (SEEK,):
            self.reck.set_line(inp.yaw, at)
            self.target = inp.yaw
        self.relisten_mark = at
        self.line_support = 2                   # placed by hand, facing along the line: trusted like a fix
        self._note("jumped", state=state, s=at)
        self._go(state)
        if state == REFIX:
            self._say("refix")
        elif state == ARRIVE:
            self._say("arrived")
            self.arrived_said = self.t
        elif state == RESCUE:
            self._say("saved", distance_m=int(round(self.reck.s)))

    def _pause(self, why: str) -> None:
        if self.state in (PAUSED, HOLD):
            return
        self.resume_state, self.reason = self.state, why
        self._note("paused", why=why.replace(" ", "_")[:24])
        self._go(PAUSED)

    def _hold(self, why: str) -> None:
        if self.state == HOLD:
            return
        self.resume_state = self.state if self.state != PAUSED else self.resume_state
        self.reason = why
        self._go(HOLD)
        self._say("hold")

    def _keyword(self, phrase: str, operator: bool = False) -> None:
        a = self.cfg.arrive
        anywhere = a.keyword_anywhere and (self.state in ACTIVE or self.state in (PAUSED, HOLD))
        # The detector can mistake a shouted "Help me!" for "...found me, Pupper!". Before Pupper has set off
        # along its line and walked keyword_after_m, nobody can have been found: ignore it (the operator's
        # button still counts).
        walking = (self.state if self.state not in (PAUSED, HOLD) else self.resume_state) in (ZONE1, REFIX, ZONE2)
        if anywhere and not operator and not (walking and self.reck.s >= a.keyword_after_m):
            anywhere = False
        if anywhere or self.state == ARRIVE:
            # "Not the phrase: carry on" goes back to where it was (paused stays paused)
            self.resume_state = self.state if self.state not in (PAUSED, HOLD) else self.resume_state
            self.throws = False
            self._go(RESCUE)
            self._say("saved", distance_m=int(round(self.reck.s)))
        elif self.state in ACTIVE:
            self.keyword_ignored += 1
            self._note("keyword_ignored", state=self.state, s=round(self.reck.s, 1))

    # ------------------------------------------------------------------ the tick
    def tick(self, inp: Inputs) -> Outputs:
        self.t = inp.t
        self._events = []
        cfg = self.cfg

        # is Pupper standing still? (bearings count only then)
        moving = inp.cmd_vel is not None and (abs(inp.cmd_vel[0]) > 0.02 or abs(inp.cmd_vel[1]) > 0.02 or abs(inp.cmd_vel[2]) > 0.05)
        if moving:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = inp.t
        self.reck.update(inp.t, inp.cmd_vel, inp.yaw)

        for text in inp.commands:
            self._command(text, inp)
        if inp.keyword:
            self._keyword(inp.keyword)

        # what stops an active run
        if inp.mux_source in JOYSTICK:
            self.joystick_last = inp.t
        if self.state in ACTIVE:
            if inp.estop:
                self._pause("e-stop pressed")
            elif inp.mux_source in JOYSTICK:
                self._pause("joystick")
            elif not inp.imu_ok:
                self._hold("the IMU has gone quiet")
            elif inp.tilt_deg > cfg.safety.tilt_deg:
                self._pause("not standing level (fallen or lifted)")
            elif self.state in (ORIENT, ZONE1, ZONE2) and self.motion and inp.alive.get("walking") is False:
                self._pause("the walking controller is not active")
        elif self.state == PAUSED and self.reason == "joystick":
            if inp.t - self.joystick_last > cfg.safety.joystick_release_s and self.resume_state:
                back, self.resume_state = self.resume_state, None
                self._go(back)
                self._note("resumed", state=back)

        handler = {PREFLIGHT: self._preflight_state, SEEK: self._seek, ORIENT: self._orient, CONFIRM: self._confirm,
                   ZONE1: self._zone1, REFIX: self._refix, ZONE2: self._zone2, ARRIVE: self._arrive}.get(self.state)
        if self._standing_for_throws():
            cmd = self._stand_for_throws(inp)
        else:
            cmd = handler(inp) if handler else None
        if cmd is None and inp.t < self.brake_until and self.state != IDLE:
            cmd = ZERO                          # brake, then go silent
        if cmd is None and cfg.safety.hold_still and self.state in ACTIVE:
            cmd = ZERO                          # a run holds the legs: nothing below navigation (Gemini) may move them
        if self.state == DONE and inp.t - self.t_state > 2.0:
            self._go(IDLE)

        self.terrain_prev = str(inp.terrain.get("state", "") or "")
        self.would = cmd
        out = Outputs(cmd=cmd if self.motion else None, events=self._events, state=self.state)
        out.arm_dodge, out.terrain_mode = self._modes()
        return out

    def _modes(self) -> tuple[bool, str]:
        """What the two reflexes should be doing in this state."""
        if not self.motion:
            return False, "report" if self.state in ACTIVE else "off"
        g = self.cfg.gauntlet
        if g.team_signal and self.throws and self.state in (IDLE, DONE):
            return bool(g.arm_dodge), "off"         # armed by hand outside a run: dodging only, nothing else moves
        if g.team_signal:
            # armed exactly while the team says projectiles are coming, wherever Pupper is on the way
            arm = bool(g.arm_dodge and self.throws and self.state in (ZONE1, REFIX, ZONE2, ARRIVE))
            if self.state == ZONE1:
                return arm, "report" if arm else self._zone1_terrain()
            if self.state == REFIX:
                return arm, "report"
            if self.state == ZONE2:
                return arm, "avoid" if self.blocked_avoiding else "report"
            if self.state == ARRIVE:
                return arm, "report"
            return False, "off"
        if self.state == ZONE1:
            return False, self._zone1_terrain()
        if self.state == REFIX:
            return False, "report"
        if self.state == ZONE2:
            return bool(g.arm_dodge), "avoid" if self.blocked_avoiding else "report"
        if self.state == ARRIVE:
            return bool(g.arm_dodge), "report"
        return False, "off"

    def _zone1_terrain(self) -> str:
        """Terrain agility's mode on the first stretch: steering all the time ("avoid"), or only to get
        round a tall thing that stopped Pupper in the lane (zone1_terrain "report")."""
        return "avoid" if self.cfg.walk.zone1_terrain == "avoid" or self.blocked_avoiding else "report"

    # ------------------------------------------------------------------ listening
    def _listen(self, inp: Inputs) -> bool:
        """Take in the bearings that can be trusted. True while Pupper is able to listen."""
        cfg = self.cfg.sound
        still = self.still_since is not None and inp.t - self.still_since >= cfg.still_s
        ok = still and not self.quiet
        if ok and self.listen_from is None:
            self.listen_from = inp.t
        for b in inp.bearings:
            bearing, conf = float(b[0]), (float(b[1]) if len(b) > 1 else 1.0)
            used = ok and conf >= cfg.min_confidence
            heading = wrap(inp.yaw + bearing)
            self.heard.append([inp.t, heading, used])
            if used:
                self.collector.add(inp.t, heading)
        self.heard = [h for h in self.heard if inp.t - h[0] < 30.0][-24:]
        return ok

    def _operator_fix(self, inp: Inputs) -> Fix | None:
        if self.operator_bearing is None:
            return None
        heading = wrap(inp.yaw + self.operator_bearing)
        self.operator_bearing = None
        self.heard.append([inp.t, heading, True])
        return Fix(heading, 99, 0.0, 0)

    # ------------------------------------------------------------------ states
    def _preflight_state(self, inp: Inputs):
        if not self.quiet:
            self._go(SEEK)
        return None

    def _seek(self, inp: Inputs):
        cfg = self.cfg.sound
        if self.seek_turn is not None:              # turning a quarter to listen from another angle
            err = diff(self.seek_turn, inp.yaw)
            if abs(err) < math.radians(self.cfg.orient.done_deg) or inp.t - self.t_state > self.cfg.orient.timeout_s:
                self.seek_turn = None
                self._go(SEEK)
                return ZERO
            return turn_command(err, self.cfg.orient)
        listening = self._listen(inp)
        fix = self._operator_fix(inp) or self.collector.fix(inp.t)
        if fix is None and cfg.go_on_one_s > 0 and self.collector.count(inp.t) >= 1 \
                and inp.t - self.collector.first_time() >= cfg.go_on_one_s:
            # one good bearing and nothing to agree with it: set off on it, and correct it on the way.
            # Of several that disagree, the biggest group, and among equals the newest.
            fix = self.collector.best(inp.t, prior=self.collector.items[-1][1])
        if fix is not None:
            self.first_fix, self.target = fix, fix.heading
            self._note("fix", bearing=round(math.degrees(diff(fix.heading, inp.yaw))), count=min(fix.count, 9),
                       spread=round(math.degrees(fix.spread), 1))
            self._go(ORIENT)
            self._say("heard")
            return None
        if listening and self.listen_from is not None:
            waited = inp.t - self.listen_from
            if waited > cfg.turn_after_s:
                self.seek_turn = wrap(inp.yaw + math.pi / 2)
                self._note("turning_to_listen")
                self.t_state = inp.t
                self.listen_from = None
            elif waited > cfg.no_sound_after_s and inp.t - self.no_sound_said > cfg.no_sound_after_s:
                self.no_sound_said = inp.t
                self._say("no_sound")
        return None

    def _orient(self, inp: Inputs):
        cfg = self.cfg.orient
        self._listen(inp)                           # only to log what arrives; nothing is used while turning
        err = diff(self.target, inp.yaw)
        if abs(err) < math.radians(cfg.done_deg):
            if self.settle_t is None:
                self.settle_t = inp.t
            if inp.t - self.settle_t >= cfg.settle_s:
                self._go(CONFIRM)
            return ZERO
        self.settle_t = None
        if inp.t - self.t_state > cfg.timeout_s:
            self._hold("the turn did not finish")
            return None
        return turn_command(err, cfg)

    def _walk_from_here(self, heading: float, support: int = 1) -> None:
        self.reck.x = self.reck.y = 0.0             # the start mark: turning on the spot went nowhere
        self.reck.line = None
        self.reck.first_heading = None
        self.reck.set_line(heading, 0.0)
        self.target = heading
        self.relisten_mark, self.relisten_until = 0.0, None
        self.line_support = support
        self.collector.clear()
        self._note("line_set", heading=round(math.degrees(diff(heading, self.reck.yaw)), 1))
        self._go(ZONE1)

    def _confirm(self, inp: Inputs):
        cfg = self.cfg.orient
        self._listen(inp)
        fix = self._operator_fix(inp)
        if fix is None:
            best = self.collector.best(inp.t, prior=self.target)
            if best is not None and best.count >= cfg.confirm_min_bearings:
                fix = best
        if fix is not None:
            off = diff(fix.heading, self.target)
            if abs(off) <= math.radians(cfg.confirm_ok_deg) or fix.count >= 99:
                # two looks at the same voice: the second was taken nose-on, the first from wherever
                # Pupper happened to face. Blend them (confirm_blend = weight of the first).
                w = 0.0 if fix.count >= 99 else cfg.confirm_blend
                heading = circular_mean([self.target] * int(round(w * 10)) + [fix.heading] * int(round((1 - w) * 10)))
                self._walk_from_here(heading, (self.first_fix.count if self.first_fix else 1) + fix.count)
            elif abs(off) > math.radians(cfg.confirm_redo_deg) and fix.count < 2 and self.first_fix is not None \
                    and 2 <= self.first_fix.count < 99:
                # One bearing far from a first fix that had two or more behind it: as likely an echo as the
                # voice. Keep listening; a second that agrees with it turns Pupper, and if none comes it walks
                # with the first fix and the listening stops correct the line on the way. (A first fix taken on
                # one bearing, sound.go_on_one_s, is no stronger than this one: Pupper turns to the newer.)
                if not self.doubted:
                    self.doubted = True
                    self._note("fix_doubted", off=round(math.degrees(off)))
                fix = None                              # undecided: wait for more, or for the timeout below
            elif self.reorients >= cfg.max_reorients:
                self._walk_from_here(fix.heading, fix.count)    # out of turns: the newest look, and correct on the way
            else:
                # Not the same direction. Turn to the newer look and listen again there. Never back to the
                # start (before 2026-11-29 it went back to seek, and in the room it rarely got a fix again).
                if abs(off) > math.radians(cfg.confirm_redo_deg):
                    self._note("fix_rejected", off=round(math.degrees(off)), count=fix.count)
                self.reorients += 1
                self.target = fix.heading
                self._go(ORIENT)
            if fix is not None:
                return None
        if self.listen_from is not None and inp.t - self.listen_from > cfg.confirm_timeout_s:
            # nothing more (or only one stray) heard: go with the first fix
            self._walk_from_here(self.target, self.first_fix.count if self.first_fix else 1)
        return None

    def _terrain_watch(self, inp: Inputs) -> str:
        """Follow terrain agility's state; returns it."""
        ts = str(inp.terrain.get("state", "") or "")
        if ts in TERRAIN_IDLE:
            if self.terrain_idle_since is None:
                self.terrain_idle_since = inp.t
        else:
            self.terrain_idle_since = None
        if ts == "HOLD":
            if self.terrain_hold_since is None:
                self.terrain_hold_since = inp.t
                self.terrain_holds = [h for h in self.terrain_holds if inp.t - h < 30.0] + [inp.t]
            stuck = inp.t - self.terrain_hold_since > 8.0 or len(self.terrain_holds) >= 2
            if stuck and self.back_offs < self.cfg.walk.back_off_tries:
                # It stands for 2 s and tries again by itself. Twice without getting on usually means it
                # has ended up too close to the obstacle's corner: step back and let it look again.
                self.back_offs += 1
                self.terrain_holds = []
                self.terrain_hold_since = None
                self.back_off_len = max(0.0, self.cfg.walk.back_off_m)
                self.back_off_until = inp.t + 2.0 + self.back_off_len / self.cfg.walk.back_off_speed
                self._note("backing_off", s=round(self.reck.s, 2), tries=self.back_offs, m=round(self.back_off_len, 2))
            elif stuck:
                self.terrain_holds = []
                self._hold("terrain agility cannot find a way: " + str(inp.terrain.get("reason", ""))[:60])
        else:
            self.terrain_hold_since = None
        return ts

    def _back_off(self, inp: Inputs):
        """While backing off: the command (None = stand and let terrain agility let go). Else False."""
        if inp.t >= self.back_off_until:
            return False
        left = self.back_off_until - inp.t
        walk = self.cfg.walk
        if left > self.back_off_len / walk.back_off_speed:
            return None                             # first 2 s: say nothing, so terrain agility stands down
        return (-walk.back_off_speed, 0.0, 0.0)

    def _stalled(self, inp: Inputs, limit_s: float = 25.0) -> bool:
        """Walking states only: True (and HOLD) if Pupper has not got 15 cm further in `limit_s`."""
        if self.progress_mark is None or not self.motion or self.reck.s - self.progress_mark[1] > 0.15:
            self.progress_mark = (inp.t, self.reck.s)
            return False
        if inp.t - self.progress_mark[0] > limit_s:
            self.progress_mark = None
            self._hold("no progress along the line for %d s" % limit_s)
            return True
        return False

    def _zone1(self, inp: Inputs):
        cfg, c = self.cfg, self.cfg.course
        ts = self._terrain_watch(inp)
        prev = self.terrain_prev
        if self.state != ZONE1:
            return None
        if self.motion and not inp.terrain.get("alive", False) and inp.t - self.t_state > 2.0:
            self._hold("terrain agility has gone quiet")
            return None
        if self._stalled(inp):
            return None

        if ts == "AVOID" and prev != "AVOID":
            self._say("going_around")
        if prev == "AVOID" and ts in TERRAIN_IDLE:
            self.back_offs = 0
            self._note("walked_around", s=round(self.reck.s, 2), d=round(self.reck.d, 2))

        backing = self._back_off(inp)
        if backing is not False:
            return backing
        idle = ts in TERRAIN_IDLE
        idle_for = inp.t - self.terrain_idle_since if self.terrain_idle_since is not None else 0.0
        if self.reck.s >= c.refix_at and idle and idle_for >= 0.5:
            if cfg.refix.enabled:
                self._go(REFIX)
                self._say("refix")
            else:
                self._go(ZONE2)
            return None
        if not idle:
            # terrain agility has the legs. Keep asking to walk straight on: it treats the
            # driver's command as "where the robot was going" and lets go if the driver stops.
            self.relisten_until = None
            return (cfg.walk.cruise, 0.0, 0.0)
        if cfg.walk.zone1_terrain != "avoid":
            lane = self._lane_block(inp, ts, cfg.walk.cruise)
            if lane is not None:
                self.relisten_until = None
                return lane
        stop = self._relisten(inp, may_start=idle_for >= 0.5 and self.reck.s < c.refix_at - 0.3)
        if stop is not None:
            return stop
        return line_command(self.reck.d, self.reck.heading_error, cfg.walk.cruise, cfg.walk)

    def _standing_for_throws(self) -> bool:
        g = self.cfg.gauntlet
        return bool(g.team_signal and g.stand_for_throws and self.throws and self.state in (ZONE1, ZONE2))

    def _stand_for_throws(self, inp: Inputs):
        """Projectiles on: stand where it is and let the dodge node have the legs when a ball comes.
        Zeros rank below the dodge in the mux, so a dodge always gets through; afterwards Pupper stays
        where the dodge left it. Nothing about the walk is decided until "projectiles over"."""
        self._terrain_watch(inp)
        for e in inp.dodge_events:
            if e.get("event") == "dodge" and not e.get("dry_run"):
                self.dodges += 1
                self._note("dodged", n=self.dodges, s=round(self.reck.s, 1))
        self.relisten_until = None
        self.progress_mark = None                   # standing on purpose is not being stuck
        self.blocked_since, self.blocked_avoiding = None, False
        return ZERO

    def _relisten(self, inp: Inputs, may_start: bool):
        """A listening stop on the way. ZERO while standing to listen, else None (walk on)."""
        cfg = self.cfg.relisten
        if self.relisten_until is not None:
            self._listen(inp)
            new = any(t >= self.relisten_from for t, _ in self.collector.items)   # heard at this stop
            best = self.collector.best(inp.t, prior=self.reck.line.heading)
            off = diff(best.heading, self.reck.line.heading) if best is not None else 0.0
            # Near the line one bearing will do. Further off (the line itself may be wrong) it takes two
            # that agree, heard at this stop or the ones before it (the collector keeps them for sound.window_s).
            # A line with one bearing behind it (sound.go_on_one_s) is as likely wrong as the new one.
            near = abs(off) <= math.radians(cfg.far_deg if self.line_support < 2 else cfg.accept_deg)
            enough = new and best is not None and (near or best.count >= 2)
            if inp.t < self.relisten_until and not enough:
                return ZERO
            self.relisten_until = None
            self.relisten_mark = self.reck.s
            if not new:
                self._note("relisten_quiet", s=round(self.reck.s, 2))
                return None
            if not near and (abs(off) > math.radians(cfg.far_deg) or best.count < 2):
                self._note("relisten_rejected", off=round(math.degrees(off)), count=best.count, s=round(self.reck.s, 2))
                return None
            limit = math.radians(cfg.max_change_deg)
            change = max(-limit, min(limit, (1.0 - cfg.keep) * off))
            old = self.reck.line.heading
            self.reck.set_line(wrap(old + change))
            self.target = self.reck.line.heading
            # a voice that agrees with the line backs it up; one that moved a weak line far replaces it
            agrees = abs(off) <= math.radians(cfg.accept_deg)
            self.line_support = self.line_support + best.count if agrees else best.count
            self.collector.clear()
            self._note("line_redrawn", change=round(math.degrees(change), 1), heard=round(math.degrees(off), 1),
                       count=best.count, at="relisten", s=round(self.reck.s, 2))
            return None
        if not (cfg.enabled and may_start) or self.reck.line is None or self.throws or self.cover_seen \
                or self.blocked_avoiding or self.quiet or self.reck.s - self.relisten_mark < cfg.every_m:
            return None
        self.relisten_until = inp.t + cfg.stop_s
        self.relisten_from = inp.t
        self.listen_from = None
        self._note("relisten", s=round(self.reck.s, 2))
        return ZERO

    def _refix(self, inp: Inputs):
        cfg = self.cfg.refix
        self._listen(inp)
        if self.listen_from is None:
            return None
        fix = self._operator_fix(inp)
        decided = fix is not None
        # Where Pupper itself believes the voice is: along the line it drew from its own first fix.
        # Nothing about where the survivor really is (distance or direction) is known to navigation.
        expected = self.reck.line.heading
        if fix is None:
            best = self.collector.best(inp.t, prior=expected)
            first = self.collector.first_time()
            if best is not None and best.count >= cfg.min_bearings:
                if best.count >= cfg.min_bearings + 1 or inp.t - first >= cfg.gather_s:
                    fix, decided = best, True
        if decided:
            off = diff(fix.heading, expected)
            # an echo limit for a line with real support; a line set on one bearing takes the voice up to relisten.far_deg
            limit = cfg.accept_deg if self.line_support >= 2 else self.cfg.relisten.far_deg
            if abs(off) <= math.radians(limit) or fix.count >= 99:
                old = self.reck.line.heading
                self.reck.set_line(fix.heading)
                agrees = abs(off) <= math.radians(cfg.accept_deg)
                self.line_support = self.line_support + min(fix.count, 9) if agrees else min(fix.count, 9)
                self._note("line_redrawn", change=round(math.degrees(diff(fix.heading, old)), 1),
                           off_line=round(self.reck.d, 2))
            else:
                self._note("refix_rejected", off=round(math.degrees(off)))
            self.relisten_mark = self.reck.s
            self.collector.clear()
            self._go(ZONE2)
        elif inp.t - self.listen_from > cfg.timeout_s:
            self._note("refix_timeout")
            self.relisten_mark = self.reck.s
            self.collector.clear()
            self._go(ZONE2)
        return None

    def _tall_ahead(self, inp: Inputs, cone_deg: float):
        """The nearest tall obstacle within the cone: (range from the lens, centre bearing rad, width) or None."""
        best = None
        for ob in inp.obstacles:
            if not ob.get("tall") or ob.get("is_box"):
                continue
            left, right = float(ob.get("left_deg", 0.0)), float(ob.get("right_deg", 0.0))
            if right > cone_deg or left < -cone_deg:
                continue
            rng = float(ob.get("nearest", 9.9))
            if rng < self.cfg.gauntlet.min_obstacle_range:
                continue                            # part of Pupper in the camera's view
            if best is None or rng < best[0]:
                best = (rng, math.radians(0.5 * (left + right)), float(ob.get("width", 0.0)),
                        float(ob.get("bearing_deg", 0.0)))
        return best

    def _zone2(self, inp: Inputs):
        cfg = self.cfg
        ts = self._terrain_watch(inp)
        if self.state != ZONE2:
            return None
        s = self.reck.s

        for e in inp.dodge_events:
            if e.get("event") == "dodge" and not e.get("dry_run"):
                # Pupper's voice hears of it from /dodge/event itself; here it is only counted
                self.dodges += 1
                self._note("dodged", n=self.dodges, s=round(s, 1))

        # The end of the floor: a limit of the room, for safety, not where the survivor is.
        if s >= cfg.arrive.hard_stop:
            return self._arrived("the end of the floor", inp)
        # Pupper is told nothing about where the survivor is. It finds the cover by seeing it: a tall
        # thing ahead, as wide as a board, at whatever distance it turns up. Narrower tall things in the
        # lane are obstacles. With the camera quiet it cannot see the cover: it walks on until the
        # survivor says the phrase (or the end of the floor), and says so once.
        scan_ok = bool(inp.terrain.get("scan_fresh", False))
        if not scan_ok and not self.blind_noted:
            self.blind_noted = True
            self._note("camera_quiet", s=round(s, 2))

        bias = 0.0
        ahead = self._tall_ahead(inp, cfg.arrive.cover_cone_deg)
        if ahead is not None and (self.cover_seen or ahead[2] >= cfg.arrive.cover_min_width):
            rng, centre, width, _ = ahead
            if not self.cover_seen:
                self.cover_seen = True
                self._note("cover_seen", range=round(rng, 2), s=round(s, 2))
            self.cover_range = rng
            if rng <= cfg.arrive.stop_range:
                return self._arrived("the cover is in front of me", inp)
            if cfg.arrive.home_on_cover and rng > 0.8 and 0.5 <= width <= 2.5:
                limit = math.radians(cfg.arrive.home_max_deg)
                bias = max(-limit, min(limit, centre))
        else:
            backing = self._back_off(inp)
            if backing is not False:
                return backing
            lane = self._lane_block(inp, ts, cfg.walk.gauntlet)
            if lane is not None:
                return lane

        if self.mux_dodging(inp):
            # the dodge has the legs; keep the wish alive so the mux hands straight back
            self.relisten_until = None
            return line_command(self.reck.d, self.reck.heading_error, cfg.walk.gauntlet, cfg.walk)
        idle_for = inp.t - self.terrain_idle_since if self.terrain_idle_since is not None else 0.0
        stop = self._relisten(inp, may_start=ts in TERRAIN_IDLE and idle_for >= 0.5 and not self.blocked_since)
        if stop is not None:
            return stop
        return line_command(self.reck.d, self.reck.heading_error, cfg.walk.gauntlet, cfg.walk, bias=bias)

    def _lane_block(self, inp: Inputs, ts: str, speed: float):
        """Something tall in the lane where nothing should be: stop, look again, then let terrain agility
        go round it. The command while that goes on, else None (walk on)."""
        g = self.cfg.gauntlet
        hit = self._tall_ahead(inp, 25.0)
        in_lane = False
        if hit is not None and hit[0] <= g.obstacle_stop_range:
            in_lane = abs(hit[0] * math.sin(math.radians(hit[3]))) <= g.lane_half + 0.15
        if self.blocked_avoiding:
            if ts in TERRAIN_IDLE and not in_lane and self.terrain_prev in TERRAIN_IDLE and \
                    inp.t - self.blocked_since > g.obstacle_wait_s + 1.5:
                self.blocked_avoiding, self.blocked_since = False, None
            return (speed, 0.0, 0.0) if ts not in TERRAIN_IDLE else \
                line_command(self.reck.d, self.reck.heading_error, speed, self.cfg.walk)
        if in_lane:
            if self.blocked_since is None:
                self.blocked_since = inp.t
                self._note("blocked", range=round(hit[0], 2), s=round(self.reck.s, 2))
            if inp.t - self.blocked_since > g.obstacle_wait_s:
                self.blocked_avoiding = True
                self._say("going_around")
            return ZERO
        self.blocked_since = None
        return None

    @staticmethod
    def mux_dodging(inp: Inputs) -> bool:
        return inp.mux_source == "/dodge_cmd_vel"

    def _arrived(self, why: str, inp: Inputs):
        self.arrive_why = why
        self._go(ARRIVE)
        self._say("arrived", distance_m=int(round(self.reck.s)))
        self.arrived_said = inp.t
        return ZERO

    def _arrive(self, inp: Inputs):
        cfg = self.cfg.arrive
        waited = inp.t - self.t_state
        if not self.gave_up and waited > cfg.give_up_s:
            self.gave_up = True                     # nobody answered: tell the team, keep waiting
            self._note("no_answer", waited=int(waited))
            self._say("hold")
        elif not self.gave_up and not self.quiet and inp.t - self.arrived_said > cfg.repeat_s:
            self.arrived_said = inp.t
            self._say("arrived")
        return None

    # ------------------------------------------------------------------ reporting
    def status(self) -> dict:
        r, c = self.reck, self.cfg.course
        x, y, yaw = r.course_pose()
        fix = self.collector.best(self.t) if self.state in LISTENING else None
        zone = {ZONE1: "approach", REFIX: "second listen", ZONE2: "gauntlet", ARRIVE: "at the cover",
                RESCUE: "comfort"}.get(self.state, "")
        cue = EV.cue(self.state, quiet=self.quiet, s=r.s, course=c, reason=self.reason, motion=self.motion,
                     throws=self.throws if self.cfg.gauntlet.team_signal else None)
        would = getattr(self, "would", None)
        return {
            "state": self.state, "in_state_s": round(self.t - self.t_state, 1),
            "run_s": round(self.t - self.t_run, 1) if self.t_run is not None and self.state != IDLE else 0.0,
            "motion": self.motion, "zone": zone,
            "s": round(r.s, 3), "d": round(r.d, 3), "heading_error_deg": round(math.degrees(r.heading_error), 1),
            "pose": [round(x, 3), round(y, 3), round(yaw, 4)], "line": r.course_line(),
            "has_line": r.line is not None, "walked_m": round(r.distance, 2),
            "listening": (self.state in LISTENING or self.relisten_until is not None) and not self.quiet
                         and self.listen_from is not None,
            "relisten": self.relisten_until is not None,
            "quiet": self.quiet, "quiet_for_s": round(max(0.0, self.quiet_until - self.t), 1),
            "bearings": [{"age": round(self.t - t, 1), "deg": round(math.degrees(diff(h, r.yaw)), 1), "used": u}
                         for t, h, u in self.heard],
            "fix": None if fix is None else {"deg": round(math.degrees(diff(fix.heading, r.yaw)), 1), "count": fix.count,
                                             "spread_deg": round(math.degrees(fix.spread), 1), "rejected": fix.rejected},
            "target_deg": None if self.target is None else round(math.degrees(diff(self.target, r.yaw)), 1),
            "would_cmd": None if would is None else [round(v, 3) for v in would],
            "reason": self.reason if self.state in (PAUSED, HOLD) else "",
            "resume_state": self.resume_state, "arrive_why": self.arrive_why,
            "checks": self.checks, "missing": self.missing,
            "cover_seen": self.cover_seen,
            "cover_range": self.cover_range, "dodges": self.dodges, "keyword_ignored": self.keyword_ignored,
            "throws": self.throws, "team_signal": bool(self.cfg.gauntlet.team_signal),
            "cue": cue,
        }
