# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Brake command for the end of a stop (owner 2026-12-17, Corolla Cross on tncrb).

Stock stop end (route 0000003c): the command eased to -0.56 at 1.2 kph, then longcontrol's 'stopping' state ramped it
back up 1 m/s^3 towards stopAccel -2.0 while the wheels still turned (-1.04 at the stop instant) = the jolt.

Versions of that day: v1 flat -0.40 from 5 kph, v2 line 8 -> 4 kph to -0.40 then flat, v3 fixed slope from 5 kph
(driven, route 00000047), v4 line from the 5 kph command to -0.34 at standstill (driven, routes 0000004c / 4e: the
command only ever released, -1.2 at 5 kph to -0.34, and the car's own decel fell from -1.5 to -0.3 in the last second).

Owner after v4, with his own manual stop of 20:57:35 as the reference (route 0000004e, not engaged: -1.22 from 20 to
10 kph, -1.09 from 10 to 5, -1.16 from 5 to 2, still -1.14 at 1.1 kph - one force all the way to the stop):
"at the stop no brake may be added at all. The system must be forced: at the moment the wheels are about to stop
rolling, the force must be level with the moment before."

So now, in speed:
  at or above V_START (5 kph)   the command is returned unchanged
  below V_START                 the command the system had when the car came below V_START is HELD, unchanged, until
                                the car stands - not the planner's taper, not the 'stopping' ramp. Nothing is added
                                and nothing is taken away: the stop instant has the force of the moment before
  standing                      the same value for HOLD_AFTER_STANDSTILL, then towards the stock holding force at
                                HOLD_RATE (1 m/s^3) instead of a step; a small re-roll during that keeps the ramp
v6 (owner 2026-12-18, after driving v5: "the very end of the stop still has to be lighter, the jolt is still there").
Six engaged stops on v5 (routes 00000059 .. 0000006a): the command stood at -0.86 .. -1.18 from 5 kph to standstill and
the car was still slowing at -0.87 .. -1.03 m/s^2 when the wheels stopped - that step to 0 is the jolt. His standing
rule for a stop end is "hold, and release only in the last ~0.2 s" (2026-12-16). The Cross brake answers late: fitted
on the five releasing stops of route 0000004c, dead time + lag 0.45 .. 0.85 s. So the release has to be COMMANDED
REL_LEAD_T before the car stands to be FELT in the last moments:
  held as in v5 until the car, at the deceleration it has right now (v / -aEgo), is REL_LEAD_T from standing; then the
  command goes to A_END over REL_T and stays there through the stop. It only ever releases; the stop instant has the
  command of the moment before. A held command already lighter than A_END is not touched.

First road stop on v6 with REL_LEAD_T 0.8 (route 0000006f, 10:39:03, held -0.80): release commanded at 2.3 kph, the
car's decel started to fall 0.3 s later and was at -0.34 within 0.55 s - the quick end of the fitted range - and at a
-0.34 command the car only slows at -0.12 .. -0.15, so it crept from 1.2 to 0.7 kph for 1.3 s. Soft at the stop, but
a long light tail, which is the "eased too early" he does not want. Lead time 0.8 -> 0.5 s: commanded at 1.4 kph there,
about 0.15 m/s left when the brake has let go.

Owner on the 0.5 s version (route 00000071, three stops he called good / ideal at the very end): "no jolt at the very
end, but from about 5 to 1 kph it feels as if it brakes a little harder - ease that stretch by the smallest amount."
The command was flat there (-1.19 / -1.28 / -1.23). In two of the three the car slowed 0.10-0.13 harder than commanded
around 4.5-5 kph, in the third it did not, so the measured excess is no basis for a correction. Instead the held
command is eased by EASE_FRAC of itself (0.10 m/s^2 for a -1.25 stop, 0.05 for -0.6), coming in at EASE_RATE from the
moment the hold starts; it only ever releases, and never past A_END.

Driven on d8141146 (route 00000075, 2026-12-18 12:20-12:25) - owner: "strange, it brakes harder instead, and the
release at 1 kph is too obvious". Two of four stops went wrong, and not because of the 8 % ease:
  12:21:30  command eased -1.20 -> -1.06 but the car slowed at -1.5 .. -1.58 from 4.8 to 3 kph (the brake does not
            follow a small release: the ease bought nothing). The release came 0.5 s before standing by the car's own
            decel = at 2.4 kph; 0.3 s later the brake let go with 1.0 kph left, and at a -0.34 command the car does not
            slow at all - it ROLLED ON (+0.3 m/s^2, 1.0 -> 1.8 kph for 1.3 s) and stopped a second time.
  12:25:09  the same, 0.7 -> 1.5 kph, standing at 2.6 m from the lead.
A two-stage stop and a gap under 3 m are both forbidden. The stops that went well (the three of route 00000071, two
of this one) are the ones where the car was standing when the brake let go. So:
  - the ease is removed (EASE_FRAC 0);
  - REL_LEAD_T 0.5 -> 0.35 s: the release is commanded one brake dead time (0.3 s) before standing, so it reaches the
    wheels as they stop instead of before;
  - A_END -0.34 -> -0.60: a command that still slows the car should the brake let go a moment early (-0.34 gave
    -0.13 m/s^2 in the morning and +0.3 at noon).

Owner 2026-12-19 about the stop of 10:53:25 (route 00000076, 1 bookmark): "a jolt - the end has to ease a little
more. Is the end -0.4 now?" That route ran d8141146: A_END -0.34 commanded 0.5 s ahead; the command was held at -0.77
and the car was still at -0.58 0.1 s before it stood. dd1574df (noon 12-18, after a roll-on at 12:21:30) then went to
-0.60 commanded 0.35 s ahead, and route 00000078 stood at -0.84 / -0.79: the brake answers after 0.3 s dead time
plus 0.2 s lag, so a release commanded 0.35 s ahead does not reach the wheels before the car stands. Plant sim (that
delay, held -0.77 / -1.10), car decel at the stop:
  -0.34 at 0.50 s (d8141146)  -0.58 / -0.76      -0.60 at 0.35 s (dd1574df)  -0.76 / -1.08
  -0.40 at 0.60 s (now)       -0.50 / -0.56      -0.34 at 0.70 s             -0.38 / -0.38 (the roll-on corner)
So A_END -0.40 (firmer than the -0.34 that rolled on) and REL_LEAD_T 0.60: a little lighter than the stop he marked,
not as far as the setting that rolled on.

Owner 2026-12-24 on 7de3a725 (route 00000089, eight engaged stops, one of them bookmarked): "the middle is better, what
is left is a slight jolt at the very end". The release was commanded 0.60 s ahead by the estimate in every stop, but
how long before the wheels stood it really was, and what the car's decel was 0.1 s before standing:
  0.82 s -0.40   0.75 s -0.21   0.77 s -0.39          (released in time: no jolt)
  0.50 s -0.71   0.63 s -0.58   0.63 s -0.72   0.52 s -0.62 (the bookmarked one)   0.34 s -0.45
The brake needs dead time + lag of about 0.5 s; with 0.50-0.63 s it either just makes it or not. In none of the eight
did the car roll on at -0.40 (the lightest was still slowing at -0.21). REL_LEAD_T 0.60 -> 0.68, the smallest step
that moves the late ones (replayed on these logs: 0.60-0.81 s) towards the ones that were in time. A_END unchanged.

Owner the same night: "a fixed 0.68 will not be jolt-free every time. It has to be timed for the last 0.3 s or so
(given the delay of the command, when does it really have to be sent?): ease a little, then ease on to about -0.4."
Measured with the device accelerometer on the 40 engaged stops of routes 00000079 .. 89 (the wheel speeds read 0 from
0.5 kph, the car really stands 0.2 - 0.7 s after that; the accelerometer shows the instant and the rebound after it):
  - 25 stops with a release. Jolt = still slowing at -0.32 .. -0.49 when the car stands, rebound 0.30 - 0.40 m/s^2
    peak to peak; no jolt = -0.09 .. -0.24 and 0.05 - 0.19.
  - the brake lets go 0.3 - 0.6 s after the command, differently every time, sooner from a firm hold (-1.1 and
    firmer) than from a light one. With the 0.60 s rule the stops held at -0.7 .. -1.0 were a coin flip: five stood
    before the brake let go (jolt), four after. So for a release that is FELT 0.3 s before the car stands the command
    has to leave 0.6 - 0.9 s before; 0.68 is the single value nearest to that.
  - when the brake does let go early the car crawls at -0.1 .. -0.25 for up to 1.5 s: releasing everything still
    earlier trades the jolt for that tail.
So the release is now in two steps, as he words it:
  REL1_LEAD_T (1.0 s) before the car would stand   REL1_FRAC (0.4) of the way from the held command to A_END, over
                                                   REL1_T: "ease a little" - early enough to be there whatever the
                                                   brake's delay, and still firm enough that the car does not crawl
  REL_LEAD_T (0.68 s, as before)                   the rest of the way to A_END over REL_T
Monte Carlo on a plant with that spread (400 stops, held -0.65 .. -1.3, delay 0.30 - 0.55 s light / 0.12 - 0.45 s
firm, -0.1 .. -0.3 real decel at A_END), stops that stand while still slowing at more than -0.45:
  one step 0.60 s 39 %   one step 0.68 s 9 %   one step 0.80 s 0 % but 64 % crawl longer than 0.8 s
  two steps 1.0 / 0.4 / 0.68: 0 % and 57 % (median crawl 0.95 s against 0.46 s for 0.68, 1.06 s for 0.80); when the
  brake is taken to ignore a release smaller than 0.2: 5 % against 15 % for one step 0.68.
The first step is only for the light holds, where the jolts were: all of it for a held command of REL1_A_FULL
(-1.0) or lighter, none from REL1_A_NONE (-1.2) - a firm hold lets go quickly, never jolted on these routes and
already crawls the longest, so its stop is exactly as before (same Monte Carlo: jolts 18 % -> 0 % for the light
holds, 29 % -> 10 % with the ignored small release; firm holds 0 % both).
It still only ever releases, and nothing changes above the speed at which the car is 1.0 s from standing.

Owner 2026-12-28, bookmark 23:13:11 (route 000000a9, a red light with no lead, from 60 kph): "the stop was not
smooth". The command was held at -1.38, released to A_END at 2.9 kph, the car's decel went from -1.46 to +0.12 within
0.6 s and it rolled on at 1.5 - 1.8 kph for 1.6 s before it stood. Not a single case: all releases of the backups of
12-25 and 12-28 (67), by the held command, the speed left when the brake has let go (decel above -0.5) and how long
the car then rolls:
  held -1.2 and firmer (12)   1.2 - 2.1 kph left, 1.1 - 2.2 s rolling, every one; the car does not slow at A_END from
                              there (decel +0.1 .. +0.2 at first)
  held -1.0 .. -1.2 (9)       1.0 - 1.5 kph, 0.4 - 2.0 s
  held lighter than -1.0      0 - 0.9 kph, mostly 0 - 0.3 s (many stand before the brake has let go: the jolt side)
A firm hold lets go 0.33 - 0.44 s after the command reaches A_END whatever its depth, so at 1.4 - 1.8 m/s^2 the
0.68 s lead leaves 0.4 - 0.6 m/s. Commanding the release dt later takes decel * dt off that speed (the brake has not
answered yet in that time): for 0.4 kph left the twelve need 0.14 - 0.28 s later, mean 0.20. REL_LEAD_T_FIRM 0.50 (a little short of that mean, to stay on the rolling side of the spread)
for a held command of REL1_A_NONE (-1.2) or firmer, REL_LEAD_T as before from REL1_A_FULL (-1.0) on lighter, in
between in proportion. On the twelve that leaves 0.1 - 1.0 kph (median 0.5) and none of them stands before its brake
has let go. A held command of -1.0 or lighter is released exactly as before.

It starts when the car is below V_START and the system asks for at least A_MIN; a lighter brake (creeping in a queue)
is left alone until it reaches A_MIN and is held there.

Not applied:
  - when the controller wants to accelerate (the lead moved off), the driver presses the gas, or long control is off;
  - when the held force cannot stop the car MIN_GAP short of the lead (v^2 / 2|a| from the current speed, every
    cycle): then the stock command is used when it brakes harder. This is the only case in which the force may rise
    before the wheels stop.
"""
import numpy as np

from openpilot.common.realtime import DT_CTRL

V_START = 5.0 / 3.6          # m/s: nothing at or above this speed is changed
V_RELEASE = V_START + 0.3 / 3.6  # m/s: the hold ends when the car is faster than this again
A_MIN = -0.34                # m/s^2: the lightest brake that is held (the owner's Cross value at 0 km/h)
HOLD_AFTER_STANDSTILL = 1.0  # s standing before the holding force is built
HOLD_RATE = 1.0              # m/s^3 towards the stock holding force
MIN_GAP = 2.0                # m to the lead that the held force must still leave
A_END = -0.40                # m/s^2: the command through the stop instant; must still slow the car against creep (-0.34 rolled on)
REL_LEAD_T = 0.68            # s before the car stands that the release is commanded: brake dead time 0.3 s + lag 0.2 s must fit in
REL_T = 0.2                  # s the command takes from the held value to A_END
REL1_LEAD_T = 1.0            # s before the car stands that the first, small part of the release is commanded
REL1_FRAC = 0.4              # share of the way from the held command to A_END taken in that first part
REL1_T = 0.3                 # s it takes
REL1_A_NONE = -1.2           # m/s^2: a held command this firm or firmer has no first part (its brake lets go quickly)
REL1_A_FULL = -1.0           # m/s^2: all of it from here on lighter
REL_MIN_DECEL = 0.3          # m/s^2: floor for the deceleration used in the time-to-stand estimate
REL_LEAD_T_FIRM = 0.50       # s, the same for a firm hold (REL1_A_NONE or firmer): its brake lets go sooner, see the 12-28 note
# Owner 2026-12-29 evening, on 0acb5548 (route 000000ae): "a little better, but below 5 kph the force should be eased
# by the smallest amount - it still feels pressed a little too hard." Stop of 19:42:12: held command -0.77 .. -0.68,
# the car gave -0.82 .. -0.94 at 8 - 5 kph and -1.02 .. -1.06 at 4 - 3 kph. Over five routes the Cross gives 0.94 of
# the sent brake at 5 - 6 kph and 1.05 at 2 - 5 kph, so a level command is about 11 % more decel below 5 kph. The ease
# (removed on 2026-12-18 after one firm stop where the brake did not follow it) is back at that size; the release
# timing that went wrong that day has been reworked since (REL_LEAD_T by the car's own decel, two parts).
EASE_FRAC = 0.10             # share of the held command taken off below 5 kph
EASE_RATE = 0.4              # m/s^3
# Owner 2026-12-30, bookmark 20:14:12 (route 000000bb, 1601717f9): "the stop jolted". Held command -0.60, eased to
# -0.54; the release reached A_END at 1.2 kph, 0.46 s before the car stood, and the car was still slowing at -0.72 ..
# -0.55 as it stood. All 158 stops of the tncrb routes since 12-18, by the time between the command reaching A_END and
# the car standing, with the decel over the last 0.35 s of rolling (speed slope) and the time from 2 kph to standing:
#   under 0.3 s (53)   -0.70, 81 % firmer than -0.5, 0.7 s        0.7 - 1.0 s (11)   -0.29,  9 %, 1.0 s
#   0.3 - 0.5 s (29)   -0.59, 79 %,                0.8 s        1.0 - 1.5 s (13)   -0.24,  0 %, 1.3 s (begins to roll)
#   0.5 - 0.7 s (11)   -0.37, 27 %,                0.8 s
# The brake follows a release about 0.6 s late at these speeds (what the car does at 0.8 - 3.5 kph fits the command
# of 0.6 s earlier best), so the command has to be at A_END 0.5 - 0.8 s before the stop. REL_LEAD_T less REL_T is
# 0.48 s. That was enough while the held command was -1.0 or so: its brake lets go, the car slows less and takes
# longer than estimated (12-24 / 12-25: 0.7 - 0.9 s, 45 % firm). Since the low-speed changes of 12-29 the holds are
# light (-0.5 .. -0.75), the release is a small step, the car keeps its decel and stands when estimated: 0.40 s on
# the fifteen stops of 12-30, eleven of them firm. So a light hold is released earlier, by its depth: REL_LEAD_T_LIGHT
# from REL_LIGHT_A on lighter (A_END reached 0.65 s ahead), REL_LEAD_T as before at REL1_A_FULL, in proportion between;
# the first, small part keeps its distance ahead of that. A held command of REL1_A_FULL or firmer is released exactly
# as before. Replay of the 158 stops (logged speed and decel): the 81 firm holds identical; the 77 lighter ones reach
# A_END 0.72 s before the stand (median) instead of 0.51 s, 12-30's fifteen 0.48 - 0.86 s instead of 0.25 - 0.56 s;
# the command is never firmer than before at any moment.
REL_LEAD_T_LIGHT = 0.85      # s, for a held command of REL_LIGHT_A or lighter
REL_LIGHT_A = -0.80          # m/s^2


def rel_lead_time(cmd: float) -> float:
  """s before the car would stand that the release is commanded, for this held command"""
  return float(np.interp(cmd, [REL1_A_NONE, REL1_A_FULL, REL_LIGHT_A], [REL_LEAD_T_FIRM, REL_LEAD_T, REL_LEAD_T_LIGHT]))


class StopEndHold:
  def __init__(self):
    self.holding = False
    self.standstill_t = 0.0
    self.a0 = A_MIN   # the held command
    self.cmd = A_MIN  # what is sent: a0, or on its way to A_END in the last moments
    self.rel_rate = 0.0
    self.rel1 = None  # the level of the first, small release once it has begun
    self.rel1_frac = 0.0
    self.hold = None  # the command on its way to the stock holding force, once the car has stood long enough

  def reset(self) -> None:
    self.holding = False
    self.standstill_t = 0.0
    self.hold = None
    self.rel_rate = 0.0
    self.rel1 = None

  def take_over(self, cmd: float) -> None:
    """the car has just come to a stand on another stop end (CreepStop): keep its value as the held one"""
    self.holding, self.a0, self.cmd, self.rel_rate, self.hold, self.rel1 = True, cmd, cmd, 0.0, None, None

  def stop_distance(self, v: float) -> float:
    """m the held force needs from speed v"""
    return v * v / (2.0 * -self.cmd)

  def update(self, accel: float, v_ego: float, standstill: bool, gas_pressed: bool, long_active: bool,
             lead_gap: float | None, a_ego: float = 0.0) -> float:
    """accel = what longcontrol asks this cycle; returns what goes to the car"""
    self.standstill_t = self.standstill_t + DT_CTRL if standstill else 0.0
    if not long_active or gas_pressed or v_ego >= (V_RELEASE if self.holding else V_START) or accel > 0.0:
      self.reset()
      return accel
    if not self.holding:
      if accel > A_MIN:
        return accel  # a lighter brake than A_MIN, e.g. creeping: untouched
      self.holding = True
      self.a0, self.hold = accel, None
      self.cmd, self.rel_rate, self.rel1 = accel, 0.0, None
    if self.hold is None and self.standstill_t >= HOLD_AFTER_STANDSTILL:
      self.hold = self.cmd
    if self.hold is not None:
      self.hold = max(min(accel, self.hold), self.hold - HOLD_RATE * DT_CTRL)  # towards the stock value, never past it
      return self.hold
    if self.rel_rate == 0.0 and not standstill:
      self.cmd = min(self.cmd + EASE_RATE * DT_CTRL, max(self.a0 * (1.0 - EASE_FRAC), self.cmd), max(A_END, self.cmd))
    decel = max(-a_ego, REL_MIN_DECEL)
    if self.rel_rate == 0.0 and self.cmd < A_END and not standstill:
      lead_t = rel_lead_time(self.a0)
      if v_ego <= lead_t * decel:  # the car stands within the lead time at its present decel: the rest of the way
        self.rel_rate = (A_END - self.cmd) / REL_T
      elif self.rel1 is None and v_ego <= (REL1_LEAD_T + max(lead_t - REL_LEAD_T, 0.0)) * decel:  # the first, small part: as much ahead of the rest as before
        self.rel1_frac = REL1_FRAC * float(np.interp(self.cmd, [REL1_A_NONE, REL1_A_FULL], [0.0, 1.0]))
        base = max(self.cmd, self.a0 * (1.0 - EASE_FRAC))  # from where the ease below 5 kph ends, should it still be on its way
        self.rel1 = base + self.rel1_frac * (A_END - base)
    if self.rel_rate > 0.0:
      self.cmd = min(A_END, self.cmd + self.rel_rate * DT_CTRL)
    elif self.rel1 is not None and not standstill:
      self.cmd = min(self.rel1, self.cmd + self.rel1_frac * (A_END - self.a0) / REL1_T * DT_CTRL)
    if lead_gap is not None and lead_gap - self.stop_distance(max(v_ego, 0.0)) < MIN_GAP:
      return min(accel, self.cmd)  # too close for the held force: the stock command when it brakes harder
    return self.cmd


# ---- the stop after the driver's own gas creep (owner 2026-12-19, port of dpcr stop_approach.py CREEP_*) ----
# Owner's standing rule since 2026-11-20: "after I creep forward on the gas myself and let go, that stop must be a
# smooth LIGHT brake". dpcr had it in its stop target; tncrb did not. Route 00000076 10:09:26 (1 bookmark): he drove
# off on the gas from standstill to 14.9 kph, 14.9 m behind a standing car, let go and engaged. The system built -1.2,
# the car slowed at -1.38 from 6 to 3 kph and still at -0.8 as it stood, 4.4 m back - a firm stop where -0.69 would
# have ended at 3.5 m.
#
# From a gas press below CREEP_V until the car stands (or is faster than CREEP_V_OFF), behind a lead:
#   - the brake starts from 0 and builds at CREEP_J: never firmer than CREEP_SOFT, never firmer than what the system
#     asks;
#   - CREEP_SOFT is exceeded only when the room needs it: the firmest decel is decided ONCE, when the stop begins (see
#     the three differences below), and raised afterwards only if the stop would end inside CREEP_HARD_GAP. A stop
#     that needs more than CREEP_GIVE_UP is not a soft stop: the ordinary one takes it;
#   - the end is light: no firmer than CREEP_ENV_A by speed (-0.37 from 3 kph, -0.34 standing), and the soft stop
#     comes onto that line from 5 kph (CREEP_SOFT_A). Easing is limited to CREEP_J_EASE, so nothing drops out at once.
#   - standing, StopEndHold takes the last value over: kept HOLD_AFTER_STANDSTILL, then to the stock holding force.
# Smooth comes before the distance here (owner 2026-11-20): such a stop may end closer than the usual 3 - 3.5 m.
# dpcr's values, with three differences found on this branch's logs and sim:
#   - CREEP_V_OFF: 12 kph there, 20 here - the 10:09 creep reached 14.9 kph before he let go;
#   - the usual gap first: dpcr decided between "soft" and "ends CREEP_MIN_GAP (1.8 m) back". Sim of 10:09 (14.3 kph,
#     14.9 m) ended 1.9 - 2.7 m back with that, where -0.8 keeps the Cross's usual gap. So the decided decel is what
#     ends CREEP_GAP back, as long as that is no firmer than CREEP_FIRM; only a stop that would need more than that
#     gives distance away, down to CREEP_MIN_GAP. The light end from 5 kph costs room: CREEP_TAIL is counted in;
#   - a lead the radar drops for a moment (10:09:27, 0.3 s) does not end the stop: the gap is carried on with the
#     car's own speed for CREEP_LEAD_LOST_T; longer than that it is the ordinary stop.
CREEP_V = 10.0 / 3.6        # m/s: a gas press below this speed arms the soft stop
CREEP_V_OFF = 20.0 / 3.6    # m/s: faster than this it is ordinary driving again
CREEP_SOFT = 0.60           # m/s^2 asked (the Cross gives 1.1-1.3 x at these speeds)
CREEP_FIRM = 0.80           # m/s^2: the most that is asked to keep the usual gap
CREEP_J = 1.0               # m/s^3 build
CREEP_J_EASE = 0.9          # m/s^3 easing
CREEP_GAP = 3.3             # m: the usual stop gap of the Cross (3 - 3.5 m)
CREEP_TAIL = 0.6            # m the light end from 5 kph takes more than a constant decel would
CREEP_MIN_GAP = 1.8         # m
CREEP_HARD_GAP = 1.3        # m
CREEP_GIVE_UP = 1.0         # m/s^2
CREEP_ANSWER_T = 0.35       # s: the brake's answer time at low speed
CREEP_ONSET_T = 0.5         # s the send side's soft onset takes before the brake is really on (counted once)
CREEP_LEAD_LOST_T = 1.0     # s a lead may be missing before the soft stop is given up
# The car must go on slowing (port of dpcr creep_stall_guard.py, there route 00000159: the hybrid's creep torque
# cancelled a light brake after a fast release and the car did not slow for 1.3 s; on tncrb 2026-12-18 12:21:30 a
# -0.34 command let the car roll on, 1.0 -> 1.8 kph). While the soft stop brakes between STALL_V_LO and STALL_V_HI and
# the car slows less than STALL_A for STALL_T, extra brake builds at STALL_RATE up to STALL_MAX; it fades at the same
# rate once the car slows at STALL_RECOVER_A again. Scaled out from 2 to 1 kph: the stop itself stays on the light line.
# Not on dpcr, found in this branch's sim (3 kph, 4 m back, a car pushing 0.45 m/s^2 against a -0.37 brake crept on at
# 1 kph into the lead): a soft stop that does not stop the car must end. When the car has not slowed for
# STALL_GIVE_UP_T, or the lead is inside CREEP_HARD_GAP, the soft stop is given up and the ordinary stop takes the car.
STALL_V_LO = 1.0 / 3.6      # m/s
STALL_V_HI = 5.0 / 3.6      # m/s
STALL_A = -0.15             # m/s^2: aEgo above this = not slowing
STALL_T = 0.3               # s
STALL_RECOVER_A = -0.3      # m/s^2
STALL_RATE = 1.0            # m/s^3
STALL_MAX = 0.4             # m/s^2
STALL_GIVE_UP_T = 1.0       # s without slowing, at any speed: the soft stop is over, the ordinary stop takes the car
STALL_END_V = [1.0 / 3.6, 2.0 / 3.6]
STALL_END_W = [0.0, 1.0]
CREEP_ENV_V = [0.0, 1.0 / 3.6, 2.0 / 3.6, 3.0 / 3.6, 5.0 / 3.6, 8.0 / 3.6, 12.0 / 3.6, 20.0 / 3.6]
CREEP_ENV_A = [-0.34, -0.36, -0.37, -0.37, -1.00, -1.40, -1.80, -2.30]
CREEP_SOFT_V = [3.0 / 3.6, 5.0 / 3.6]
CREEP_SOFT_A = [-0.37, -0.60]


class CreepStop:
  def __init__(self):
    self.creep = False   # the driver crept up on the gas: the stop that follows is the soft one
    self.cap = None      # its firmest decel, decided when the stop begins
    self.a = None        # the command while the soft stop is active
    self.gap = None      # the last gap to the lead, carried on while the radar drops it
    self.lost_t = 0.0
    self.stall_t = 0.0   # time the car has not been slowing under the soft brake (between STALL_V_LO and STALL_V_HI)
    self.still_t = 0.0   # the same at any speed
    self.extra = 0.0     # brake added for that

  def _end(self) -> None:
    self.creep, self.cap, self.a, self.gap, self.lost_t = False, None, None, None, 0.0
    self.stall_t, self.extra, self.still_t = 0.0, 0.0, 0.0

  def _cap(self, v_ego: float, gap: float) -> float:
    def to(room, tail=CREEP_TAIL):
      t = CREEP_ANSWER_T + (CREEP_ONSET_T if self.cap is None else 0.0)
      tail *= float(np.clip((v_ego - CREEP_SOFT_V[0]) / (CREEP_SOFT_V[1] - CREEP_SOFT_V[0]), 0.0, 1.0))  # none left below 3 kph
      return v_ego ** 2 / (2.0 * max(gap - room - tail - v_ego * t, 0.3))
    if self.cap is None:
      self.cap = max(CREEP_SOFT, min(to(CREEP_GAP), CREEP_FIRM), to(CREEP_MIN_GAP))
    return max(self.cap, to(CREEP_HARD_GAP, 0.0))

  def update(self, accel: float, v_ego: float, standstill: bool, gas_pressed: bool, long_active: bool,
             lead_gap: float | None, a_ego: float = -1.0) -> float | None:
    """the command of the soft stop, or None when it does not apply (then the ordinary path decides)"""
    if gas_pressed and v_ego < CREEP_V:
      self._end()
      self.creep = True
    elif standstill or v_ego <= 0.02 or v_ego > CREEP_V_OFF:
      self._end()
    if not self.creep or not long_active or gas_pressed or accel >= 0.0:
      self.a, self.gap, self.lost_t, self.stall_t, self.extra, self.still_t = None, None, 0.0, 0.0, 0.0, 0.0
      return None
    if lead_gap is not None:
      self.gap, self.lost_t = lead_gap, 0.0
    elif self.a is not None and self.gap is not None and self.lost_t < CREEP_LEAD_LOST_T:
      self.lost_t += DT_CTRL
      self.gap -= v_ego * DT_CTRL  # the lead is taken as standing where it was last seen
    else:
      if self.a is not None:
        self._end()  # the lead is gone in the middle of the stop: the ordinary stop from here, not a second soft one
      return None
    cap = self._cap(v_ego, self.gap)
    self.still_t = self.still_t + DT_CTRL if (self.a is not None and a_ego > STALL_A) else 0.0
    if cap > CREEP_GIVE_UP or self.gap <= CREEP_HARD_GAP or self.still_t >= STALL_GIVE_UP_T:
      self._end()  # no room for a soft stop, or it does not stop the car
      return None
    target = max(accel, -cap, float(np.interp(v_ego, CREEP_ENV_V, CREEP_ENV_A)))
    if cap <= CREEP_SOFT + 1e-6:
      target = max(target, float(np.interp(v_ego, CREEP_SOFT_V, CREEP_SOFT_A)))
    if self.a is None:
      self.a = 0.0
    self.a = float(min(max(target, self.a - CREEP_J * DT_CTRL), self.a + CREEP_J_EASE * DT_CTRL))
    rolling = STALL_V_LO <= v_ego <= STALL_V_HI and self.a <= target + 0.05  # the brake asked for is on, not still building
    self.stall_t = self.stall_t + DT_CTRL if (rolling and a_ego > STALL_A) else 0.0
    if self.stall_t >= STALL_T:
      self.extra = min(self.extra + STALL_RATE * DT_CTRL, STALL_MAX)
    elif not rolling or a_ego <= STALL_RECOVER_A:
      self.extra = max(self.extra - STALL_RATE * DT_CTRL, 0.0)
    return self.a - self.extra * float(np.interp(v_ego, STALL_END_V, STALL_END_W))


# ---- a little more brake at medium speed, none below 15 kph ----
# History: owner 2026-12-19 "add 0.05 to the braking force at every speed from 15 to 5 kph and let me try it" (routes
# 00000076 / 78, 13 stops: the command nearly flat there, -1.24 at 15 kph, -1.20 at 8, -1.08 at 5) -> +0.05 from 15 to
# 5 kph.
# Owner 2026-12-24, after driving it: "what needs changing is the low-speed end: it now nearly always brakes rather
# hard at 15-10 kph. Brake a little more in the medium speed range (the smallest correction) and BELOW 15 kph ease a
# little instead. Tune it just as I word it, no big program changes." Routes 0000007d-88 and 7a-7c (7 engaged stops
# from above 30 kph, no pedals - mostly motorway days): command median -0.65 at 30 kph, -0.95 at 25, -1.05 at 20,
# -1.07 at 17-15, -1.09..-1.11 at 13-8, -1.08 at 6: the middle is light and everything is asked for from 20 kph down.
# So the same 0.05 moves up: it is now added between 20 and 40 kph (fading in 50 -> 40 and out 20 -> 15) and nothing is
# added from 15 kph down - 0.05 lighter there than what he drove. It never makes a brake lighter than the planner's
# (owner's rule: no layer brakes less than the planner). As before it scales with the size of the brake itself
# (nothing on a command lighter than MID_A_NONE, all of it from MID_A_FULL), so coasting or a touch of brake in
# traffic does not become a brake. The soft stop after a gas creep (CreepStop) is not touched.
# Owner 2026-12-25, after driving c9151e11 ("the jolt at the stop end is much better"): "the 40-20 kph braking can
# take about 0.05 more" - then "a smaller step, 0.03?" - "and from about 15 to 5 kph, before the final stop, the force
# can come down by the smallest amount: I still feel it a little heavy there. I do not know whether the change-over
# belongs at 20 or 15 kph, it just has to be smooth." So:
#   40 - 20 kph   MID_ADD 0.05 -> 0.08
#   20 -> 12 kph  one straight line from +0.08 to -LOW_EASE (0.11 in all, about 0.05 m/s^3 in an ordinary stop)
#   below 12 kph  LOW_EASE 0.03 LESS than the planner asks. This is the one place where a brake is made lighter than
#                 the planner's, by the owner's explicit decision of that day (his rule is otherwise that no layer
#                 brakes less than the planner). It is not taken back at any speed - that would be a force rising
#                 before the stop - so the command StopEndHold holds from 5 kph is 0.03 lighter too.
# Both scale with the size of the brake as before (nothing on a command lighter than MID_A_NONE).
# Owner 2026-12-29, after the stop of 13:41 on 871d0050 (route 000000ab, behind a lead from 63 kph, "already quite
# good"): "but getting firmer only in the last 5 kph is still not ideal: 20 - 5 kph needs 0.05 more, then I test
# again." That stop: the command went -1.49 at 20 kph -> -0.86 at 11 kph (the car gave -0.65) and then back to -1.06
# at 5.6 kph (the car gave -1.3). So LOW_MORE is added to the whole line from 20 kph down:
#   24 -> 20 kph  +0.08 -> +0.13 (above 24 kph nothing changes)
#   20 -> 12 kph  one straight line from +0.13 to +0.02
#   below 12 kph  +0.02 - no longer lighter than the planner. Kept to the stop like the ease before it (taking it back
#                 below 5 kph would be a step in the command StopEndHold holds).
MID_ADD = 0.08               # m/s^2 more between 20 and 40 kph
LOW_EASE = 0.03              # m/s^2 less from 12 kph down (2026-12-25) ...
LOW_MORE = 0.05              # m/s^2 ... and this much more again from 20 kph down (2026-12-29)
MID_V_BP = [12.0 / 3.6, 20.0 / 3.6, 24.0 / 3.6, 40.0 / 3.6, 50.0 / 3.6]         # m/s
MID_V_D = [LOW_MORE - LOW_EASE, MID_ADD + LOW_MORE, MID_ADD, MID_ADD, 0.0]     # m/s^2 of brake added
MID_A_NONE = -0.10           # m/s^2
MID_A_FULL = -0.40           # m/s^2
# Owner 2026-12-29, an hour later on eb575559 (route 000000ac): "now it feels as if the firmer press only comes at
# about 3 kph." The command is not doing that - on his two stops (13:50:33, 13:52:01) it stays at -0.96 .. -1.05 from
# 12 to 4 kph - the car is: it gave -0.70 .. -0.73 at 10 kph and -1.02 .. -1.16 at 4 kph. What the Cross gives of the
# sent brake (5 routes 000000a7 .. ac, sent <= -0.7, median): 1.05 - 1.09 above 25 kph, 0.99 at 20 - 25, 0.89 at
# 17 - 20, 0.83 at 14 - 17, 0.73 - 0.75 at 8 - 14, 0.85 at 6 - 8, 0.94 at 5 - 6, 1.05 at 2 - 5. Offered 60 % of that
# gap he answered: "60 % may be too much; the middle should get at most 20 - 30 % more force so that the end does not
# need the firm press." So where the car gives least the command is made LOW_GIVE (15 %) firmer, shaped like the gap:
# nothing at 20 kph, all of it at 13 - 9 kph, nothing again from 5 kph down (there the car gives what is sent, and
# StopEndHold holds the command it gets at 5 kph). Asking more at 13 - 9 kph and taking it away towards 5 kph is what
# keeps the car's own decel level; it is not an ease of the stop.
LOW_GIVE = 0.15              # share of the command added at 13 - 9 kph
LOW_GIVE_BP = [5.0 / 3.6, 7.0 / 3.6, 9.0 / 3.6, 13.0 / 3.6, 17.0 / 3.6, 20.0 / 3.6]   # m/s
LOW_GIVE_V = [0.0, 0.5, 1.0, 1.0, 0.45, 0.0]
# Owner 2026-12-30, bookmark 20:59:27 (route 000000bc, a red light with no lead from 62 kph): "the middle and the end
# are too heavy again and only the tail is released - more linear, smoother." The plan asked -2.05 from 14 to 7 kph and
# this share made -2.35 .. -2.39 of it. A firm brake does not have the gap the share was measured for: what the Cross
# gives of the sent brake at 9 - 13 kph, 158 stops since 12-18, by the depth sent: 0.79 - 0.82 up to -1.4, 0.84 at
# -1.4 .. -1.8, 0.93 beyond -1.8 (20:59 itself: 0.85 - 0.95). So the share fades with the depth of the request: all of
# it up to LOW_GIVE_A[1], none from LOW_GIVE_A[0].
LOW_GIVE_A = [-2.0, -1.5]    # m/s^2 asked: none of the share .. all of it


def mid_brake_add(accel: float, v_ego: float) -> float:
  if accel >= MID_A_NONE or v_ego >= MID_V_BP[-1]:
    return accel
  w_a = min(1.0, (MID_A_NONE - accel) / (MID_A_NONE - MID_A_FULL))
  give = LOW_GIVE * float(np.interp(v_ego, LOW_GIVE_BP, LOW_GIVE_V)) * w_a * float(np.interp(accel, LOW_GIVE_A, [0.0, 1.0]))
  return accel * (1.0 + give) - float(np.interp(v_ego, MID_V_BP, MID_V_D)) * w_a


# ---- the end of a stop trimmed to the distance (owner 2026-12-25) ----
# Owner: "when the end is eased the car should stop closer - then let the system set the 15-5 kph force itself so that
# it ends at the ideal position." Told that a trim which may only ease cannot correct a stop that would end too close,
# because of his rule that nothing raises the brake before the stop: "that kind of fixed rule is only an attempt to
# simplify; real driving does sometimes need the force raised. For such a trim the rule has to go - and if an
# uncomfortable rise shows up, it must be possible to tune it away." Asked about braking later instead: "I would rather
# not brake later: brake early, with the force under control, and end at just the right distance."
#
# Why here and not in the planner: on the 20 engaged stops of routes 00000079 .. 89 the gap at 10 kph decides the stop
# (7.2 - 8.2 m there ends at 3.0 - 3.9 m, 8.5 - 10.6 m at 4.0 - 5.5 m) and the planner's command below 15 kph does not
# follow the remaining distance (host closed loop: room given to it only becomes a farther stop).
#
# From TRIM_V_ON (15 kph, all of it from TRIM_V_FULL 11 kph) down to V_START, behind a lead:
#   room    = gap + what the lead still travels (v_lead^2 / 2 TRIM_LEAD_A) - TRIM_GAP
#   a_need  = the command that stands the car there (v^2 / 2 room, / TRIM_PLANT: the Cross gives 0.85 - 0.98 of the
#             command at these speeds)
#   the command moves towards a_need at TRIM_RATE, by at most TRIM_EASE lighter or TRIM_ADD firmer than it was given;
#   nothing is done while the given command already ends within TRIM_DB of that point. An ease never goes lighter than
#   TRIM_FLOOR. Below V_START the trim is frozen and StopEndHold holds the trimmed command.
# The trim starts no earlier: started at 22 or 28 kph (lead still moving, the projected stop point is wrong) the same
# simulation eased too soon and had to pull back, 0.55 - 0.68 of re-rise, and ended closer (2.5 - 2.8 m).
# Host closed loop, 20 stops x brake delivery 100 / 93 / 107 %, against cbd01e77:
#   stop gap, nominal   median 4.23 -> 3.65 m, closest 3.50 -> 3.11 m, farthest 6.80 -> 6.30 m
#   weak brake          closest 1.91 -> 2.23 m        strong brake   farthest 9.74 -> 8.63 m
#   within 3 - 4 m      25 % -> 42 % of the 60        command at 10 kph (median) -0.99 -> -0.88
#   re-rise below 15 kph more than 0.05 above the baseline's: 11 of 60, at most +0.16
# TRIM_GAP is where the estimate aims, not the stop gap: the stop end below 5 kph (hold, release) adds to it.
TRIM_V_ON = 15.0 / 3.6       # m/s: nothing above
TRIM_V_FULL = 11.0 / 3.6     # m/s: all of it from here down
TRIM_GAP = 3.4               # m (3.7 until 2026-12-29: with one share of 0.90 the stops ended 0.2 - 0.3 m short of the aim)
TRIM_EASE = 0.15             # m/s^2 lighter at most
TRIM_ADD = 0.10              # m/s^2 firmer at most
TRIM_RATE = 0.25             # m/s^3
TRIM_DB = 0.25               # m: a stop that already ends this near the aim is left alone
TRIM_FLOOR = -0.60           # m/s^2: an ease never goes lighter than this
TRIM_LEAD_A = 1.5            # m/s^2 the lead is taken to brake with from its present speed
TRIM_PLANT = 0.90            # share of the command the car really gives (GlideIn; the trim used it until 2026-12-29)
# 2026-12-29: what the Cross gives of the sent brake is not one number (5 routes 000000a7 .. ac, see mid_brake_add):
# 0.74 - 0.75 at 9 - 13 kph, 0.85 at 7, 0.94 at 5.5, 1.05 below 5. With 0.90 the trim took the car at 10 kph for
# stronger than it is: on the stops of 13:50 and 19:42 it eased the command there (-0.96 .. -0.98, the car gave -0.73 ..
# -0.78), found itself short of brake and had to add from 8 kph down - the "firm press at the end" the owner felt, and
# it also took back the 15 percent mid_brake_add had just added. Now:
#   a_need  uses the share at the present speed (the command that gives the level decel to the aim NOW);
#   the dead band's "where does the given command end" uses the share averaged over the rest of the stop.
TRIM_PLANT_BP = [5.0 / 3.6, 5.5 / 3.6, 7.0 / 3.6, 9.0 / 3.6, 13.0 / 3.6, 15.5 / 3.6]   # m/s
TRIM_PLANT_V = [1.05, 0.94, 0.85, 0.75, 0.74, 0.83]
TRIM_PLANT_AHEAD_V = [1.05, 1.04, 0.98, 0.90, 0.81, 0.80]   # v^2 / 2 over the distance a level command takes from there


def trim_plant(v_ego: float) -> float:
  return float(np.interp(v_ego, TRIM_PLANT_BP, TRIM_PLANT_V))


def trim_plant_ahead(v_ego: float) -> float:
  return float(np.interp(v_ego, TRIM_PLANT_BP, TRIM_PLANT_AHEAD_V))
TRIM_A_NONE = -0.10          # m/s^2: a lighter command (coasting, a touch of brake) is not a stop


class EndGapTrim:
  def __init__(self):
    self.e = 0.0  # m/s^2 on the command: positive = lighter

  def update(self, accel: float, v_ego: float, lead_gap: float | None, v_lead: float = 0.0) -> float:
    if accel >= TRIM_A_NONE or v_ego >= TRIM_V_ON:
      self.e = 0.0
      return accel
    if lead_gap is not None and v_ego > V_START:
      w = float(np.interp(v_ego, [TRIM_V_FULL, TRIM_V_ON], [1.0, 0.0]))
      room = lead_gap + max(v_lead, 0.0) ** 2 / (2.0 * TRIM_LEAD_A) - TRIM_GAP
      a_need = -v_ego ** 2 / (2.0 * max(room, 0.3)) / trim_plant(v_ego)
      target = float(np.clip(a_need - accel, -TRIM_ADD * w, TRIM_EASE * w))
      if abs(room - v_ego ** 2 / (2.0 * max(-accel * trim_plant_ahead(v_ego), 0.2))) < TRIM_DB:
        target = self.e if abs(self.e) >= 1e-3 else 0.0  # already ends near the aim: what was given stays
      self.e += float(np.clip(target - self.e, -TRIM_RATE * DT_CTRL, TRIM_RATE * DT_CTRL))
    if self.e > 0.0:
      return min(accel + self.e, max(accel, TRIM_FLOOR))
    return accel + self.e


# ---- rolling on to the stop position instead of stopping far back (owner 2026-12-25) ----
# Owner, told that the stops which end 5 m and more behind the lead cannot be mended by the trim above: "why can the
# brake not be let go while the lead is still creeping, so that this car creeps too, and then brake at 3.5 m?" ->
# simulation -> "do it".
#
# What made those stops far (20 engaged stops, routes 00000079 .. 89): the command at 5 kph was two to four times what
# the remaining distance asked for (route 80: 6.7 kph, lead standing 9.9 m ahead, -0.27 needed, -1.1 given), the trim
# above may take off 0.15 at most, and from 5 kph StopEndHold keeps whatever it is given until the car stands.
#
# GlideIn takes the command when, between GLIDE_V_ON and V_START, the stop as commanded would end more than GLIDE_ARM
# beyond GLIDE_GAP for GLIDE_ARM_T. From then on, until the car stands:
#   room = gap + what the lead still travels - GLIDE_GAP - the brake's answer time x speed
#   the command moves to the one that stands the car there (v^2 / 2 room, / TRIM_PLANT), GLIDE_RATE_EASE lighter or
#   GLIDE_RATE_FIRM firmer per second, and is never firmer than the command it was given;
#   below GLIDE_V_ROLL with more than GLIDE_ROLL_ROOM to go it may come off the brake altogether (up to GLIDE_ROLL_A)
#   so that the car keeps rolling at walking pace; below GLIDE_V_END the command is kept as it is until the car
#   stands (only when it still rolls after GLIDE_END_T does it go on to A_END, at GLIDE_END_RATE);
#   when the given command has to be firmer than GLIDE_BACK more than that, or the lead is gone, or the planner wants
#   to drive on, it goes back to the given command at GLIDE_RATE_FIRM.
# The 5 kph hold is not used on such a stop: the caller resets StopEndHold and hands it the last value at standstill,
# as for CreepStop. A stop that is projected to end within GLIDE_ARM of GLIDE_GAP never gets here.
# First drive (route 00000095, 15:08 bookmark, "a jolt at that stop"): the glide had eased to -0.20 at 2 kph and the
# rule of the first version, "below 2 kph on to A_END", put -0.40 back in the last 0.7 s; accelerometer -0.26 0.8 s
# before the stand, -0.50 .. -0.60 at it, +0.34 of rebound. The car was slowing by 0.3 - 0.4 on the -0.20 .. -0.27
# sent and stood at 3.8 m. Hence: nothing is added at the end.
# Host closed loop (long1224/sim/ex28.py, real code), 20 stops, model limit of model_accel.py included - see the
# commit message for the figures.
GLIDE_V_ON = 12.0 / 3.6      # m/s: decided from here down
GLIDE_V_OFF = 15.0 / 3.6     # m/s: faster again = over
GLIDE_GAP = 3.5              # m: where the car is to stand
GLIDE_ARM = 0.7              # m beyond that the commanded stop has to end
GLIDE_ARM_T = 0.2            # s
GLIDE_ANSWER_T = 0.3         # s: the brake's answer time
GLIDE_RATE_EASE = 0.5        # m/s^3
GLIDE_RATE_FIRM = 1.0        # m/s^3
GLIDE_BACK = 0.05            # m/s^2
GLIDE_V_ROLL = 3.5 / 3.6     # m/s
GLIDE_ROLL_ROOM = 2.0        # m
GLIDE_ROLL_A = 0.10          # m/s^2
GLIDE_ROLL_K = 0.6           # 1/s
GLIDE_V_END = 2.0 / 3.6      # m/s
GLIDE_END_T = 2.5            # s below GLIDE_V_END before anything is added
GLIDE_END_RATE = 0.3         # m/s^3
# Owner 2026-12-29, one bookmark at 21:52:26 (route 000000b0): "a small jolt at the stop." A light stop behind a slow
# lead; GlideIn had the command at -0.31 at 4 kph and -0.19 from 2 kph (the planner asked -0.4 .. -0.5). At -0.19 the
# hybrid's creep nearly holds the brake off: the car dragged from 1.5 to 0.7 kph for 1.3 s, its decel fading from
# -0.29 to -0.11, and was then caught by the brake within 0.2 s. A_END's own note says -0.34 rolled on - the glide
# could go lighter than that. Now the approach to the stop point is never eased past GLIDE_FLOOR (the walking-pace
# roll while the point is still far is not an approach and stays as it is). It is a limit to the ease only: the
# command is still never firmer than the one given. Such a stop ends 0.2 - 0.3 m farther; smooth outranks distance.
GLIDE_FLOOR = -0.36          # m/s^2: the lightest command of the approach


class GlideIn:
  def __init__(self):
    self.armed = False
    self.out = None   # the command while it decides or hands back
    self.arm_t = 0.0
    self.end_t = 0.0  # s below GLIDE_V_END

  def reset(self) -> None:
    self.armed, self.out, self.arm_t, self.end_t = False, None, 0.0, 0.0

  def update(self, accel: float, v_ego: float, lead_gap: float | None, v_lead: float = 0.0) -> float | None:
    """the command, or None when it does not apply (then the ordinary stop end decides)"""
    travel = max(v_lead, 0.0) ** 2 / (2.0 * TRIM_LEAD_A)
    if self.armed and (lead_gap is None or v_ego > GLIDE_V_OFF or accel > 0.0):
      self.armed = False
    if not self.armed:
      if self.out is not None:  # handing back
        self.out -= GLIDE_RATE_FIRM * DT_CTRL
        if self.out > accel:
          return self.out
        self.out = None
      self.arm_t = 0.0 if lead_gap is None or not V_START < v_ego <= GLIDE_V_ON or accel >= TRIM_A_NONE or \
        lead_gap + travel - GLIDE_GAP - v_ego ** 2 / (2.0 * max(-accel * TRIM_PLANT, 0.2)) <= GLIDE_ARM else self.arm_t + DT_CTRL
      if self.arm_t < GLIDE_ARM_T:
        return None
      self.armed, self.out, self.arm_t = True, accel, 0.0
    room = lead_gap + travel - GLIDE_GAP - v_ego * GLIDE_ANSWER_T
    if v_ego < GLIDE_V_END:  # the last moment: the command is kept as it is, nothing is added before the car stands
      self.end_t += DT_CTRL
      if self.end_t > GLIDE_END_T:  # still rolling after all that time: slowly on to A_END
        self.out = max(min(self.out, A_END), self.out - GLIDE_END_RATE * DT_CTRL)
      return self.out
    self.end_t = 0.0
    need = min(-v_ego ** 2 / (2.0 * max(room, 0.3)) / TRIM_PLANT, GLIDE_FLOOR)
    if v_ego < GLIDE_V_ROLL and room > GLIDE_ROLL_ROOM:
      need = min(GLIDE_ROLL_A, GLIDE_ROLL_K * (GLIDE_V_ROLL - v_ego))  # far yet: keep rolling at walking pace
    if need < accel - GLIDE_BACK:  # the given command has to be firmer: back to it
      self.armed = False
      self.out = max(accel, self.out - GLIDE_RATE_FIRM * DT_CTRL)
      return self.out
    self.out += float(np.clip(max(accel, need) - self.out, -GLIDE_RATE_FIRM * DT_CTRL, GLIDE_RATE_EASE * DT_CTRL))
    self.out = max(self.out, accel)  # never firmer than what was given
    return self.out
