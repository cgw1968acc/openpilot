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

It starts when the car is below V_START and the system asks for at least A_MIN; a lighter brake (creeping in a queue)
is left alone until it reaches A_MIN and is held there.

Not applied:
  - when the controller wants to accelerate (the lead moved off), the driver presses the gas, or long control is off;
  - when the held force cannot stop the car MIN_GAP short of the lead (v^2 / 2|a| from the current speed, every
    cycle): then the stock command is used when it brakes harder. This is the only case in which the force may rise
    before the wheels stop.
"""
from openpilot.common.realtime import DT_CTRL

V_START = 5.0 / 3.6          # m/s: nothing at or above this speed is changed
V_RELEASE = V_START + 0.3 / 3.6  # m/s: the hold ends when the car is faster than this again
A_MIN = -0.34                # m/s^2: the lightest brake that is held (the owner's Cross value at 0 km/h)
HOLD_AFTER_STANDSTILL = 1.0  # s standing before the holding force is built
HOLD_RATE = 1.0              # m/s^3 towards the stock holding force
MIN_GAP = 2.0                # m to the lead that the held force must still leave
A_END = -0.60                # m/s^2: the command through the stop instant; must still slow the car against creep
REL_LEAD_T = 0.35            # s before the car stands that the release is commanded = one brake dead time (0.8, 0.5 before)
REL_T = 0.2                  # s the command takes from the held value to A_END
REL_MIN_DECEL = 0.3          # m/s^2: floor for the deceleration used in the time-to-stand estimate
EASE_FRAC = 0.0              # share of the held command taken off below 5 kph: 0.08 was driven and bought nothing
EASE_RATE = 0.4              # m/s^3


class StopEndHold:
  def __init__(self):
    self.holding = False
    self.standstill_t = 0.0
    self.a0 = A_MIN   # the held command
    self.cmd = A_MIN  # what is sent: a0, or on its way to A_END in the last moments
    self.rel_rate = 0.0
    self.hold = None  # the command on its way to the stock holding force, once the car has stood long enough

  def reset(self) -> None:
    self.holding = False
    self.standstill_t = 0.0
    self.hold = None
    self.rel_rate = 0.0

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
      self.cmd, self.rel_rate = accel, 0.0
    if self.hold is None and self.standstill_t >= HOLD_AFTER_STANDSTILL:
      self.hold = self.cmd
    if self.hold is not None:
      self.hold = max(min(accel, self.hold), self.hold - HOLD_RATE * DT_CTRL)  # towards the stock value, never past it
      return self.hold
    if self.rel_rate == 0.0 and not standstill:
      self.cmd = min(self.cmd + EASE_RATE * DT_CTRL, max(self.a0 * (1.0 - EASE_FRAC), self.cmd), max(A_END, self.cmd))
    if self.rel_rate == 0.0 and self.cmd < A_END and not standstill and \
       v_ego <= REL_LEAD_T * max(-a_ego, REL_MIN_DECEL):  # the car stands within REL_LEAD_T at its present decel
      self.rel_rate = (A_END - self.cmd) / REL_T
    if self.rel_rate > 0.0:
      self.cmd = min(A_END, self.cmd + self.rel_rate * DT_CTRL)
    if lead_gap is not None and lead_gap - self.stop_distance(max(v_ego, 0.0)) < MIN_GAP:
      return min(accel, self.cmd)  # too close for the held force: the stock command when it brakes harder
    return self.cmd
