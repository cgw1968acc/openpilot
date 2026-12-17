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


class StopEndHold:
  def __init__(self):
    self.holding = False
    self.standstill_t = 0.0
    self.a0 = A_MIN   # the held command
    self.hold = None  # the command on its way to the stock holding force, once the car has stood long enough

  def reset(self) -> None:
    self.holding = False
    self.standstill_t = 0.0
    self.hold = None

  def stop_distance(self, v: float) -> float:
    """m the held force needs from speed v"""
    return v * v / (2.0 * -self.a0)

  def update(self, accel: float, v_ego: float, standstill: bool, gas_pressed: bool, long_active: bool,
             lead_gap: float | None) -> float:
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
    if self.hold is None and self.standstill_t >= HOLD_AFTER_STANDSTILL:
      self.hold = self.a0
    if self.hold is not None:
      self.hold = max(min(accel, self.hold), self.hold - HOLD_RATE * DT_CTRL)  # towards the stock value, never past it
      return self.hold
    if lead_gap is not None and lead_gap - self.stop_distance(max(v_ego, 0.0)) < MIN_GAP:
      return min(accel, self.a0)  # too close for the held force: the stock command when it brakes harder
    return self.a0
