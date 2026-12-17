# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Brake command for the end of a stop (owner 2026-12-17, Corolla Cross on tncrb, route 0000003c).

What the car did with the stock stop end, two stops behind a standing lead:
  speed     command   measured decel
  5.5 kph   -1.21     -1.30
  4.5 kph   -1.13     -1.49   the car brakes harder than asked while the command is already easing
  1.2 kph   -0.56     -0.76
  0.6 kph   -0.83     -0.31   longcontrol entered 'stopping' at 0.3 m/s and ramps 1 m/s^3 towards stopAccel -2.0
  stopped   -1.04     -0.83   ... while the wheels still turn: the brake bites again at the stop instant = the jolt
(the second stop: -0.20 -> -0.90 at the stop instant).

Owner, third version the same evening (v1: flat -0.40 from 5 kph, a step; v2: line 8 -> 4 kph to -0.40 then flat,
which starts easing early and ends about 1.2 m closer to the lead):
"let the system do all the braking; only below 5 kph start to ease it linearly. Whatever it comes to at zero, never
leave the slope of that line. I want to see whether this changes the stopping distance less and jolts less."

So, in speed:
  at or above V_START (5 kph)   the command is returned unchanged
  below V_START                 a straight line that starts at the command the system had when the car came below
                                V_START and eases by SLOPE per m/s of speed lost (0.16 m/s^2 per kph), whatever the
                                system asks meanwhile - not the planner's taper, not the 'stopping' ramp
  standing                      the value the line has at 0, for HOLD_AFTER_STANDSTILL; then the stock value (the
                                ramp to stopAccel, the force that holds the car) again
With the two logged stops (-1.19 and -1.08 at 5 kph) the line ends at -0.39 and -0.28 and needs 1.10 / 1.15 m from
5 kph, the stock command needed about 1.1 - 1.2 m: the stopping distance stays where it was.
The force only goes down along the line: nothing is raised before the wheels stop.

Not applied:
  - when the controller wants to accelerate (the lead moved off), the driver presses the gas, or long control is off;
  - when the line cannot stop the car: a light brake at V_START reaches zero before the car stands (-0.7 at 5 kph is
    gone at 0.6 kph) and a hybrid creeps on. If the line is lighter than A_MIN at 0 the stock command is used;
  - when the line cannot stop the car MIN_GAP short of the lead: the distance it needs from the current speed is
    integrated every cycle; if the radar gap minus that is under MIN_GAP the stock command is used when it brakes
    harder.
"""
from openpilot.common.realtime import DT_CTRL

V_START = 5.0 / 3.6          # m/s: nothing at or above this speed is changed
V_RELEASE = V_START + 0.3 / 3.6  # m/s: the line ends when the car is faster than this again
SLOPE = 0.16 * 3.6           # m/s^2 eased per m/s of speed lost (0.16 per kph)
A_MIN = -0.05                # m/s^2: a line lighter than this at 0 does not stop the car -> stock command
HOLD_AFTER_STANDSTILL = 1.0  # s standing before the stock hold force comes back
MIN_GAP = 2.0                # m to the lead that the line must still leave
STEPS = 16                   # integration steps of the stopping distance


class StopEndHold:
  def __init__(self):
    self.holding = False
    self.standstill_t = 0.0
    self.v0 = 0.0   # where the line starts
    self.a0 = 0.0

  def reset(self) -> None:
    self.holding = False
    self.standstill_t = 0.0

  def profile(self, v: float) -> float:
    """the command at speed v on the line through (v0, a0) with SLOPE"""
    return self.a0 + SLOPE * (self.v0 - max(min(v, self.v0), 0.0))

  def stop_distance(self, v: float) -> float:
    """m the line needs from speed v: integral of u / |a(u)|; inf when the line does not stop the car"""
    if self.profile(0.0) > A_MIN:
      return float('inf')
    du = max(v, 0.0) / STEPS
    return sum((i + 0.5) * du / -self.profile((i + 0.5) * du) * du for i in range(STEPS))

  def update(self, accel: float, v_ego: float, standstill: bool, gas_pressed: bool, long_active: bool,
             lead_gap: float | None) -> float:
    """accel = what longcontrol asks this cycle; returns what goes to the car"""
    self.standstill_t = self.standstill_t + DT_CTRL if standstill else 0.0
    if not long_active or gas_pressed or v_ego >= (V_RELEASE if self.holding else V_START) or accel > 0.0:
      self.holding = False
      return accel
    if self.standstill_t >= HOLD_AFTER_STANDSTILL:
      self.holding = False
      return accel
    if not self.holding:
      if accel >= 0.0:
        return accel
      self.holding = True
      self.v0, self.a0 = v_ego, accel
    d = self.stop_distance(v_ego)
    if d == float('inf'):
      return accel  # the line would reach zero before the car stands: stock command
    out = self.profile(v_ego)
    if lead_gap is not None and lead_gap - d < MIN_GAP:
      return min(accel, out)  # too close for the line: the stock command when it brakes harder
    return out
