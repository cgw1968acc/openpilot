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

Owner, second version the same evening (the first one switched to a flat -0.40 at 5 kph, a step from about -1.1):
"whatever force the system uses, from 8 kph bring it down linearly to -0.40 at 4 kph, then flat all the way to the
stop."

So, in speed:
  at or above V_START (8 kph)   the command is returned unchanged
  V_START .. V_FLAT (8 .. 4)    a straight line from the command the system had when the car came below V_START
                                down to A_END at V_FLAT
  below V_FLAT (4 kph)          A_END (-0.40), flat, until the car has been standing for HOLD_AFTER_STANDSTILL;
                                then the stock value (the ramp to stopAccel, the force that holds the car) again
It starts when the car is below V_START and the system asks for at least A_END; if that happens inside the band the
line starts from that speed and that command. A lighter brake than A_END (creeping in a queue) is left alone until it
reaches A_END. The force only ever goes down along the line: nothing is raised before the wheels stop.

Not applied:
  - when the controller wants to accelerate (the lead moved off), the driver presses the gas, or long control is off;
  - when this profile cannot stop the car MIN_GAP short of the lead: the distance the line and the flat part need
    from the current speed is integrated every cycle; if the radar gap minus that is under MIN_GAP the stock command
    is used when it brakes harder.
"""
from openpilot.common.realtime import DT_CTRL

V_START = 8.0 / 3.6          # m/s: nothing at or above this speed is changed
V_FLAT = 4.0 / 3.6           # m/s: below this the command is A_END
V_RELEASE = V_START + 0.3 / 3.6  # m/s: the hold ends when the car is faster than this again
A_END = -0.40                # m/s^2
HOLD_AFTER_STANDSTILL = 1.0  # s standing before the stock hold force comes back
MIN_GAP = 2.0                # m to the lead that the profile must still leave
STEPS = 16                   # integration steps of the stopping distance in the band


class StopEndHold:
  def __init__(self):
    self.holding = False
    self.standstill_t = 0.0
    self.v0 = V_FLAT   # where the line starts
    self.a0 = A_END

  def reset(self) -> None:
    self.holding = False
    self.standstill_t = 0.0

  def profile(self, v: float) -> float:
    """the command at speed v on the line from (v0, a0) to (V_FLAT, A_END), flat below V_FLAT"""
    if v <= V_FLAT or self.v0 <= V_FLAT:
      return A_END
    return A_END + (self.a0 - A_END) * (min(v, self.v0) - V_FLAT) / (self.v0 - V_FLAT)

  def stop_distance(self, v: float) -> float:
    """m the profile needs from speed v: integral of u / |a(u)| over the band + the flat part"""
    v_low = min(v, V_FLAT)
    d = v_low * v_low / (2.0 * -A_END)
    if v > V_FLAT:
      du = (v - V_FLAT) / STEPS
      for i in range(STEPS):
        u = V_FLAT + (i + 0.5) * du
        d += u / -self.profile(u) * du
    return d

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
      if accel > A_END:
        return accel  # a lighter brake than A_END, e.g. creeping: untouched
      self.holding = True
      self.v0, self.a0 = v_ego, accel
    out = self.profile(v_ego)
    if lead_gap is not None and lead_gap - self.stop_distance(v_ego) < MIN_GAP:
      return min(accel, out)  # too close for the profile: the stock command when it brakes harder
    return out
