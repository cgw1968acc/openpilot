# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Flat brake command for the end of a stop (owner 2026-12-17, Corolla Cross on tncrb, route 0000003c).

What the car did with the stock stop end, two stops behind a standing lead:
  speed     command   measured decel
  5.5 kph   -1.21     -1.30
  4.5 kph   -1.13     -1.49   the car brakes harder than asked while the command is already easing
  1.2 kph   -0.56     -0.76
  0.6 kph   -0.83     -0.31   longcontrol entered 'stopping' at 0.3 m/s and ramps 1 m/s^3 towards stopAccel -2.0
  stopped   -1.04     -0.83   ... while the wheels still turn: the brake bites again at the stop instant = the jolt
(the second stop: -0.20 -> -0.90 at the stop instant).

Owner: "nothing above 5 kph is touched. Below 5 kph the system forces the brake to -0.40, flat, for now."

So below V_END the brake command is held at A_END from the moment the controller asks for at least that much, and it
stays there - not following the planner's taper and not the 'stopping' ramp - until the car has been standing for
HOLD_AFTER_STANDSTILL. After that the stock value (the ramp to stopAccel, the force that holds the car) passes through
again; the car is standing, it is not felt. A lighter request than A_END (creeping in a queue) is left alone until the
'stopping' ramp reaches A_END, where it is held as well: before the wheels stop nothing ever goes beyond A_END.

Not applied:
  - at or above V_END (the command is returned unchanged, bit for bit);
  - when the controller wants to accelerate (the lead moved off), the driver presses the gas, or long control is off;
  - when A_END cannot stop the car MIN_GAP short of the lead: stopping from v at A_END takes v^2 / (2 * |A_END|)
    (2.4 m from 5 kph); if the radar gap minus that is under MIN_GAP the stock command is used, whatever it asks.
    Computed every cycle from the current speed and gap, no table.
"""
from openpilot.common.realtime import DT_CTRL

V_END = 5.0 / 3.6            # m/s: nothing at or above this speed is changed
V_RELEASE = V_END + 0.3 / 3.6  # m/s: the hold ends when the car is faster than this again
A_END = -0.40                # m/s^2: the flat command below V_END
HOLD_AFTER_STANDSTILL = 1.0  # s standing before the stock hold force comes back
MIN_GAP = 2.0                # m to the lead that A_END must still leave


class StopEndHold:
  def __init__(self):
    self.holding = False
    self.standstill_t = 0.0

  def reset(self) -> None:
    self.holding = False
    self.standstill_t = 0.0

  def update(self, accel: float, v_ego: float, standstill: bool, gas_pressed: bool, long_active: bool,
             lead_gap: float | None) -> float:
    """accel = what longcontrol asks this cycle; returns what goes to the car"""
    self.standstill_t = self.standstill_t + DT_CTRL if standstill else 0.0
    if not long_active or gas_pressed or v_ego >= (V_RELEASE if self.holding else V_END) or accel > 0.0:
      self.holding = False
      return accel
    if self.standstill_t >= HOLD_AFTER_STANDSTILL:
      self.holding = False
      return accel
    if accel <= A_END:
      self.holding = True
    if not self.holding:
      return accel  # a lighter brake than A_END, e.g. creeping: untouched
    if lead_gap is not None and lead_gap - v_ego * v_ego / (2.0 * -A_END) < MIN_GAP:
      return min(accel, A_END)  # too close for the flat value: the stock command, never lighter than A_END here
    return A_END
