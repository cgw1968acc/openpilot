# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Brake command for the end of a stop (owner 2026-12-17, Corolla Cross on tncrb, routes 0000003c and 00000047).

Stock stop end (route 0000003c, two stops behind a standing lead):
  speed     command   measured decel
  5.5 kph   -1.21     -1.30
  1.2 kph   -0.56     -0.76
  0.6 kph   -0.83     -0.31   longcontrol entered 'stopping' at 0.3 m/s and ramps 1 m/s^3 towards stopAccel -2.0
  stopped   -1.04     -0.83   ... while the wheels still turn: the brake bites again at the stop instant = the jolt

Versions of that day: v1 flat -0.40 from 5 kph (a step, never driven), v2 line 8 -> 4 kph to -0.40 then flat (eases
early, never driven), v3 a fixed slope of 0.16 per kph from 5 kph (owner's, driven on route 00000047: the end value
follows from the start value, the two stops ended at -0.38 and -0.51 and the second one still had -0.85 measured at
the stop instant; one second after the stop the command stepped to the -2.0 holding force through the 4 m/s^3 limit).
Owner after that drive: "mine does not work, change to the suggested one" and "at the end the brake is stamped on and
locked; that has to be solved first".

So now, in speed:
  at or above V_START (5 kph)   the command is returned unchanged
  below V_START                 one straight line from the command the system had when the car came below V_START to
                                A_END (-0.34, the owner's Cross value at 0 km/h) at standstill, whatever the system
                                asks meanwhile - not the planner's taper, not the 'stopping' ramp. Every stop ends on
                                the same force, the slope follows from the start value
  standing                      A_END for HOLD_AFTER_STANDSTILL, then the command goes to the stock holding force at
                                HOLD_RATE (1 m/s^3: -0.34 -> -2.0 in 1.7 s) instead of a step. A small re-roll during
                                that keeps the ramp
It starts when the car is below V_START and the system asks for at least A_END; a lighter brake (creeping in a queue)
is left alone until it reaches A_END and is held there. The force only goes down along the line: nothing is raised
before the wheels stop.

Not applied:
  - when the controller wants to accelerate (the lead moved off), the driver presses the gas, or long control is off;
  - when the line cannot stop the car MIN_GAP short of the lead: the distance it needs from the current speed is
    integrated every cycle; if the radar gap minus that is under MIN_GAP the stock command is used when it brakes
    harder.
"""
from openpilot.common.realtime import DT_CTRL

V_START = 5.0 / 3.6          # m/s: nothing at or above this speed is changed
V_RELEASE = V_START + 0.3 / 3.6  # m/s: the line ends when the car is faster than this again
A_END = -0.34                # m/s^2 at standstill
HOLD_AFTER_STANDSTILL = 1.0  # s standing before the holding force is built
HOLD_RATE = 1.0              # m/s^3 towards the stock holding force
MIN_GAP = 2.0                # m to the lead that the line must still leave
STEPS = 16                   # integration steps of the stopping distance


class StopEndHold:
  def __init__(self):
    self.holding = False
    self.standstill_t = 0.0
    self.v0 = 0.0     # where the line starts
    self.a0 = A_END
    self.hold = None  # the command on its way to the stock holding force, once the car has stood long enough

  def reset(self) -> None:
    self.holding = False
    self.standstill_t = 0.0
    self.hold = None

  def profile(self, v: float) -> float:
    """the command at speed v on the line from (v0, a0) to (0, A_END)"""
    if self.v0 <= 0.0:
      return A_END
    return A_END + (self.a0 - A_END) * max(min(v, self.v0), 0.0) / self.v0

  def stop_distance(self, v: float) -> float:
    """m the line needs from speed v: integral of u / |a(u)|"""
    du = max(v, 0.0) / STEPS
    return sum((i + 0.5) * du / -self.profile((i + 0.5) * du) * du for i in range(STEPS))

  def update(self, accel: float, v_ego: float, standstill: bool, gas_pressed: bool, long_active: bool,
             lead_gap: float | None) -> float:
    """accel = what longcontrol asks this cycle; returns what goes to the car"""
    self.standstill_t = self.standstill_t + DT_CTRL if standstill else 0.0
    if not long_active or gas_pressed or v_ego >= (V_RELEASE if self.holding else V_START) or accel > 0.0:
      self.reset()
      return accel
    if not self.holding:
      if accel > A_END:
        return accel  # a lighter brake than A_END, e.g. creeping: untouched
      self.holding = True
      self.v0, self.a0, self.hold = v_ego, accel, None
    if self.hold is None and self.standstill_t >= HOLD_AFTER_STANDSTILL:
      self.hold = self.profile(0.0)
    if self.hold is not None:
      self.hold = max(min(accel, self.hold), self.hold - HOLD_RATE * DT_CTRL)  # towards the stock value, never past it
      return self.hold
    out = self.profile(v_ego)
    if lead_gap is not None and lead_gap - self.stop_distance(v_ego) < MIN_GAP:
      return min(accel, out)  # too close for the line: the stock command when it brakes harder
    return out
