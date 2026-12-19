# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Soft acceleration start right after SET / RES above 30 km/h (port of the dragonpilot dpcr branch, same constants;
owner 2026-12-19 on tncrb: "the acceleration too has to be pressed gently first and then get firmer smoothly but
quickly - bring that over").

Owner 2026-11-05 on dpcr (route 000000e4 22:52:51, SET at 63 km/h felt like a push forward): "every time SET- / RES+
is pressed above 30 km/h, the first 0.1 s of acceleration only 0.05, 0.2 s 0.2, 0.3 s 0.4, then join the planner".
There the command jumped 0 -> +0.22 on the first engaged frame (the planner's acceleration computed before the set
speed existed) and the car went -0.26 -> +0.50 m/s^2 in 0.4 s.

An engagement (not the release of a gas override) above MIN_V that asks for acceleration is capped by T / A, then
climbs on at J until the planner's request is reached. Never more than the planner asks; an engagement that starts
with a brake (or below MIN_V, or stopping) is left alone.

Re-acceleration while already moving (owner 2026-12-19: "the same for accelerating again while under way - not for
starting from 0; from 0 every delay has to be as small as possible"): when the request turns from braking / coasting
to acceleration at REACCEL_MIN_V or faster, the same curve applies. Route 00000076 / 78, 360 such onsets above
30 km/h: the first 0.1 s asked up to +0.42. Below REACCEL_MIN_V - a start from standstill, a queue - nothing is
capped. Not right after the driver's own gas (the car is already accelerating).
"""
import numpy as np

from openpilot.common.realtime import DT_CTRL

MIN_V = 30.0                 # km/h
T = [0.0, 0.1, 0.2, 0.3]     # s after engaging
A = [0.0, 0.05, 0.2, 0.4]    # m/s^2 cap
J = 2.0                      # m/s^3 after T[-1] (the 0.2 -> 0.4 slope)
REACCEL_MIN_V = 10.0         # km/h: re-acceleration at or above this speed gets the curve; a start from 0 never does


class EngageGasOnset:
  def __init__(self, dt=DT_CTRL):
    self.dt = dt
    self.t: float | None = None  # s since engaging, while the cap is active
    self.min_v = MIN_V           # km/h below which the running cap ends
    self.prev = 0.0              # the request of the cycle before
    self.gas_prev = False

  def update(self, output_accel, CS, off: bool, pid: bool):
    """off: LongControl is off this frame; pid: LongControl is in its pid state"""
    gas = bool(getattr(CS, "gasPressed", False))
    prev, gas_prev = self.prev, self.gas_prev
    self.prev, self.gas_prev = output_accel, gas
    if off:
      # releasing a gas override is not an engagement
      self.t, self.min_v = (None if gas else 0.0), MIN_V
      self.prev = 0.0
      return output_accel
    if self.t is None and pid and prev <= 0.0 < output_accel and not gas and not gas_prev and CS.vEgo * 3.6 >= REACCEL_MIN_V:
      self.t, self.min_v = 0.0, REACCEL_MIN_V - 2.0  # braking / coasting -> acceleration while under way
    if self.t is None:
      return output_accel
    t = self.t
    self.t += self.dt
    if CS.vEgo * 3.6 <= self.min_v or not pid or gas or (t == 0.0 and output_accel <= 0.0):
      self.t = None
      return output_accel
    cap = float(np.interp(t, T, A)) if t <= T[-1] else A[-1] + J * (t - T[-1])
    if output_accel > cap:
      return cap
    self.t = None  # the planner's request is reached (or it asks for less): done
    return output_accel
