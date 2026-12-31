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

A raised set speed while holding speed (owner 2026-12-30: "the acceleration after a set speed change, as on dpcr - it
has to begin smooth as silk"). Holding speed the request hovers at +-0.02 and is above zero half of the time, so the
rule above (from braking / coasting) missed it: route 000000bc 20:52:39, 70 -> 75 at 63 km/h, the request went
+0.02 -> +0.11 -> +0.20 in 0.2 s. A request that leaves the steady band (STEADY_A) upwards starts the same curve, on
top of what was already asked.

The curve itself, owner 2026-12-31 (route 000000c2 bookmark 10:19:27, 65 -> 70 on the dial at 58.6 km/h, twice):
"the start of the acceleration still feels a little abrupt - make the first 0.2 s very light on the throttle and
then add throttle exponentially up to the set value". On the 2026-11-05 curve the command went +0.015 -> 0.08 at
0.1 s -> 0.20 at 0.2 s -> 0.43 at 0.35 s -> 0.50 at 0.45 s and the car +0.0 -> +0.4 m/s^2 in 0.5 s. Now: LIGHT_A
reached linearly at LIGHT_T, from there growing by e every GROW_TAU (so the rate of change itself starts near zero
and builds: 0.07 at 0.4 s, 0.15 at 0.6 s, 0.33 at 0.8 s, 0.5 at 0.9 s), and once that growth reaches J it goes on
at J as before. It replaces the 0.05 / 0.2 / 0.4 points in all three cases above (SET / RES, re-acceleration under
way, a raised set speed); a start from standstill is still never capped.
"""
import math

from openpilot.common.realtime import DT_CTRL

MIN_V = 30.0                 # km/h
LIGHT_T = 0.2                # s: the throttle is only just taken up
LIGHT_A = 0.03               # m/s^2 at LIGHT_T
GROW_TAU = 0.25              # s: after LIGHT_T the cap grows by e every GROW_TAU
J = 2.0                      # m/s^3: the most the cap rises by (reached at J * GROW_TAU = 0.5 m/s^2)
KNEE_A = J * GROW_TAU
KNEE_T = LIGHT_T + GROW_TAU * math.log(KNEE_A / LIGHT_A)
REACCEL_MIN_V = 10.0         # km/h: re-acceleration at or above this speed gets the curve; a start from 0 never does
STEADY_A = 0.05              # m/s^2: a request up to this is holding speed


def onset_cap(t: float) -> float:
  """m/s^2 allowed t seconds after the acceleration began"""
  if t <= LIGHT_T:
    return LIGHT_A * t / LIGHT_T
  if t <= KNEE_T:
    return LIGHT_A * math.exp((t - LIGHT_T) / GROW_TAU)
  return KNEE_A + J * (t - KNEE_T)



class EngageGasOnset:
  def __init__(self, dt=DT_CTRL):
    self.dt = dt
    self.t: float | None = None  # s since engaging, while the cap is active
    self.min_v = MIN_V           # km/h below which the running cap ends
    self.prev = 0.0              # the request of the cycle before
    self.gas_prev = False
    self.base = 0.0              # what was asked when the curve began (holding speed: a little above zero)

  def update(self, output_accel, CS, off: bool, pid: bool):
    """off: LongControl is off this frame; pid: LongControl is in its pid state"""
    gas = bool(getattr(CS, "gasPressed", False))
    prev, gas_prev = self.prev, self.gas_prev
    self.prev, self.gas_prev = output_accel, gas
    if off:
      # releasing a gas override is not an engagement
      self.t, self.min_v, self.base = (None if gas else 0.0), MIN_V, 0.0
      self.prev = 0.0
      return output_accel
    if self.t is None and pid and prev <= STEADY_A and output_accel > max(prev, 0.0) and (prev <= 0.0 or output_accel > STEADY_A) \
       and not gas and not gas_prev and CS.vEgo * 3.6 >= REACCEL_MIN_V:
      # braking / coasting / holding speed -> acceleration while under way
      self.t, self.min_v, self.base = 0.0, REACCEL_MIN_V - 2.0, max(prev, 0.0)
    if self.t is None:
      return output_accel
    t = self.t
    self.t += self.dt
    if CS.vEgo * 3.6 <= self.min_v or not pid or gas or (t == 0.0 and output_accel <= 0.0):
      self.t = None
      return output_accel
    cap = self.base + onset_cap(t)
    if output_accel > cap:
      return cap
    self.t = None  # the planner's request is reached (or it asks for less): done
    return output_accel
