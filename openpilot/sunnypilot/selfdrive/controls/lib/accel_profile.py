# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Acceleration ceiling by the car's drive-mode switch (owner 2026-12-17: tncr1's three acceleration values and their
console buttons on tncrb). The three lines are tncr1's MAX_ACCEL_PROFILES unchanged (accel_controller.py there):

  km/h      0     11     43     86    130
  eco     1.65   1.40   0.45   0.20   0.15
  normal  1.95   1.80   0.70   0.36   0.25
  sport   2.00   2.00   1.20   0.70   0.50

The planner of this branch takes the lowest of the lead MPC, the cruise law and the model; the ceiling joins that list
as one more candidate, so it only ever lowers an acceleration and never touches a brake request (every line is > 0).
Without a valid switch reading (car without the signals, no carStateSP yet) there is no ceiling.
A switch change moves the ceiling at RATE, not in a step.

Eco with the hybrid's engine stopped (owner 2026-12-17, tncr1's battery-first line unchanged): wheel power is kept
under the ~11-14 kW at which a Corolla hybrid starts its engine (30 Corolla Cross rlogs 2026-09, not dependent on
the state of charge): 60 km/h 0.25, 70 km/h 0.16, 80 km/h 0.12. Once the engine runs there is nothing to save and the
ordinary eco line is back. Normal and sport never use it. A change between the two eco lines also moves at RATE.

Not ported from tncr1's accel controller: the eco lead pull-away boost and the cruise deceleration schedules.
"""
import numpy as np

ECO, NORMAL, SPORT = 0, 1, 2
MAX_ACCEL_BP = [0., 3., 12., 24., 36.]  # m/s
MAX_ACCEL = {
  ECO:    [1.65, 1.40, 0.45, 0.20, 0.15],
  NORMAL: [1.95, 1.80, 0.70, 0.36, 0.25],
  SPORT:  [2.00, 2.00, 1.20, 0.70, 0.50],
}
ECO_ENGINE_OFF = 3  # internal line id: eco while the engine is stopped
ECO_ENGINE_OFF_BP = [0., 3., 12., 16.67, 19.44, 22.22, 24., 36.]  # m/s
ECO_ENGINE_OFF_MAX_ACCEL = [1.85, 1.55, 0.35, 0.25, 0.16, 0.12, 0.08, 0.06]
RATE = 1.0  # m/s^3: how fast the ceiling moves when the switch changes


def max_accel(profile: int, v_ego: float) -> float:
  if profile == ECO_ENGINE_OFF:
    return float(np.interp(max(0.0, v_ego), ECO_ENGINE_OFF_BP, ECO_ENGINE_OFF_MAX_ACCEL))
  return float(np.interp(max(0.0, v_ego), MAX_ACCEL_BP, MAX_ACCEL[profile]))


class AccelProfile:
  def __init__(self, dt: float, no_ceiling: float):
    self.dt = dt
    self.no_ceiling = no_ceiling
    self.profile = NORMAL
    self.valid = False
    self.cap = no_ceiling

  def update(self, valid: bool, profile: int, v_ego: float, engine_off: bool = False) -> float:
    if not valid or profile not in MAX_ACCEL:
      self.valid, self.cap = False, self.no_ceiling
      return self.cap
    if profile == ECO and engine_off:
      profile = ECO_ENGINE_OFF
    target = max_accel(profile, v_ego)
    if not self.valid or profile == self.profile:
      self.cap = target                       # the same line: follow it exactly
    else:                                     # the switch changed: go to the new line at RATE
      self.cap = float(np.clip(target, self.cap - RATE * self.dt, self.cap + RATE * self.dt))
      if abs(self.cap - target) > 1e-6:
        self.valid = True
        return self.cap
    self.valid, self.profile = True, profile
    return self.cap
