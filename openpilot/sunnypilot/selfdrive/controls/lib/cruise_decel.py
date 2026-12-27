# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Deceleration to a lowered set speed, by drive mode (owner 2026-12-17: "the deceleration rate rules for the -5 set
speed, bring all of them over"). tncr1's rules and numbers unchanged (accel_controller.get_cruise_target there).

The planner's cruise law is accel = clip(set speed - speed, a_min, ...): on this branch a flat -0.5 for any gap
above 1.8 km/h. The rules below give the cruise law another target speed (speed + decel) so that it asks for exactly
'decel'; nothing else in the planner changes, the lead MPC and the model still win when they ask for less.

  normal / sport   one CONSTANT decel latched when the gap opens (or the set speed changes again): gap / 3.5 s
                   (sport 3.0 s), never gentler than -0.50 (sport -0.65), never firmer than A_FLOOR -1.2 (tncr1's
                   cruise minimum). More presses = a bigger gap = firmer:  -5 km/h -0.50, -10 km/h -0.79,
                   -15 km/h -1.19 in normal.
  eco              never hurries, whatever the gap or the number of presses; by speed only:
                   >= 70 km/h  pure coasting: the pitch-aware coast accel sin(pitch) * -5.65 - 0.30 (the car neither
                               adds throttle nor regen), clipped to -1.2 .. -0.05
                   60-70 km/h  blend from -0.40 into coasting
                   60 -> 30    -0.40 -> -0.50
                   30 -> 0     -0.50 -> -0.34 (set speed 0: never firmer towards the stop)
                   set speed <= 30 km/h: the coast is never gentler than on the flat (-0.30), so a descent cannot
                   cancel it
  all modes        within 1 s of the target (gap < |decel| * 1 s) the decel eases off proportionally: no overshoot

Not applied: without a valid drive-mode reading, while the set speed is at or above the speed (accelerating or
holding), and during a forced deceleration (the caller's a_min is not the cruise default).
"""
import numpy as np

from openpilot.sunnypilot.selfdrive.controls.lib.accel_profile import ECO, NORMAL, SPORT

RESPONSE_TIME = {NORMAL: 3.5, SPORT: 3.0}     # s to close the gap
MIN_DECEL = {NORMAL: -0.50, SPORT: -0.65}     # m/s^2: the gentlest constant decel
A_FLOOR = -1.2                                # m/s^2: the firmest (tncr1's A_CRUISE_MIN)
ECO_DECEL_BP = [0., 8.33, 16.67, 19.44, 25.0, 33.3]          # m/s (0, 30, 60, 70, 90, 120 km/h)
ECO_DECEL_V = [-0.34, -0.50, -0.40, -0.22, -0.30, -0.40]     # m/s^2; from 70 km/h up only the fallback without a pitch
ECO_COAST_BLEND_BP = [16.67, 19.44]           # m/s: -0.40 at 60 km/h blends into pure coasting by 70 km/h
ECO_COAST_MIN, ECO_COAST_MAX = -1.2, -0.05    # m/s^2: sanity clip on the coast accel
ECO_COAST_FLAT = -0.30                        # m/s^2
ECO_COAST_COMP_SET_MAX = 30.0 / 3.6           # m/s
TAPER_TIME = 1.0                              # s
# Altis Hybrid only (dppb, owner 2026-11-03: "at high speed -5 must slow very smoothly - not lifting off the throttle
# completely but only easing it"): from 80 km/h up, every drive mode, the decel is HIGH_FRAC of the pitch-aware coast
# (-0.15 on the flat), so the PCM keeps some throttle; blended in from the mode's own value between 75 and 80 km/h
HIGH_BP = [75.0 / 3.6, 80.0 / 3.6]            # m/s
HIGH_FRAC = 0.5


def coast_accel(pitch: float) -> float:
  return float(np.sin(pitch) * -5.65 - 0.3)  # openpilot's fit (allow_throttle, compute_coast_accel.py)


class CruiseDecel:
  def __init__(self, high_ease: bool = False):
    self.high_ease = high_ease  # the Altis's eased throttle from 80 km/h up, see HIGH_FRAC
    self.latched: float | None = None
    self.latched_target: float | None = None

  def decel(self, profile: int, v: float, v_target: float, pitch: float | None) -> float | None:
    """the deceleration towards a lower set speed, or None when there is nothing to do"""
    if profile not in (ECO, NORMAL, SPORT) or not np.isfinite(v_target) or v_target < 0.0 or v_target >= v:
      self.latched = self.latched_target = None
      return None
    gap = v_target - v
    if profile == ECO:
      self.latched = self.latched_target = None
      d = float(np.interp(v, ECO_DECEL_BP, ECO_DECEL_V))
      coast = coast_accel(pitch) if pitch is not None else None
      if coast is not None and coast < 0.0:
        coast = float(np.clip(coast, ECO_COAST_MIN, ECO_COAST_MAX))
        if v_target <= ECO_COAST_COMP_SET_MAX:
          coast = min(coast, ECO_COAST_FLAT)
        w = float(np.interp(v, ECO_COAST_BLEND_BP, [0.0, 1.0]))
        low = float(np.interp(min(v, ECO_COAST_BLEND_BP[0]), ECO_DECEL_BP, ECO_DECEL_V))
        d = (1.0 - w) * low + w * coast
    else:
      if self.latched is None or self.latched_target != v_target:
        self.latched = max(min(MIN_DECEL[profile], gap / RESPONSE_TIME[profile]), A_FLOOR)
        self.latched_target = v_target
      d = self.latched
    if self.high_ease:
      coast = float(np.clip(coast_accel(pitch), ECO_COAST_MIN, ECO_COAST_MAX)) if pitch is not None and coast_accel(pitch) < 0.0 else None
      high = HIGH_FRAC * (coast if coast is not None else float(np.interp(v, ECO_DECEL_BP, ECO_DECEL_V)))
      w_high = float(np.interp(v, HIGH_BP, [0.0, 1.0]))
      d = (1.0 - w_high) * d + w_high * high
    return max(d, gap / TAPER_TIME)  # both negative: the gentler one, so the speed lands on the target

  def update(self, valid: bool, profile: int, v: float, v_cruise: float, a_min: float, a_min_default: float,
             pitch: float | None) -> tuple[float, float]:
    """returns (target speed for the cruise law, its a_min)"""
    d = self.decel(profile, v, v_cruise, pitch) if valid and a_min == a_min_default else None
    if d is None:
      if not valid or a_min != a_min_default:
        self.latched = self.latched_target = None
      return v_cruise, a_min
    return v + d, min(a_min, d)
