# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Keeping the car centred in curves while the BIG model drives (owner 2026-12-18: "not 'outward bias' - the car has to
stay centred in curves"; numbers shown, then "do all of it").

What the big model does on its own, 196 rlogs of 2026-12-17 (both lane lines seen above 0.7, no driver torque, no
blinker; offset of the camera from the lane centre towards the INSIDE of the curve, median):

  speed        lat accel 0.3-0.8   0.8-1.5     1.5-3.0 m/s^2
  30-45 km/h        +0.20 m        +0.76 m     +1.47 m
  45-60 km/h        +0.04          +0.27       +0.79
  60-80 km/h        +0.09          +0.12        -
  80+   km/h         0.00          +0.05        -            straights +0.01 m

(with the speed-scheduled bias of curve_bias.py and, that night, the x1.12 feed-forward gain that cancelled it below
60 km/h). At 60-80 km/h and 0.8-1.5 m/s^2 the offset was +0.41 m without any bias and +0.12 m with 9 %: about 0.03 m
per 1 %. Fast curves and straights are centred; slow tight curves are not.

Two parts, both only ever REDUCE the turn-in (they move the car towards the outside of the curve, never inwards):

1. tightness_bias(): an extra fraction on top of the speed schedule that grows with the requested lateral
   acceleration, below 60 km/h (fading out to 80): 0 up to 0.8 m/s^2, 6 % at 1.5 m/s^2 and above. A first step: the
   prediction from the number above is uncertain at low speed and too much would put the car on the outside - in a
   right curve that is the oncoming lane.

2. InsidePullOut: feedback on the measured position. When the camera sits more than DEADBAND towards the inside,
   lateral acceleration is taken off in proportion, up to a cap. It closes on its own as the car moves out. It acts
   only when it can trust what it reads: both lane lines above MIN_PROB for HOLD_T, a plausible lane width, in a
   curve, not while the driver steers, signals or changes lane. Route 00000055 21:25 is the reason for those
   conditions: there the tncr1 low-speed centering pushed 0.36 m/s^2 on lines seen at 0.1-0.5 and the car left the
   lane on the outside. When a condition drops, the correction fades instead of stepping.
"""
import numpy as np

from openpilot.common.constants import CV

TIGHT_A_BP = [0.8, 1.5]                                  # m/s^2 requested
TIGHT_FRAC_V = [0.0, 0.06]
TIGHT_V_BP = [60. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS]    # full below 60 km/h, none from 80
TIGHT_V_V = [1.0, 0.0]

MIN_PROB = 0.7           # both lane lines
WIDTH_RANGE = (2.8, 4.2)  # m
CURVE_A_BP = [0.5, 0.8]  # m/s^2: no position feedback on straights and gentle bends, full from 0.8
CURVE_A_V = [0.0, 1.0]
V_BP = [25. * CV.KPH_TO_MS, 30. * CV.KPH_TO_MS, 60. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS]
V_V = [0.0, 1.0, 1.0, 0.0]
DEADBAND = 0.20          # m towards the inside that is left alone
GAIN = 0.25              # m/s^2 taken off per metre beyond the deadband
CAP = 0.30               # m/s^2
CAP_FRAC = 0.15          # and never more than this share of the request
HOLD_T = 0.5             # s the conditions must have held
TAU = 0.6                # s, in and out


def tightness_bias(desired_curvature: float, v_ego: float) -> float:
  """extra outward fraction for a tight, slow curve (0 .. 0.06)"""
  a = abs(desired_curvature) * v_ego ** 2
  return float(np.interp(a, TIGHT_A_BP, TIGHT_FRAC_V) * np.interp(v_ego, TIGHT_V_BP, TIGHT_V_V))


class InsidePullOut:
  def __init__(self, dt: float):
    self.dt = dt
    self.ok_t = 0.0
    self.corr = 0.0  # m/s^2 taken off the magnitude of the request, >= 0

  def target(self, desired_curvature: float, v_ego: float, model_v2) -> float | None:
    """m/s^2 to take off, or None when the lane lines cannot be trusted right now"""
    if model_v2 is None or len(model_v2.laneLines) < 4 or len(model_v2.laneLineProbs) < 4:
      return None
    left, right = model_v2.laneLines[1], model_v2.laneLines[2]
    if len(left.y) == 0 or len(right.y) == 0:
      return None
    if min(model_v2.laneLineProbs[1], model_v2.laneLineProbs[2]) < MIN_PROB:
      return None
    d_left, d_right = -left.y[0], right.y[0]
    if not WIDTH_RANGE[0] < d_left + d_right < WIDTH_RANGE[1]:
      return None
    a = desired_curvature * v_ego ** 2
    left_of_centre = (d_right - d_left) / 2.
    inside = left_of_centre if a < 0. else -left_of_centre   # a left curve has negative curvature: left = inside
    scale = float(np.interp(abs(a), CURVE_A_BP, CURVE_A_V) * np.interp(v_ego, V_BP, V_V))
    return scale * min(GAIN * max(inside - DEADBAND, 0.), CAP, CAP_FRAC * abs(a))

  def update(self, desired_curvature: float, v_ego: float, model_v2, allowed: bool) -> float:
    """the desired curvature with the pull-out applied"""
    tgt = self.target(desired_curvature, v_ego, model_v2) if allowed else None
    self.ok_t = self.ok_t + self.dt if tgt is not None else 0.0
    if tgt is None or self.ok_t < HOLD_T:
      tgt = 0.0
    self.corr += (tgt - self.corr) * self.dt / TAU
    a = desired_curvature * v_ego ** 2
    if self.corr <= 0. or abs(a) < 1e-6 or v_ego < 1.:
      return desired_curvature
    take = min(self.corr, abs(a))  # never past straight ahead
    return desired_curvature * (1. - take / abs(a))
