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
   curve, not while the driver steers, signals or changes lane (2026-12-20: the inside line alone is enough when the
   lane width is remembered, see the constants). Route 00000055 21:25 is the reason for those
   conditions: there the tncr1 low-speed centering pushed 0.36 m/s^2 on lines seen at 0.1-0.5 and the car left the
   lane on the outside. When a condition drops, the correction fades instead of stepping.
"""
import numpy as np

from openpilot.common.constants import CV

TIGHT_A_BP = [0.8, 1.5]                                  # m/s^2 requested
TIGHT_FRAC_V = [0.0, 0.06]
TIGHT_V_BP = [60. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS]    # full below 60 km/h, none from 80
TIGHT_V_V = [1.0, 0.0]

MIN_PROB = 0.7           # a lane line that is trusted
WIDTH_RANGE = (2.8, 4.2)  # m
# Owner 2026-12-30, bookmark 22:38:58 (route 000000bf, Lebowski, 77 km/h, a left bend asking 0.45-0.76 m/s^2): "it
# went towards the inside line - why did the centring seem to be off there?" The camera sat 0.10-0.16 m inside for
# 10 s (left line at 1.38-1.48 m) and nothing acted: the request was below CURVE_A_BP (0.5-0.8, a share of 0.33),
# the speed was at the end of V_BP (60-80, a share of 0.15), the offset inside DEADBAND (0.20), and StraightCentre
# was fading out too (70-80 km/h, 0.3-0.6 m/s^2). And a050b5174 the evening before had made the OUTSIDE side act from
# 0.10 m and taken bias out of the firm requests without a counterpart here: routes be / bf (the first with it), inside
# offset (median, left / right): 70-80 km/h 0.5-0.8 m/s^2 +0.08 / +0.08 m, 60-70 km/h 1.3-2.5 +0.14 / +0.14,
# 50-60 km/h 1.3-2.5 +0.09 / +0.21; from 80 km/h -0.04 .. +0.04 (centred). So the inside side gets the same reach as
# the outside one: from 0.10 m, from where StraightCentre lets go (0.3-0.6 m/s^2), and up to 80 km/h (fading to 90).
CURVE_A_BP = [0.3, 0.6]  # m/s^2: no position feedback on straights (StraightCentre's part), full from 0.6
CURVE_A_V = [0.0, 1.0]
V_BP = [25. * CV.KPH_TO_MS, 30. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS, 90. * CV.KPH_TO_MS]
V_V = [0.0, 1.0, 1.0, 0.0]
DEADBAND = 0.10          # m towards the inside that is left alone (as RELIEF_BP[0] on the outside)
HOLD_T = 0.5             # s the conditions must have held
TAU = 0.6                # s, in and out

# Owner 2026-12-20, impala v1.3 (runs as the big model): "it presses the inside line in places, especially LEFT curves
# at about 40 km/h" - five of his six moving bookmarks are left curves at 33-45 km/h with the camera 0.63-0.86 m from
# the left line (half the car is 0.91 m), mostly the second half of an S-bend in a 3.1 m lane. Routes 00000079-7c,
# inside offset in curves of 0.8-1.5 m/s^2, left / right: 0.55 / 0.11 m at 30-37 km/h, 0.36 / 0.10 at 37-45, 0.18 /
# 0.13 at 45-60, 0.14 / 0.06 at 60-80 (the car also sits 0.11-0.17 m left on straights below 60 km/h, which adds to
# the cut in a left curve and hides it in a right one). With every adjustment off (02e9c728f4) it was 0.53 / 0.28 m at
# 60-80 km/h, about 0.035 m per 1 % of turn-in. The pull-out did not catch the slow left curves for two reasons, both
# changed here on his "do it":
# 1. It needed BOTH lines. In a slow curve the OUTSIDE line is seen badly (median probability 0.40 at 30-37 km/h,
#    0.58 at 37-45 in left curves) so it could act only 19 % / 32 % of the time there (71 % at 45-60, 97 % above 80).
#    Now the inside line alone is enough, with the lane width remembered from when both lines were last trusted
#    (filtered, valid for WIDTH_KEEP_T). No remembered width -> no correction, as before.
# 2. It was weak: 0.25 m/s^2 per metre gave 0.09 m/s^2 (6 %) at 0.55 m inside. Now 0.6 per metre, capped at 0.45
#    m/s^2 and at 25 % of the request.
GAIN = 0.6               # m/s^2 taken off per metre beyond the deadband
CAP = 0.45               # m/s^2
CAP_FRAC = 0.25          # and never more than this share of the request
WIDTH_TAU = 1.0          # s, filter on the remembered lane width
WIDTH_KEEP_T = 10.0      # s the remembered width may be used after both lines were last trusted


def tightness_bias(desired_curvature: float, v_ego: float) -> float:
  """extra outward fraction for a tight, slow curve (0 .. 0.06)"""
  a = abs(desired_curvature) * v_ego ** 2
  return float(np.interp(a, TIGHT_A_BP, TIGHT_FRAC_V) * np.interp(v_ego, TIGHT_V_BP, TIGHT_V_V))


class InsidePullOut:
  def __init__(self, dt: float):
    self.dt = dt
    self.ok_t = 0.0
    self.corr = 0.0  # m/s^2 taken off the magnitude of the request, >= 0
    self.width = None  # m, lane width from when both lines were trusted
    self.width_age = WIDTH_KEEP_T

  def target(self, desired_curvature: float, v_ego: float, model_v2) -> float | None:
    """m/s^2 to take off, or None when the lane lines cannot be trusted right now"""
    self.width_age += self.dt
    if model_v2 is None or len(model_v2.laneLines) < 4 or len(model_v2.laneLineProbs) < 4:
      return None
    left, right = model_v2.laneLines[1], model_v2.laneLines[2]
    if len(left.y) == 0 or len(right.y) == 0:
      return None
    p_left, p_right = model_v2.laneLineProbs[1], model_v2.laneLineProbs[2]
    d_left, d_right = -left.y[0], right.y[0]
    a = desired_curvature * v_ego ** 2
    if min(p_left, p_right) >= MIN_PROB:
      width = d_left + d_right
      if not WIDTH_RANGE[0] < width < WIDTH_RANGE[1]:
        return None
      self.width = width if self.width is None or self.width_age >= WIDTH_KEEP_T else \
        self.width + (width - self.width) * min(self.dt / WIDTH_TAU, 1.)
      self.width_age = 0.0
      left_of_centre = (d_right - d_left) / 2.
      inside = left_of_centre if a < 0. else -left_of_centre   # a left curve has negative curvature: left = inside
    else:
      # the outside line is not seen well enough: the inside line and the remembered lane width
      p_in, d_in = (p_left, d_left) if a < 0. else (p_right, d_right)
      if p_in < MIN_PROB or self.width is None or self.width_age >= WIDTH_KEEP_T or not 0. < d_in < self.width:
        return None
      inside = self.width / 2. - d_in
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


# Owner 2026-12-28, route 000000a9 22:59 (bookmark, big model, ALKA only): "this long left curve should be driven at 55
# on the dash and centred; this time the car was on the OUTSIDE and the steering felt short of torque - maybe the
# system corrects outwards too much". It does. The curve has a radius of 72 m (circle fit on the GPS track) and was
# found in six routes by position and heading; camera from the lane centre over the same 19-20 s, true / dash speed:
#   09-25 tncr18 47.6 / 53.5 km/h  0.95 m inside     11-28 dpcr  48.9 / 54.9  0.87 m inside
#   09-26 tncr18 47.4 / 53.3       0.93 m inside     12-17 tncrb 44.9 / 50.7  1.25 m inside
#   11-09 dpcr   49.7 / 55.9       0.39 m inside     12-28 tncrb 46.2 / 52.1  0.30 m OUTSIDE, up to 0.61 m
# On 12-28 the right line came to 0.93 m from the camera (half the car is 0.91 m) and the car swung out and back three
# times, period about 6.5 s, the torque peaking at 0.86-0.96 of the limit on every pull back. The request sent was 89 %
# of the model's (speed schedule 5.5 % + tightness_bias 6 %); on 12-17 it was 95 %. The two fractions were measured on
# models that cut the inside and they do not look at where the car is.
# OutsideRelief: when the camera is measured towards the OUTSIDE of the curve, the outward fractions are given back in
# proportion - none within RELIEF_BP[0], all of them from RELIEF_BP[1]. It never asks for more than the model itself
# does, so it cannot turn the car in beyond the model's own line, and in the middle or on the inside it does nothing
# (the pull-out above keeps working there). Same trust conditions as the pull-out; in that curve the INSIDE line was
# the badly seen one (0.33-0.58) and the outside line was good (0.83-0.94), so the outside line alone is enough when
# the lane width is remembered.
#
# Owner 2026-12-30, bookmark 20:19:28 (route 000000bb, Lebowski, 91 km/h true / about 100 on the dash, a long right
# bend): "this right bend ran towards the outside - maybe the outward correction has to go under Lebowski?" The model
# asked 1.6 m/s^2, 85 % of it was sent (speed schedule 15.5 % from 90 km/h), the car sat 0.12-0.19 m outside for 8 s
# with 0.4-0.6 of the torque limit, and the relief never began (below 0.20 m). Lebowski since 12-28, qlogs, both lines
# trusted, hands off, steady, offset towards the INSIDE (median) at 80-100 km/h: 0.3-0.8 m/s^2 -0.02 .. +0.02 m (centred),
# 0.8-1.3 +0.03 / -0.08, 1.3-2.5 -0.07 / -0.11; at 60-80 km/h +0.01 .. +0.06 throughout; at 45-60 km/h and 1.3-2.5
# -0.03 / -0.07. And the three tight bends of 12-28 at 55-67 km/h (request up to 3.1 m/s^2, torque at the limit) ran
# 0.34-0.64 m outside at the widest. So the bias is right for gentle curves and too much as the request grows; taking
# it out altogether would put the gentle curves on the inside (0.03 m per 1 %, see the top). Then: "adjust it to
# whatever is most centred, always, no need to ask again."
# outward_keep(): the share of the outward fractions that is kept, by what the model asks -
#   - fast (fading in from KEEP_V_BP): all of it up to KEEP_A_BP[0], KEEP_FAST at KEEP_A_BP[1] (15.5 % -> 10.9 %
#     at 1.6 m/s^2, about 0.14 m);
#   - any speed: none of it from KEEP_FIRM_BP[1] - where the request is that firm the torque is at its limit and every
#     per cent taken off is lane position lost on the outside.
# And the relief begins nearer the centre, RELIEF_BP 0.20-0.40 -> 0.10-0.30 m: what is left over is closed by where
# the car is measured, in either kind of curve.
KEEP_A_BP = [0.8, 1.6]                                    # m/s^2 the model asks
KEEP_FAST = 0.70
KEEP_V_BP = [80. * CV.KPH_TO_MS, 90. * CV.KPH_TO_MS]      # none of this below 80 km/h, all of it from 90
KEEP_FIRM_BP = [1.8, 2.4]                                 # m/s^2: the bias fades out over this range, at any speed


def outward_keep(model_curvature: float, v_ego: float) -> float:
  """share (0 .. 1) of the outward fractions that is applied to this request"""
  a = abs(model_curvature) * v_ego ** 2
  fast = float(np.interp(v_ego, KEEP_V_BP, [0.0, 1.0]))
  keep = 1.0 - fast * (1.0 - float(np.interp(a, KEEP_A_BP, [1.0, KEEP_FAST])))
  return keep * float(np.interp(a, KEEP_FIRM_BP, [1.0, 0.0]))


# Owner 2026-12-31: "at 55 km/h pull the centring a little to the inside, not too much, to raise what it can corner;
# at 55 only, every other speed stays centred." 55 on the dash is 49.4 km/h true (dial = 1.0677 v + 2.23). His bend
# for this speed (radius 72 m, 12-28) asks 2.6 m/s^2 with the torque at its limit, and there the outward fractions
# are already all given back (KEEP_FIRM_BP), so the lean is its own fraction ADDED to the turn-in: LEAN_FRAC at
# LEAN_V[1], nothing at LEAN_V[0] and LEAN_V[2] (50 and 60 on the dash), in curves only. At about 0.03 m per 1 %
# (top of the file) 3 % would be some 0.09 m; the pull-out still takes over beyond its 0.10 m, so it cannot grow.
# Same day, before driving the 3 %: "it is already very centred now, so I want to start from 1 %" (about 0.03 m).
LEAN_V = [44.4 * CV.KPH_TO_MS, 49.4 * CV.KPH_TO_MS, 54.4 * CV.KPH_TO_MS]
LEAN_FRAC = 0.01
LEAN_A_BP = [0.3, 0.6]     # m/s^2 the model asks: not on straights


def inside_lean(model_curvature: float, v_ego: float) -> float:
  """fraction of the model's request added to the turn-in"""
  a = abs(model_curvature) * v_ego ** 2
  return LEAN_FRAC * float(np.interp(v_ego, LEAN_V, [0.0, 1.0, 0.0])) * float(np.interp(a, LEAN_A_BP, [0.0, 1.0]))


RELIEF_BP = [0.10, 0.30]   # m towards the outside: share of the outward bias given back
RELIEF_V = [0.0, 1.0]


class OutsideRelief:
  def __init__(self, dt: float):
    self.dt = dt
    self.ok_t = 0.0
    self.share = 0.0   # 0 .. 1 of the outward bias given back
    self.width = None  # m, lane width from when both lines were trusted
    self.width_age = WIDTH_KEEP_T

  def target(self, model_curvature: float, v_ego: float, model_v2) -> float | None:
    """share of the bias to give back, or None when the lane lines cannot be trusted right now"""
    self.width_age += self.dt
    if model_v2 is None or len(model_v2.laneLines) < 4 or len(model_v2.laneLineProbs) < 4:
      return None
    left, right = model_v2.laneLines[1], model_v2.laneLines[2]
    if len(left.y) == 0 or len(right.y) == 0:
      return None
    p_left, p_right = model_v2.laneLineProbs[1], model_v2.laneLineProbs[2]
    d_left, d_right = -left.y[0], right.y[0]
    a = model_curvature * v_ego ** 2
    if min(p_left, p_right) >= MIN_PROB:
      width = d_left + d_right
      if not WIDTH_RANGE[0] < width < WIDTH_RANGE[1]:
        return None
      self.width = width if self.width is None or self.width_age >= WIDTH_KEEP_T else \
        self.width + (width - self.width) * min(self.dt / WIDTH_TAU, 1.)
      self.width_age = 0.0
      right_of_centre = (d_left - d_right) / 2.
      outside = right_of_centre if a < 0. else -right_of_centre   # a left curve has negative curvature: right = outside
    else:
      p_out, d_out = (p_right, d_right) if a < 0. else (p_left, d_left)
      if p_out < MIN_PROB or self.width is None or self.width_age >= WIDTH_KEEP_T or not 0. < d_out < self.width:
        return None
      outside = self.width / 2. - d_out
    return float(np.interp(abs(a), CURVE_A_BP, CURVE_A_V) * np.interp(outside, RELIEF_BP, RELIEF_V))

  def update(self, biased_curvature: float, model_curvature: float, v_ego: float, model_v2, allowed: bool) -> float:
    """the biased curvature moved back towards the model's own request by the share that is due"""
    tgt = self.target(model_curvature, v_ego, model_v2) if allowed else None
    self.ok_t = self.ok_t + self.dt if tgt is not None else 0.0
    if tgt is None or self.ok_t < HOLD_T:
      tgt = 0.0
    self.share += (tgt - self.share) * self.dt / TAU
    if self.share <= 0.:
      return biased_curvature
    return biased_curvature + min(self.share, 1.) * (model_curvature - biased_curvature)


# Owner 2026-12-25, Lebowski (1.77 GB big model): "at town and trunk-road speeds it sits a little to the right" (asked
# after the numbers, confirmed by feel, simulation shown, then "yes"). Routes 00000084-91, big model, straights
# (|lat accel| < 0.3), both lines seen, hands off, 19.5 min at 30-70 km/h over 10 routes: the car is right of the lane
# centre by +0.15 m at 30-40 km/h, +0.19 at 40-50, +0.13 at 50-60, +0.11 at 60-70, +0.05 at 70-90, +0.01 above 90;
# the same in every route (+0.12 .. +0.20), lane width and road-edge distance. Not the controller (measured minus
# desired lateral accel +0.002 m/s^2), not this file (it adds 0 on straights), not the camera (Impala sits 0.07 m LEFT
# on the same car). The model's own plan keeps the offset: 3 s ahead it is still 0.73 x the present one.
# StraightCentre: on a straight, a small lateral acceleration towards the lane centre in proportion to the offset
# beyond a deadband. Replay on those traces with the model pulling back by 0.06 / 0.15 / 0.35 m/s^2 per metre:
#   30-50 km/h +0.18 -> +0.08 .. +0.13 m, 50-70 km/h +0.13 -> +0.05 .. +0.08, 70-90 and 90+ unchanged;
#   time more than 0.30 m right at 30-50 km/h 26.7 % -> 13.5 %, left 4.8 % -> 4.0 %; median correction 0.006 m/s^2.
# 0.5 per metre / 0.15 gave +0.05 .. +0.11; 0.8 / 0.20 began to swing (large offsets on both sides up) - not used.
# Same trust conditions as the pull-out, both lines required; fades out in a curve, where the pull-out works.
STRAIGHT_GAIN = 0.3                # m/s^2 per metre beyond the deadband
STRAIGHT_DEADBAND = 0.05           # m
STRAIGHT_CAP = 0.10                # m/s^2 (about 1.3 deg of steering wheel at 45 km/h)
STRAIGHT_A_BP = [0.3, 0.6]         # m/s^2 requested: all of it on a straight, none in a curve
STRAIGHT_A_V = [1.0, 0.0]
STRAIGHT_V_BP = [25. * CV.KPH_TO_MS, 30. * CV.KPH_TO_MS, 70. * CV.KPH_TO_MS, 80. * CV.KPH_TO_MS]
STRAIGHT_V_V = [0.0, 1.0, 1.0, 0.0]
STRAIGHT_TAU = 0.6                 # s, filter on the measured offset
STRAIGHT_JERK = 0.3                # m/s^3


class StraightCentre:
  def __init__(self, dt: float):
    self.dt = dt
    self.ok_t = 0.0
    self.offset = None  # m, filtered, positive = car right of the lane centre
    self.corr = 0.0     # m/s^2 added, positive = to the right

  def measure(self, model_v2) -> float | None:
    """the car's offset from the lane centre (positive = right), or None when the lines cannot be trusted"""
    if model_v2 is None or len(model_v2.laneLines) < 4 or len(model_v2.laneLineProbs) < 4:
      return None
    left, right = model_v2.laneLines[1], model_v2.laneLines[2]
    if len(left.y) == 0 or len(right.y) == 0 or min(model_v2.laneLineProbs[1], model_v2.laneLineProbs[2]) < MIN_PROB:
      return None
    d_left, d_right = -left.y[0], right.y[0]
    if not WIDTH_RANGE[0] < d_left + d_right < WIDTH_RANGE[1]:
      return None
    return (d_left - d_right) / 2.

  def update(self, desired_curvature: float, v_ego: float, model_v2, allowed: bool) -> float:
    """the desired curvature with the straight-line centring added"""
    meas = self.measure(model_v2) if allowed else None
    self.ok_t = self.ok_t + self.dt if meas is not None else 0.0
    tgt = 0.0
    if meas is None:
      self.offset = None
    else:
      self.offset = meas if self.offset is None else self.offset + (meas - self.offset) * self.dt / STRAIGHT_TAU
      if self.ok_t >= HOLD_T:
        scale = float(np.interp(abs(desired_curvature) * v_ego ** 2, STRAIGHT_A_BP, STRAIGHT_A_V) *
                      np.interp(v_ego, STRAIGHT_V_BP, STRAIGHT_V_V))
        beyond = self.offset - float(np.clip(self.offset, -STRAIGHT_DEADBAND, STRAIGHT_DEADBAND))
        tgt = -scale * float(np.clip(STRAIGHT_GAIN * beyond, -STRAIGHT_CAP, STRAIGHT_CAP))
    self.corr += float(np.clip(tgt - self.corr, -STRAIGHT_JERK * self.dt, STRAIGHT_JERK * self.dt))
    if self.corr == 0. or v_ego < 1.:
      return desired_curvature
    return desired_curvature + self.corr / v_ego ** 2


# Owner 2026-12-30, bookmark 22:17:25 (route 000000bf, Lebowski, 68 km/h, a straight elevated road): "the car ahead
# left for the off-ramp and my car, with no blinker, left the lane after it - that is not right, how to correct it?"
# The model's path went where the lead went: at 40 m it pointed 0.36-0.70 m right of the lane centre while the model
# saw the lead 0.5-1.0 m right, with both lines still seen (22:17:16.4: 0.86 / 0.90, path 0.63 m off the centre),
# 1.2 s before its request turned (+0.38 m/s^2 for 1.5 s). Then both lines vanished (0.27 / 0.05) for 2 s, the car
# ended 1.0 m right, 0.6 m from the line, and the owner pulled it back.
# LeadFollowGuard: on a straight lane with both lines trusted and a lead that sits off the lane centre, what the
# model's path at GUARD_L leans to the lead's side beyond GUARD_DB is taken off the request (2 * excess / L^2, the
# curvature that makes that difference at L). Once it has acted and the lines go, the model's request is held within
# GUARD_HOLD_A of the last guarded value for GUARD_HOLD_T - a fork is exactly where the lines go. Not with a blinker,
# the driver's hand on the wheel or a lane change (the caller's 'allowed'): following the lead out on purpose is his
# to signal. Not in a curve (GUARD_LANE_A): before that condition the replay acted 4 times in curves of 1.2-2.2 m/s^2.
# Replay over every rlog of 12-29 / 12-30 (123 min within the conditions, 31 min with a lead and trusted lines): it
# acted 7 times; six of them <= 0.5 s, <= 0.08 m/s^2, under 0.01 m; and at 22:17:16 for 2.9 s, up to 0.41 m/s^2 -
# open loop the model's request moves the car 0.45 m right in 3 s, the guarded one -0.09 m. One real event only, and
# there the lines were trusted for just 0.75 s after the path left: a fork whose lines go sooner is not caught.
GUARD_L = 40.0                     # m ahead
GUARD_XS = (0.0, 20.0, 40.0, 60.0)  # m: where the lane centre is read
GUARD_DB = 0.30                    # m the path may lean off the lane centre at GUARD_L
GUARD_LEAD_OFF = (0.30, 2.0)       # m: the lead's offset from the lane centre that counts
GUARD_LEAD_PROB = 0.5
GUARD_LEAD_X = (10.0, 80.0)        # m
GUARD_LANE_A = 0.4                 # m/s^2: the lane's own bend (centre line, second difference) below this = straight
GUARD_DEV_MAX = 2.0                # m: beyond this the reading is not believed
GUARD_V_BP = [50. * CV.KPH_TO_MS, 60. * CV.KPH_TO_MS]
GUARD_HOLD_T = 2.5                 # s after the last trusted reading that acted
GUARD_HOLD_A = 0.10                # m/s^2 the model's request may leave the held value by
GUARD_RELEASE = 0.3                # m/s^3: after GUARD_HOLD_T that band widens at this rate (no step when it ends)


class LeadFollowGuard:
  def __init__(self, dt: float):
    self.dt = dt
    self.frame = None
    self.trusted = False
    self.excess = 0.0   # m, signed: what the path leans to the lead's side beyond the dead band (+ = right)
    self.lane_k = 0.0   # 1/m: the lane's own curvature
    self.holding = False
    self.hold_t = 0.0
    self.k_ref = 0.0

  def _read(self, model_v2) -> None:
    """from one model frame: are the lines trusted, and how far the path leans after an off-centre lead"""
    self.trusted, self.excess = False, 0.0
    if len(model_v2.laneLines) < 4 or len(model_v2.laneLineProbs) < 4 or len(model_v2.position.x) < 2:
      return
    left, right = model_v2.laneLines[1], model_v2.laneLines[2]
    if len(left.x) < 2 or len(right.x) < 2 or min(model_v2.laneLineProbs[1], model_v2.laneLineProbs[2]) < MIN_PROB:
      return
    ctr = (np.interp(GUARD_XS, left.x, left.y) + np.interp(GUARD_XS, right.x, right.y)) / 2.
    if not WIDTH_RANGE[0] < float(np.interp(0., right.x, right.y) - np.interp(0., left.x, left.y)) < WIDTH_RANGE[1]:
      return
    self.trusted = True
    self.lane_k = abs(float(ctr[2] - 2. * ctr[1] + ctr[0])) / (GUARD_XS[1] - GUARD_XS[0]) ** 2
    if len(model_v2.leadsV3) == 0:
      return
    lead = model_v2.leadsV3[0]
    if lead.prob <= GUARD_LEAD_PROB or len(lead.x) == 0 or not GUARD_LEAD_X[0] < lead.x[0] < GUARD_LEAD_X[1]:
      return
    lead_off = float(lead.y[0] - np.interp(lead.x[0], GUARD_XS, ctr))
    dev = float(np.interp(GUARD_L, model_v2.position.x, model_v2.position.y) - np.interp(GUARD_L, GUARD_XS, ctr))
    if GUARD_DB < abs(dev) < GUARD_DEV_MAX and GUARD_LEAD_OFF[0] < abs(lead_off) < GUARD_LEAD_OFF[1] and dev * lead_off > 0.:
      self.excess = float(np.sign(dev) * (abs(dev) - GUARD_DB))

  def update(self, curvature: float, model_curvature: float, v_ego: float, model_v2, allowed: bool) -> float:
    """the curvature with the lean after the lead taken off (model frame: + y and + curvature are both to the right)"""
    w = float(np.interp(v_ego, GUARD_V_BP, [0.0, 1.0]))
    if not allowed or model_v2 is None or w <= 0.:
      self.holding, self.frame = False, None
      return curvature
    frame = getattr(model_v2, 'frameId', None)
    if frame is None or frame != self.frame:
      self.frame = frame
      self._read(model_v2)
    if self.trusted:
      if self.excess != 0. and self.lane_k * v_ego ** 2 < GUARD_LANE_A:
        corr = -2. * self.excess / GUARD_L ** 2 * w
        self.holding, self.hold_t, self.k_ref = True, GUARD_HOLD_T, model_curvature + corr
        return curvature + corr
      self.holding = False   # lines trusted and nothing to take off: over
      return curvature
    if self.holding:   # it acted and the lines are gone: the request stays near what it was, then is let go at a rate
      self.hold_t -= self.dt
      lim = (GUARD_HOLD_A + GUARD_RELEASE * max(-self.hold_t, 0.)) / max(v_ego, 1.) ** 2
      if self.hold_t <= 0. and abs(model_curvature - self.k_ref) <= lim:
        self.holding = False
        return curvature
      return curvature + float(np.clip(model_curvature, self.k_ref - lim, self.k_ref + lim)) - model_curvature
    return curvature
