# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Which lateral tune is in force: the tncr1 one for the small model, the model's own line for the big one.

Owner 2026-12-18: "Make this version like tncr1: without the big model it should steer like tncr1 / dpcr; with the big
model, the big model leads. With the big model the car still has to stay centred in curves."

The tncr1 corrections (lateral_path/: lane centering, low-speed centering, trim, straight hold, turn-exit limit,
curvature shaping, highway plan curvature, low-speed feed-forward gain) were tuned on the small model and the owner
was satisfied with them there. With the big model they pushed the car over the outside line (route 00000055
2026-12-17 21:25), so there only the speed-scheduled curve bias stays, as the first tool for centring in curves.

modelV2.big says which model produced the plan in use. It can change while driving: the big model fails and the small
one takes over, or the big one is reloaded. The weight therefore moves over FADE_T instead of jumping, so the
corrections come in and go out without a step in the steering request; while lateral control is off it follows at
once. 1.0 = small model (tncr1 tune), 0.0 = big model.
"""
FADE_T = 2.0  # s from one tune to the other

# Owner 2026-12-20 (impala v1.3, low-speed curves good, but the car sat on the LEFT lane line at several bookmarks and
# almost never on the right one): "could that come from the centring adjustments we made? Before any analysis I want
# to remove all centring adjustments and observe; route analysis when I am home." So everything that moves the model's
# line is off for BOTH models until those routes are analysed: the tncr1 correction chain (lane centering, low-speed
# centering, trim, straight hold, curve outward bias, turn-exit limit, plan averaging, curvature jerk cap, highway
# smoothing), the big-model curve bias / tightness bias / inside pull-out, the low-speed feed-forward gain and the
# highway plan curvature. The torque controller gets the model's desired curvature unchanged, as upstream. What stays:
# the controller's own gains (KP schedule, highway friction scale), the lane-change start rate and ModelHandover.
# True restores the tune by model described above.
CENTERING_ON = False


class SmallModelWeight:
  def __init__(self, dt: float):
    self.step = dt / FADE_T
    self.w = 0.0

  def update(self, model_v2, active: bool) -> float:
    if model_v2 is None:
      return self.w  # no model output yet: nothing to decide on
    target = 0.0 if model_v2.big else 1.0
    if not active:
      self.w = target
    elif self.w < target:
      self.w = min(target, self.w + self.step)
    else:
      self.w = max(target, self.w - self.step)
    return self.w


# The first second of a model that has just taken over is not to be trusted (owner 2026-12-18: "make the moment of the
# hand-over smooth too"). When the big model fails, modeld's output pauses 0.95 s and then the small model starts
# cold. Six failures on 2026-12-17, lateral accel requested before -> after: route 00000062 (62 km/h) -0.65 -> 0 ->
# -1.3 -> -2.7 within 0.4 s (peak -4.7), steering output saturated at 1.00 one second later; route 00000064 (96 km/h)
# output 0.83; route 0000005f a sign flip -0.43 -> +0.6. Stock only limits the request to 3.6 m/s^3, and openpilot
# keeps steering for the 3 s of the soft disable that follows.
# So for HANDOVER_T after the model changes while steering, the request may move away from the value in force at no
# more than HANDOVER_JERK, rising to the stock limit at the end. It delays a turn-in that is really needed by the same
# amount; during that time the driver is being told to take over.
HANDOVER_T = [0.0, 1.0, 2.0]        # s since the model changed
HANDOVER_JERK = [0.5, 0.5, 3.6]     # m/s^3 allowed; 3.6 = stock MAX_LATERAL_JERK


class ModelHandover:
  def __init__(self, dt: float):
    self.dt = dt
    self.big = None
    self.t = HANDOVER_T[-1]

  def update(self, new_curvature: float, prev_curvature: float, model_v2, v_ego: float, active: bool) -> float:
    big = bool(model_v2.big)
    if self.big is not None and big != self.big and active:
      self.t = 0.0
    self.big = big
    if not active:
      self.t = HANDOVER_T[-1]
    if self.t >= HANDOVER_T[-1]:
      return new_curvature
    jerk = HANDOVER_JERK[0] if self.t <= HANDOVER_T[1] else \
      HANDOVER_JERK[1] + (HANDOVER_JERK[2] - HANDOVER_JERK[1]) * (self.t - HANDOVER_T[1]) / (HANDOVER_T[2] - HANDOVER_T[1])
    self.t += self.dt
    step = jerk / max(v_ego, 5.0) ** 2 * self.dt
    return min(max(new_curvature, prev_curvature - step), prev_curvature + step)
