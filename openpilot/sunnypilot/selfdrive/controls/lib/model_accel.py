# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The driving model's say in the planner's 'lowest wins' list (owner 2026-12-18, Corolla Cross on the chestnut branch:
"at 50 kph it hardly climbs to the set speed any more - is that because it is always experimental mode now? I do not
like that mode" -> numbers -> option B).

The chestnut planner takes min(cruise, lead MPC, model's desired acceleration); the model's term is always in, there is
no chill mode. Rlogs of 2026-12-17, engaged, more than 6 kph below the set speed, no gas: at 45-60 kph the model was
the limiting term 73 % of the time with a plan of +0.03 m/s^2 (the cruise law gave +0.42 when it decided), set speed
24 kph away.

Option B: the model counts when it asks to SLOW DOWN, not when it merely does not want to speed up.
  model accel >= MODEL_BP[1]   the other candidates decide: cruise law, lead MPC, drive-mode acceleration ceiling
                               (accel_profile.py: 0.41 / 0.65 / 1.12 m/s^2 at 50 kph in eco / normal / sport)
  between                      blended towards the lowest of those others, so there is no step where the model takes
                               over (a first cut that blended towards the bare cruise law, +2.0 m/s^2 far below the set
                               speed, moved 6 times as fast as the model did - replay, never driven)
  <= MODEL_BP[0]               the model's value, unchanged
  slowing for a curve          the model's value, fading in over the first CURVE_BP of curve_speed's offset
  model says shouldStop        the model's value, unchanged
  below V_BP[0] (20 kph)       the model's value, unchanged, fading out to V_BP[1] (35 kph): launches, queue creeping and
                               the approach to a stop stay exactly as they were. Replay showed why: at 0-1 kph the
                               model's shouldStop flickers while the others allow +1.7 .. +2.0, a 1.7 m/s^2 step.
The candidate only moves between the model's value and the lowest other candidate: never below the model, and the
plan (lowest of all) can never exceed what cruise, lead and ceiling allow.
"""
import numpy as np

MODEL_BP = [-0.5, 0.2]   # m/s^2 the model asks: full say at -0.5, none from +0.2
CURVE_BP = [-0.25, 0.0]  # m/s^2 of curve offset: full say at -0.25 (0.5 s into curve_speed's ramp)
V_BP = [20. / 3.6, 35. / 3.6]  # m/s: the model has its full say below 20 kph


def model_accel_candidate(a_model: float, a_others: float, curve_offset: float, should_stop: bool, v_ego: float) -> float:
  """a_others = the lowest of the other candidates"""
  if should_stop or a_others <= a_model:
    return a_model
  w = max(float(np.interp(a_model, MODEL_BP, [1.0, 0.0])), float(np.interp(curve_offset, CURVE_BP, [1.0, 0.0])),
          float(np.interp(v_ego, V_BP, [1.0, 0.0])))
  return a_model + (1.0 - w) * (a_others - a_model)
