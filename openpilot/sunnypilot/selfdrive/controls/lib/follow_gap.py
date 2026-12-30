# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The far follow setting (owner 2026-12-30: "following in the far mode I want 70 m to the lead at 110 km/h and 20 m at
40 km/h, interpolated in between; below 40 km/h the same as the standard mode").

On this base the relaxed and the standard personality are the same 1.45 s. Behind a lead at the same speed the MPC
keeps t_follow * v + STOP_DISTANCE (6 m): 20.1 m at 40 km/h on the dash, 46.5 m at 110. So the standard gap already is
his 20 m at 40, and the far setting only has to open from there: the gap he named is a straight line over speed, and
the time gap that gives it is (gap - STOP_DISTANCE) / v - 1.45 s at 40 rising to 2.29 s at 110, kept there above.
His speeds are the dash's; the Cross shows 1.0677 * true + 2.53, so 40 / 110 on the dash are 35.1 / 100.7 km/h true.

Only the relaxed personality is touched; standard and aggressive get the value they are given back unchanged. (tncr
had this as a distance added to the obstacle, long_mpc_ext 9fdae44e9: +0 m at 60 km/h .. +20 m at 130; not ported.)
"""
from openpilot.cereal import log
from openpilot.common.constants import CV

STOP_DISTANCE = 6.0                    # m, long_mpc's own
FAR_V_LO = 35.1 * CV.KPH_TO_MS         # m/s true = 40 km/h on the dash
FAR_V_HI = 100.7 * CV.KPH_TO_MS        # m/s true = 110 km/h on the dash
FAR_GAP_LO = 20.0                      # m at FAR_V_LO
FAR_GAP_HI = 70.0                      # m at FAR_V_HI


def far_follow_t(t_follow: float, personality, v_ego: float) -> float:
  """the time gap for this speed: the given one, or the far setting's when the relaxed personality is chosen"""
  if personality != log.LongitudinalPersonality.relaxed or v_ego <= FAR_V_LO:
    return t_follow
  v = min(v_ego, FAR_V_HI)
  gap = FAR_GAP_LO + (FAR_GAP_HI - FAR_GAP_LO) * (v - FAR_V_LO) / (FAR_V_HI - FAR_V_LO)
  return max(t_follow, (gap - STOP_DISTANCE) / v)   # never closer than the standard gap
