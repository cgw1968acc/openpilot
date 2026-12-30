# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The follow distance of the three settings (owner 2026-12-30, second version the same evening):
  "far 70 m at 110 km/h and 25 m at 40; standard 55 m at 110 and 21 m at 40; near 40 m at 110 and 18 m at 40. Below
  40 km/h each keeps the time gap it has at 40."
(first version: only far, 70 m at 110 and 20 m at 40, standard below 40.)

Behind a lead at the same speed the MPC keeps t_follow * v + STOP_DISTANCE (6 m). The base has 1.45 s for relaxed and
standard and 1.25 s for aggressive: 20.1 / 20.1 / 18.2 m at 40 km/h on the dash and 46.5 / 46.5 / 41.0 m at 110. The
gap he names is a straight line over speed between the two points; the time gap that gives it is
(gap - STOP_DISTANCE) / v:
            40      60      80      110 km/h on the dash
  far      1.95    2.11    2.20    2.29 s
  standard 1.54    1.64    1.70    1.75 s
  near     1.23    1.23    1.22    1.22 s
Below 40 the value at 40 is kept (so the gap shrinks towards 6 m with the speed, as it always did), above 110 the
value at 110. His speeds are the dash's; the Cross shows 1.0677 * true + 2.53, so 40 / 110 are 35.1 / 100.7 km/h true.

(tncr had a distance added to the obstacle instead, long_mpc_ext 9fdae44e9 / 362ee4ad5; not ported.)
"""
from openpilot.cereal import log
from openpilot.common.constants import CV

STOP_DISTANCE = 6.0                    # m, long_mpc's own
V_LO = 35.1 * CV.KPH_TO_MS             # m/s true = 40 km/h on the dash
V_HI = 100.7 * CV.KPH_TO_MS            # m/s true = 110 km/h on the dash
P = log.LongitudinalPersonality
GAPS = {                               # m at V_LO, m at V_HI
  P.relaxed: (25.0, 70.0),
  P.standard: (21.0, 55.0),
  P.aggressive: (18.0, 40.0),
}


def follow_t(t_follow: float, personality, v_ego: float) -> float:
  """the time gap of this setting at this speed (the given one for a setting that is not in the table)"""
  if personality not in GAPS:
    return t_follow
  lo, hi = GAPS[personality]
  v = min(max(v_ego, V_LO), V_HI)
  gap = lo + (hi - lo) * (v - V_LO) / (V_HI - V_LO)
  return (gap - STOP_DISTANCE) / v
