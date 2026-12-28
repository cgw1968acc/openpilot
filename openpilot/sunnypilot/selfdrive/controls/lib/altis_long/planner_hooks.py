# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The planner side of the Altis Hybrid's longitudinal modules, in the order dppb's planner ran them:
  the cruise target:   CurveSpeed (slows a little before a sharp bend), before the set-speed deceleration
  the chosen target:   StopApproach (the stop behind a standing lead: one slope worked back from the stop point)
                       -> FollowGap (follows 1 m closer below 39 km/h) -> UrgentBrake (a lead that brakes hard)
One instance per planner, created only for the Altis (LongitudinalPlannerSP).
"""
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.curve_speed import CurveSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.follow_gap import FollowGap
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.stop_approach import StopApproach
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.tncr1_long.long_ext import LeadView
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.urgent_brake import UrgentBrake


class AltisPlanner:
  def __init__(self, dt: float):
    self.curve_speed = CurveSpeed(dt)
    self.stop_approach = StopApproach(dt)
    self.follow_gap = FollowGap(dt)
    self.urgent_brake = UrgentBrake(dt)

  def v_cruise(self, model_v2, v_ego: float, v_cruise: float) -> float:
    return self.curve_speed.update(model_v2, v_ego, v_cruise)

  def a_target(self, a_target: float, v_ego: float, lead, off: bool, experimental: bool, a_ego: float) -> float:
    lead = LeadView(lead)  # dppb's modules read `status`, this branch's `present`: the view has both
    a_target = self.stop_approach.update(v_ego, lead, a_target, off, experimental, a_ego)
    a_target = self.follow_gap.update(v_ego, lead, a_target, off)
    return self.urgent_brake.update(v_ego, lead, a_target, off)
