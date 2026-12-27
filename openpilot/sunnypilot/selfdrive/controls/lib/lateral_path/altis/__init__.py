# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The Corolla Altis Hybrid's lateral tune (tnpbb, owner 2026-12-27: "do it, go on and move the Altis's lateral tuning
to tnpbb").

The modules in this folder are the Altis's from the dragonpilot branch dppb (f22ea58ce), file for file, with only
the import paths changed: lane_centering.py (line mode, PD centring, the learned curve offset), lane_choice.py,
curve_bias.py (the Altis's outward bias table), curve_bias_learn.py (same file on the device as before,
/data/dp_curve_offset_learn.json, so what the car has learned carries over), lane_change_rate.py, lat_engage_soft.py.
Their texts still say "dragonpilot (dppb ...)": that is where each was built and road-tested.

AltisLateral is the order dppb's controlsd ran them in, on the model's desired curvature before the stock curvature
clip:  curve outward bias -> lane centring -> lane-change start rate.
The Cross's chain (lateral_path/corrections.py, big_model_centering.py, model_switch.py, the highway plan curvature
and the torque controller's KP / friction / feed-forward schedules) is not run on the Altis, and nothing in this
folder is created on the Cross: controlsd_ext and latcontrol_torque_ext choose by car_variant.is_altis(CP_SP).
Not moved: dppb's curve_learn_sync (pushing the learned file to GitHub).
"""
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis.curve_bias import apply_curve_outward_bias
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis.lane_centering import LaneCentering, apply_lane_centering as centre_lane
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_path.altis.lane_change_rate import LaneChangeRate


class AltisLateral:
  def __init__(self, dt: float, learn: bool = True):
    self.lane_centering = LaneCentering(dt, learn=learn)
    self.lane_change_rate = LaneChangeRate(dt)

  def update(self, new_desired_curvature: float, prev_desired_curvature: float, model_v2, CS, lat_active: bool,
             from_model: bool, curvature: float) -> float:
    """from_model: the request is the driving model's (not a lateral maneuver plan's), as in dppb's controlsd"""
    if from_model:
      if lat_active:
        new_desired_curvature = apply_curve_outward_bias(new_desired_curvature, CS.vEgo)
      new_desired_curvature = centre_lane(self.lane_centering, new_desired_curvature, model_v2, CS, lat_active, curvature)
    return self.lane_change_rate.update(new_desired_curvature, prev_desired_curvature, model_v2.meta.laneChangeState, CS.vEgo)
