# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
The controls side of the Altis Hybrid's stop, as dppb's controlsd ran it (894c98131):

  before LongControl.update()   Tncr1Long.long_target: the steady-cruise smoother on the plan's target, and
                                LongControl's state from before the update
  after it                      the engage gas onset (in dppb it is the last step inside LongControl.update), then
                                Tncr1Long.long_accel: the stopping controller (the end of the stop, the standstill
                                hold), the creep-stall guard, the lead brake boost and the end-force ceiling;
                                then CreepStop: the soft stop after the driver's gas creep

Owner 2026-12-28 after the first tnpbb drive on the Altis: "dppb's way was ideal, follow that branch". The Altis no
longer comes through the Cross's stop end (stop_end.py: StopEndHold, EndGapTrim, GlideIn, mid_brake_add, CreepStop) -
tnpbb ran it there with three Altis numbers on 2026-12-27 and the stops ended 2.78 / 2.96 / 3.47 m with the real decel
fading over the last two seconds. One instance per controlsd, created only for the Altis.
Not moved: dppb's virtual lead at a stop line in experimental mode (exp_stop_line.py; this branch has stop_line.py on
the planner side).
"""
import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.creep_stop import CreepStop
from openpilot.sunnypilot.selfdrive.controls.lib.altis_long.tncr1_long.long_ext import LeadView, Tncr1Long

ALTIS_MASS = 3060. * CV.LB_TO_KG + 136.  # kg: dppb's CarParams.mass on this car (curb weight + cargo); this base's CarParams carries no mass


def pcm_from_sp(cs_sp):
  """(ACCEL_NET, NEUTRAL_FORCE) for the creep stop, None when the car does not report them (dppb: pcm_from_ext)"""
  if cs_sp is None or not cs_sp.pcmValid:
    return None
  return float(cs_sp.pcmAccelNet), float(cs_sp.pcmNeutralForce)


class AltisControls:
  def __init__(self, CP):
    self.tncr1_long = Tncr1Long(CP)
    self.creep_stop = CreepStop(DT_CTRL, ALTIS_MASS)
    self.lead = LeadView()
    self.a_target = 0.0
    self.accel_limits = (0.0, 0.0)

  def long_target(self, LoC, long_plan, CS, long_active: bool, lead, accel_limits) -> float:
    self.lead = LeadView(lead)
    self.accel_limits = accel_limits
    self.a_target = self.tncr1_long.long_target(LoC, long_plan, CS, long_active, self.lead)
    return self.a_target

  def long_accel(self, LoC, accel: float, CS, long_plan, long_active: bool, calibrated_pose, pcm, engage_gas_onset) -> float:
    state = LoC.long_control_state
    accel = engage_gas_onset.update(accel, CS, state == LongCtrlState.off, state == LongCtrlState.pid)
    LoC.last_output_accel = np.clip(accel, self.accel_limits[0], self.accel_limits[1])
    accel = self.tncr1_long.long_accel(LoC, CS, long_plan, self.accel_limits, long_active, self.lead, calibrated_pose)
    return float(self.creep_stop.update(accel, CS, self.lead, self.a_target, long_active, pcm))
